#include <Arduino.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>

#include "UsbDiagnostics.h"
#include "AppExchange.h"
#include "Dshot4F405.h"
#include "FlightConfig.h"
#include "FlightLogger.h"
#include "RadioLink.h"

namespace
{
    int diagnosticUs(float value)
    {
        return isfinite(value) ? int(constrain(value, -32767.0f, 32767.0f)) : -32768;
    }

    long diagnosticScaled(float value, float scale)
    {
        const float scaled = value * scale;
        return isfinite(scaled) ? long(constrain(scaled, -2000000000.0f, 2000000000.0f)) : LONG_MIN;
    }
}

void UsbDiagnostics::service(const AppMessages::FlightState& flight, const SchedulerView& scheduler)
{
    static char line[1856];
    static size_t length = 0, offset = 0;
    static uint32_t last = 0, profileStartUs = 0;

    // STM32duino's USBSerial::operator bool() waits 10 ms on every call.
    // Read DTR directly so diagnostics cannot stall Radio or starve the ESKF.
    if (!Serial.dtr()) {
        length = offset = 0;
        scheduler.sensorProfiling = false;
        return;
    }
    if (!scheduler.sensorProfiling) {
        scheduler.sensorWindow = {};
        profileStartUs = micros();
        last = millis();
        scheduler.sensorProfiling = true;
    }
    if (offset < length) {
        const int room = Serial.availableForWrite();
        if (room > 0) {
            const size_t n = min(size_t(64), min(size_t(room), length - offset));
            offset += Serial.write(reinterpret_cast<const uint8_t*>(line + offset), n);
        }
        return;
    }
    if (!flight.timing.samples || uint32_t(millis() - last) < 500) return;
    last = millis();

    const auto& t = flight.timing;
    unsigned stack[5] = {};
    for (unsigned i = 0; i < 5; ++i)
        if (scheduler.tasks[i]) stack[i] = uxTaskGetStackHighWaterMark(scheduler.tasks[i]);

    const auto& cpu = scheduler.cpuShares;
    static AppMessages::SensorResponse sensors;
    static AppMessages::UartResponse uart;
    static AppMessages::NavigationReport navigation;
    AppExchange::read(sensors);
    AppExchange::read(uart);
    AppExchange::read(navigation);

    const auto& imu = flight.drone.imu;
    const auto& est = navigation.estimate;
    const auto& b = sensors.barometer;
    const auto& p = sensors.power;

    RadioLink::Diagnostics radio;
    RadioTiming radioWindow;
    SensorWindow profile;
    taskENTER_CRITICAL();
    const uint32_t profileEndUs = micros();
    profile = scheduler.sensorWindow;
    scheduler.sensorWindow = {};
    radio = RadioLink::diagnostics();
    radioWindow = scheduler.radioTiming;
    scheduler.radioTiming = {};
    taskEXIT_CRITICAL();

    const uint32_t profileUs = profileEndUs - profileStartUs;
    profileStartUs = profileEndUs;

    const auto irq = dshot4.irqTiming();
    const auto output = dshot4.outputState();
    const auto& motors = flight.motors;

    static Dshot4F405::IrqTiming previousIrq{};
    static uint32_t irqSampleUs = 0, previousCycles = 0;
    const uint32_t irqNow = micros(), irqElapsed = uint32_t(irqNow - irqSampleUs);
    const uint32_t currentCycles = DWT->CYCCNT;
    const unsigned cyclesPerObservedUs = irqSampleUs && irqElapsed
        ? unsigned((uint64_t(uint32_t(currentCycles - previousCycles)) + irqElapsed / 2) / irqElapsed)
        : 0;
    const uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
    const unsigned irqShare = irqSampleUs && irqElapsed
        ? unsigned(uint64_t(uint32_t(irq.cycles - previousIrq.cycles)) * 100 / (uint64_t(irqElapsed) * cyclesPerUs))
        : 0;
    const unsigned irqHz = irqSampleUs && irqElapsed
        ? unsigned(uint64_t(uint32_t(irq.calls - previousIrq.calls)) * 1000000 / irqElapsed)
        : 0;
    previousIrq = irq;
    irqSampleUs = irqNow;
    previousCycles = currentCycles;

    const auto sd = FlightLogger::status();
    const int count = snprintf(
        line, sizeof(line),
        "RTOS n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u"
        " io=%lu/%lu/%lu imu=%u/%u/%u est=%u/%u/%lu adc=%u/%u pAge=%lu baro=%u/%u/%lu mtf=%u/%u"
        " rx=%u/%lu ack=%lu/%lu spi=%u/%02X/%lu/%u/%lX/%lX cpu=%u/%u/%u/%u/%u/%u"
        " irq=%u/%u/%lu cycUs=%u rJobs=%lu rp=%lu/%lu/%lu/%lu rate=%lu/%lu/%lu/%lu estAge=%lu arm=%u z=%u/%u"
        " armed=%u motorUs=%u/%u/%u/%u ms=%lu phase=%u baseUs=%d mixUs=%d/%d/%d"
        " minUs=%u/%u/%u/%u stopEvt=%lu/%lu/%lu/%lu disarmEvt=%lu"
        " lastStop=%u/%lu/%u/%d/%d/%d/%d pkt=%04X/%04X/%04X/%04X pb9=%04X/%04X dma=%u/%u/%u/%u/%lX"
        " sw=%u rf=%lu/%lu/%lu/%lu/%u/%u ui=%lu/%lu/%lu/%04X"
        " sync=%lu/%lu/%lu/%lu/%lu/%ld/%ld/%ld"
        " pollMaxUs=%lu rxFull=%lu staleDrain=%lu ackReject=%lu down=%lu/%lu/%lu/%lu/%lu turn=%lu/%lu/%lu/%lu"
        " reject=%u/%lu/%ld/%lu/%ld/%u/%u/%u/%lu/%lu bg=%u/%u"
        " sd=%u/%u/%u/%lu/%lu/%u/%lu/%u/%u/%lu pa8=%u"
        " profUs=%lu adcT=%lu/%lu/%lu/%lu baroT=%lu/%lu/%lu/%lu magT=%lu/%lu/%lu/%lu\n",
        (unsigned long)t.samples, (unsigned long)t.windowUs, (unsigned long)t.dtMin,
        (unsigned long)t.dtMax, (unsigned long)t.workMax, (unsigned long)t.late,
        (unsigned long)AppExchange::runtimeDiagnostics().inputOverflow.load(),
        stack[0], stack[1], stack[2], stack[3], stack[4],
        (unsigned long)sensors.serviceCycles, (unsigned long)uart.serviceCycles,
        (unsigned long)navigation.processedSamples,
        unsigned(imu.initialized), unsigned(imu.rawHealthy), unsigned(imu.attitudeHealthy),
        unsigned(est.ready), unsigned(est.healthy), (unsigned long)est.faultMask,
        unsigned(p.voltageRaw), unsigned(p.currentRaw),
        (unsigned long)(p.lastUpdateMs ? uint32_t(millis() - p.lastUpdateMs) : UINT32_MAX),
        unsigned(b.initialized), unsigned(b.healthy), (unsigned long)b.readFailTotal,
        unsigned(uart.mtf.initialized), unsigned(uart.mtf.rangeHealthy),
        unsigned(flight.drone.radio.initialized), (unsigned long)flight.drone.radio.packetsPerSecond,
        (unsigned long)radio.ackAttempts, (unsigned long)radio.ackQueued,
        unsigned(flight.imuIo.initStage), unsigned(flight.imuIo.who),
        (unsigned long)flight.imuIo.timeouts, unsigned(flight.imuIo.lastWait),
        (unsigned long)flight.imuIo.lastStatus, (unsigned long)flight.imuIo.lastControl,
        cpu[0], cpu[1], cpu[2], cpu[3], cpu[4], cpu[5],
        irqShare, irqHz, (unsigned long)(irq.maxCycles / cyclesPerUs), cyclesPerObservedUs, (unsigned long)radioWindow.jobs,
        (unsigned long)radioWindow.maxUs[0], (unsigned long)radioWindow.maxUs[1],
        (unsigned long)radioWindow.maxUs[2], (unsigned long)radioWindow.maxUs[3],
        (unsigned long)t.stageMaxUs[0], (unsigned long)t.stageMaxUs[1],
        (unsigned long)t.stageMaxUs[2], (unsigned long)t.stageMaxUs[3],
        (unsigned long)navigation.inputAgeUs, unsigned(flight.motorBlocks),
        unsigned(est.heightValid), unsigned(est.heightInvalidReasons),
        unsigned(flight.drone.altitude.armed),
        unsigned(flight.drone.esc.motorMicroseconds[0]), unsigned(flight.drone.esc.motorMicroseconds[1]),
        unsigned(flight.drone.esc.motorMicroseconds[2]), unsigned(flight.drone.esc.motorMicroseconds[3]),
        (unsigned long)millis(), unsigned(flight.drone.altitude.phase), diagnosticUs(flight.drone.altitude.baseThrottleUs),
        diagnosticUs(flight.drone.flight.rollCorrectionUs), diagnosticUs(flight.drone.flight.pitchCorrectionUs),
        diagnosticUs(flight.drone.flight.yawCorrectionUs),
        unsigned(motors.minimumUs[0]), unsigned(motors.minimumUs[1]), unsigned(motors.minimumUs[2]), unsigned(motors.minimumUs[3]),
        (unsigned long)motors.stopEvents[0], (unsigned long)motors.stopEvents[1],
        (unsigned long)motors.stopEvents[2], (unsigned long)motors.stopEvents[3], (unsigned long)motors.disarmEvents,
        unsigned(motors.lastStopMask), (unsigned long)(motors.lastStopMask ? uint32_t(micros() - motors.lastStopUs) / 1000U : 0),
        unsigned(motors.lastStopPhase), diagnosticUs(motors.lastStopBaseUs),
        diagnosticUs(motors.lastStopCorrectionUs[0]), diagnosticUs(motors.lastStopCorrectionUs[1]),
        diagnosticUs(motors.lastStopCorrectionUs[2]),
        unsigned(output.requested[0]), unsigned(output.requested[1]), unsigned(output.requested[2]), unsigned(output.requested[3]),
        unsigned(output.applied[0][0]), unsigned(output.applied[1][0]),
        unsigned(output.timerEnabled), unsigned(output.dmaEnabled), unsigned(output.activeBuffer),
        unsigned(output.remaining), (unsigned long)output.dmaErrors,
        unsigned(flight.drone.control.armSwitchEnabled),
        (unsigned long)radio.rcPackets, (unsigned long)radio.rcLost,
        (unsigned long)(radio.rcPackets ? uint32_t(millis() - radio.rcLastMs) : UINT32_MAX),
        (unsigned long)radio.rcMaxGapMs, unsigned(radio.powerLevel), unsigned(radio.powerTarget),
        (unsigned long)radio.uiQueued,
        (unsigned long)(radio.uiQueued ? uint32_t(millis() - radio.uiLastMs) : UINT32_MAX),
        (unsigned long)radio.uiMaxGapMs, unsigned(radio.uiFlags),
        (unsigned long)flight.predictor.alignedReports, (unsigned long)flight.predictor.replayedSamples,
        (unsigned long)flight.predictor.rejectedReports, (unsigned long)flight.predictor.reportAgeUs,
        (unsigned long)flight.predictor.maxReportAgeUs,
        diagnosticScaled(flight.predictor.angleErrorRad, 57295.7795f),
        diagnosticScaled(flight.predictor.velocityErrorMps, 1000), diagnosticScaled(flight.predictor.positionErrorM, 1000),
        (unsigned long)radio.pollMaxGapUs, (unsigned long)radio.rxFullPolls,
        (unsigned long)radio.staleDrains, (unsigned long)radio.ackRejected,
        (unsigned long)radio.downDone, (unsigned long)radio.downFailed,
        (unsigned long)radio.downLate, (unsigned long)radio.downEmpty, (unsigned long)radio.downMaxUs,
        (unsigned long)radio.turnMinUs, (unsigned long)radio.turnMaxUs,
        (unsigned long)radio.lateGrant, (unsigned long)radio.lateStart,
        unsigned(flight.predictor.rejectReason), (unsigned long)flight.predictor.rejectAgeUs,
        (long)flight.predictor.rejectRawDeltaUs, (unsigned long)flight.predictor.rejectReplayDtUs,
        (long)flight.predictor.rejectHistoryGapUs, unsigned(flight.predictor.latchReason),
        unsigned(flight.predictor.latched), unsigned(flight.predictor.rejectArmed),
        (unsigned long)flight.predictor.rejectAtUs, (unsigned long)flight.predictor.lastGoodAgeUs,
        cpu[6], unsigned(scheduler.tasks[6] ? uxTaskGetStackHighWaterMark(scheduler.tasks[6]) : 0),
        unsigned(sd.state), unsigned(sd.errorCode), unsigned(sd.fileIndex),
        (unsigned long)sd.bytesWritten, (unsigned long)sd.droppedRecords, unsigned(sd.ringHighWater),
        (unsigned long)sd.writeMaxUs, cpu[7], unsigned(scheduler.tasks[7] ? uxTaskGetStackHighWaterMark(scheduler.tasks[7]) : 0),
        (unsigned long)t.sdCopyMaxCycles, unsigned(digitalRead(Pins::SD_DETECT)),
        (unsigned long)profileUs,
        (unsigned long)profile.adc.calls, (unsigned long)profile.adc.samples,
        (unsigned long)(profile.adc.totalCycles / cyclesPerUs), (unsigned long)(profile.adc.maxCycles / cyclesPerUs),
        (unsigned long)profile.baro.calls, (unsigned long)profile.baro.samples,
        (unsigned long)(profile.baro.totalCycles / cyclesPerUs), (unsigned long)(profile.baro.maxCycles / cyclesPerUs),
        (unsigned long)profile.mag.calls, (unsigned long)profile.mag.samples,
        (unsigned long)(profile.mag.totalCycles / cyclesPerUs), (unsigned long)(profile.mag.maxCycles / cyclesPerUs));

    if (count < 0 || size_t(count) >= sizeof(line)) {
        length = offset = 0;
        return; // Never emit a truncated CSV record.
    }
    length = count > 0 ? min(size_t(count), sizeof(line) - 1) : 0;
    offset = 0;
}
