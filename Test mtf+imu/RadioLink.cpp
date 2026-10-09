#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RadioProtocol.h"
#include "RadioLink.h"

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
    bool radioReady = false;

    int16_t encodeDeci(float value)
    {
        if (!isfinite(value))
        {
            return 0;
        }

        const long scaled = lroundf(value * 10.0f);

        if (scaled < -32768L)
        {
            return -32768;
        }

        if (scaled > 32767L)
        {
            return 32767;
        }

        return static_cast<int16_t>(scaled);
    }

    uint16_t encodeUnsignedDeci(
        float value,
        float minimum,
        float maximum
    )
    {
        if (!isfinite(value))
        {
            return 0U;
        }

        const long scaled = lroundf(
            constrain(value, minimum, maximum) * 10.0f
        );

        return static_cast<uint16_t>(
            constrain(scaled, 0L, 65535L)
        );
    }

    int8_t encodeRawFlow(int32_t value)
    {
        // Keep the same compact raw-flow representation used by the current
        // characterization packet. The observed operating region is well
        // inside this range; transient excess is saturated.
        const long clipped = constrain(value, -127L, 127L);
        return static_cast<int8_t>(clipped);
    }

    uint8_t encodeFlowAgeMs(uint16_t age100us)
    {
        if (age100us == 65535U)
        {
            return 255U;
        }

        const uint32_t ageMs =
            (static_cast<uint32_t>(age100us) + 9UL) / 10UL;

        return static_cast<uint8_t>(min(ageMs, 255UL));
    }

    int16_t encodePositionDeci(float value, bool valid)
    {
        if (!valid || !isfinite(value))
        {
            return INT16_MIN;
        }

        return encodeDeci(value);
    }

    void queueTelemetry(const RadioLink::SensorData& data)
    {
        if (!radioReady || !data.valid)
        {
            return;
        }

        RadioProtocol::TuneTelemetryPacket packet {};

        // Use the snapshot values produced in main4. The timestamp is the
        // sample identity; no separate radio sequence is carried in the 32-byte
        // telemetry payload.
        packet.timestampUs = data.timestampUs;

        // ---------------- MTF direct ----------------
        packet.heightCm10 = encodeUnsignedDeci(
            data.heightCm,
            0.0f,
            6553.5f
        );
        packet.rawFlowXAt1mCms = encodeRawFlow(data.flowXAt1m);
        packet.rawFlowYAt1mCms = encodeRawFlow(data.flowYAt1m);
        packet.flowQuality = data.flowQuality;
        packet.flowAgeMs = encodeFlowAgeMs(data.flowAge100us);

        // ---------------- ICM20602 direct ----------------
        packet.gyroRollDpsX10 = encodeDeci(data.gyroRollDps);
        packet.gyroPitchDpsX10 = encodeDeci(data.gyroPitchDps);

        packet.rollDegX10 = encodeDeci(data.rollDeg);
        packet.pitchDegX10 = encodeDeci(data.pitchDeg);
        packet.gyroYawDpsX10 = encodeDeci(data.gyroYawDps);

        // ---------------- PositionController / Kalman ----------------
        // MTF velocity: calibrated measurement before Kalman correction.
        packet.mtfVelocityXCms10 = encodeDeci(data.mtfVelocityXCms);
        packet.mtfVelocityYCms10 = encodeDeci(data.mtfVelocityYCms);

        // Kalman velocity: fused estimator state used by the position loop.
        packet.kalmanVelocityXCms10 = encodeDeci(data.kalmanVelocityXCms);
        packet.kalmanVelocityYCms10 = encodeDeci(data.kalmanVelocityYCms);

        // Position validity is encoded without a separate flag.
        packet.positionXCm10 = encodePositionDeci(
            data.positionXCm,
            data.positionValid
        );
        packet.positionYCm10 = encodePositionDeci(
            data.positionYCm,
            data.positionValid
        );

        radio.writeAckPayload(
            1,
            &packet,
            sizeof(packet)
        );
    }
}

bool RadioLink::begin()
{
    SPI.setMOSI(Pins::NRF_MOSI);
    SPI.setMISO(Pins::NRF_MISO);
    SPI.setSCLK(Pins::NRF_SCK);
    SPI.begin();

    if (!radio.begin(&SPI))
    {
        radioReady = false;
        return false;
    }

    radio.setChannel(AppConfig::RADIO_CHANNEL);
    radio.setDataRate(RF24_1MBPS);
    radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(3, 5);

    radio.openReadingPipe(
        1,
        AppConfig::RADIO_ADDRESS
    );

    radio.startListening();

    radioReady = true;
    return true;
}

void RadioLink::update(const SensorData& data)
{
    if (!radioReady)
    {
        return;
    }

    while (radio.available())
    {
        const uint8_t payloadSize =
            radio.getDynamicPayloadSize();

        if (
            payloadSize ==
            sizeof(RadioProtocol::TestRequestPacket)
        )
        {
            RadioProtocol::TestRequestPacket request {};

            radio.read(
                &request,
                sizeof(request)
            );

            if (
                request.magic !=
                RadioProtocol::TEST_REQUEST_MAGIC
            )
            {
                continue;
            }

            // ACK payload contains the newest complete main4 snapshot.
            queueTelemetry(data);
            continue;
        }

        uint8_t dump[32] {};

        const uint8_t dumpSize =
            min(
                payloadSize,
                static_cast<uint8_t>(sizeof(dump))
            );

        radio.read(
            dump,
            dumpSize
        );
    }
}
