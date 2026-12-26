# DroneF405 Raw Diagnostic Pack

- Thời gian thu thập: `2026-12-19T13:08:36.289152+07:00`
- Repo: `C:\Users\Admin\Documents\PlatformIO\Projects\droneF405`
- Output: `C:\Users\Admin\AppData\Local\Temp\drone_diag_pack.md`
- Tính chất: Chỉ chứa dữ liệu thô đã trích xuất (không suy đoán nguyên nhân, không đề xuất sửa code).

# 1. SHA-256 & `diff -u` so sánh file ưu tiên

- Repo: `C:\Users\Admin\Documents\PlatformIO\Projects\droneF405`
- So sánh hướng: `<backup>` -> `<current>` (bỏ qua khác biệt CRLF/LF và dòng trống khi hiển thị diff).

## 1.1 Bảng tóm tắt SHA-256

| File | Current SHA-256 (12) | Tune Kalman 19 | Tune RTOS | Dshot RTOS |
|---|---|---|---|---|
| `src/Dshot4F405.cpp` | `d9e3f50bd141` | DIFF (+95/-56, `e14a5a760e63`) | DIFF (+95/-56, `e14a5a760e63`) | DIFF (+89/-67, `af75ab4ba318`) |
| `include/Dshot4F405.h` | `9adfab2ddd30` | DIFF (+17/-1, `167e8679212c`) | DIFF (+17/-1, `167e8679212c`) | DIFF (+7/-8, `95c605c8e508`) |
| `src/EscDshot.cpp` | `964496c42a34` | DIFF (+0/-45, `313f56329d4d`) | IDENTICAL | MISSING |
| `include/EscDshot.h` | `f023e07127b3` | DIFF (+0/-8, `543cffff2554`) | IDENTICAL | MISSING |
| `src/MotorMixer.cpp` | `c7cdafbdb655` | IDENTICAL | IDENTICAL | MISSING |
| `src/AttitudeController.cpp` | `8d50b98261ac` | IDENTICAL | IDENTICAL | MISSING |
| `src/FlightManager.cpp` | `7f9812b5d740` | DIFF (+9/-9, `0bb4b47186f8`) | DIFF (+0/-6, `8e47437ca829`) | MISSING |
| `src/AppTasks.cpp` | `b2c7d5cc13e4` | MISSING | DIFF (+153/-117, `0133a6966f5e`) | MISSING |
| `src/main.cpp` | `4aad6a88dadc` | DIFF (+55/-96, `ef53f4a1e0eb`) | CRLF/LF only (`bf55ba592e93`) | MISSING |
| `include/AppConfig.h` | `def33254e178` | DIFF (+1/-1, `8a3f9d404f8e`) | DIFF (+1/-1, `8a3f9d404f8e`) | MISSING |
| `include/AltitudeControlConfig.h` | `541f43bab166` | IDENTICAL | IDENTICAL | MISSING |
| `include/STM32FreeRTOSConfig.h` | `a16ee9c65949` | MISSING | IDENTICAL | MISSING |
| `include/Pins.h` | `096c1dee4085` | IDENTICAL | IDENTICAL | MISSING |
| `platformio.ini` | `babac3282b69` | MISSING | DIFF (+11/-49, `821f3d9b3e58`) | MISSING |
| `ldscript_ccm.ld` | `fa0efc31be6a` | MISSING | CRLF/LF only (`d9c023a7a252`) | MISSING |

## 1.2 Chi tiết SHA-256 đầy đủ & `diff -u` (chỉ các file khác nhau)

### So sánh với `Tune Kalman 19/`

- Trùng SHA-256 (IDENTICAL): `MotorMixer.cpp`, `AttitudeController.cpp`, `AltitudeControlConfig.h`, `Pins.h`
- Không có trong backup: `AppTasks.cpp`, `STM32FreeRTOSConfig.h`, `platformio.ini`, `ldscript_ccm.ld`

#### `Tune Kalman 19/Dshot4F405.cpp` vs `src/Dshot4F405.cpp`
- Backup SHA-256: `e14a5a760e63e8ed4d78fe0c762b4962b19fef413a4a437723326ca91710ab5b`
- Current SHA-256: `d9e3f50bd141697851cf18ec5f54da14fc595bc792628298a9017e76a0e1c21a`

```diff
diff --git a/Tune Kalman 19/Dshot4F405.cpp b/src/Dshot4F405.cpp
--- a/Tune Kalman 19/Dshot4F405.cpp
+++ b/src/Dshot4F405.cpp
@@ -1,10 +1,15 @@
 #include "Dshot4F405.h"
 
+// Limit the speed optimization experiment to this driver.
+#pragma GCC push_options
+#pragma GCC optimize ("O3")
+
 Dshot4F405 *Dshot4F405::_instance = nullptr;
 Dshot4F405 dshot4;
+static_assert(ATOMIC_INT_LOCK_FREE == 2, "DShot timing counters must be lock-free");
 
 Dshot4F405::Dshot4F405()
-    : _requested{0, 0, 0, 0},
+    : _requestedValue{0, 0, 0, 0},
       _timerClockHz(0),
       _actualTickHz(0),
       _started(false)
@@ -125,9 +130,6 @@ void Dshot4F405::clearDmaFlags()
 
 void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
 {
-    // Xóa toàn bộ frame. Phần từ ACTIVE_SLOTS..FRAME_SLOTS-1 là idle LOW.
-    memset(buffer, 0, FRAME_SLOTS * sizeof(uint32_t));
-
     const uint16_t packets[4] = {
         makePacket(values[0], false),
         makePacket(values[1], false),
@@ -135,40 +137,40 @@ void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
         makePacket(values[3], false)
     };
 
-    // Mỗi DShot bit dùng 8 timer ticks = 3.333 us.
-    // Tick 0: cả 4 chân lên HIGH.
-    // Bit 0: xuống LOW ở tick 3 -> 1.25 us HIGH.
-    // Bit 1: xuống LOW ở tick 6 -> 2.50 us HIGH.
-    // Các chân trên cùng GPIOB nên có thể set/reset đồng thời bằng một BSRR write.
-    for (uint8_t bit = 0; bit < 16; bit++)
+    // Rebuild all eight slots per bit, including the original separate falling edges.
+    for (unsigned bit = 0; bit < 16; ++bit)
     {
-        const int packetBit = 15 - bit;
-        const uint32_t base = (uint32_t)bit * 8UL;
-
-        buffer[base] = HIGH_MASK;
-
-        for (uint8_t motor = 0; motor < 4; motor++)
-        {
-            const bool one =
-                (packets[motor] & (1U << packetBit)) != 0;
-
-            uint32_t resetMask = 0;
-
-            switch (motor)
-            {
-                case 0: resetMask = RESET_MASK_M1; break;
-                case 1: resetMask = RESET_MASK_M2; break;
-                case 2: resetMask = RESET_MASK_M3; break;
-                default: resetMask = RESET_MASK_M4; break;
-            }
+        const uint16_t mask = 0x8000U >> bit;
+        const uint32_t lateReset =
+            ((packets[0] & mask) ? RESET_MASK_M1 : 0U) |
+            ((packets[1] & mask) ? RESET_MASK_M2 : 0U) |
+            ((packets[2] & mask) ? RESET_MASK_M3 : 0U) |
+            ((packets[3] & mask) ? RESET_MASK_M4 : 0U);
+
+        uint32_t *slots = buffer + bit * 8;
+        slots[0] = HIGH_MASK;
+        slots[1] = 0;
+        slots[2] = 0;
+        slots[3] = ALL_RESET_MASK ^ lateReset;
+        slots[4] = 0;
+        slots[5] = 0;
+        slots[6] = lateReset;
+        slots[7] = 0;
+    }
+    buffer[ACTIVE_SLOTS - 1] = ALL_RESET_MASK;
 
-            const uint32_t lowTick = one ? 6UL : 3UL;
-            buffer[base + lowTick] |= resetMask;
-        }
+    // Force word stores: the linked memset clears just one byte per iteration.
+    volatile uint32_t *words = buffer;
+    #pragma GCC unroll 8
+    for (unsigned slot = ACTIVE_SLOTS; slot < FRAME_SLOTS; ++slot)
+    {
+        words[slot] = 0;
     }
 
-    // Sau bit cuối, nếu bất kỳ bit nào bị lỗi timing thì vẫn ép LOW ở vùng idle.
-    buffer[ACTIVE_SLOTS - 1] |= ALL_RESET_MASK;
+    // Report the encoded packets for this bank without skipping future rebuilds.
+    const unsigned bank = (buffer == _dmaBuffer0) ? 0U : 1U;
+    memcpy(_appliedPacket[bank], packets, sizeof(_appliedPacket[bank]));
+    __DSB();
 }
 
 void Dshot4F405::configureTimerAndDma()
@@ -271,10 +273,10 @@ void Dshot4F405::begin()
     buildFrame(_dmaBuffer0, zero);
     buildFrame(_dmaBuffer1, zero);
 
-    _requested[0] = 0;
-    _requested[1] = 0;
-    _requested[2] = 0;
-    _requested[3] = 0;
+    _requestedValue[0] = 0;
+    _requestedValue[1] = 0;
+    _requestedValue[2] = 0;
+    _requestedValue[3] = 0;
 
     configureTimerAndDma();
 
@@ -288,19 +290,15 @@ void Dshot4F405::write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
     if (m3 > 2047U) m3 = 2047U;
     if (m4 > 2047U) m4 = 2047U;
 
-    // Chỉ cập nhật 4 word yêu cầu. Frame DMA đang chạy không bị sửa trực tiếp.
     const uint32_t primask = __get_PRIMASK();
     __disable_irq();
+    _requestedValue[0] = m1;
+    _requestedValue[1] = m2;
+    _requestedValue[2] = m3;
+    _requestedValue[3] = m4;
 
-    _requested[0] = m1;
-    _requested[1] = m2;
-    _requested[2] = m3;
-    _requested[3] = m4;
-
-    if (primask == 0)
-    {
-        __enable_irq();
-    }
+    __DMB();
+    __set_PRIMASK(primask);
 }
 
 void Dshot4F405::writeAll(uint16_t value)
@@ -313,10 +311,10 @@ void Dshot4F405::updateInactiveBufferFromRequested()
     uint16_t values[4];
 
     // Đọc 4 giá trị đã được ghi nguyên tử trong write().
-    values[0] = _requested[0];
-    values[1] = _requested[1];
-    values[2] = _requested[2];
-    values[3] = _requested[3];
+    values[0] = _requestedValue[0];
+    values[1] = _requestedValue[1];
+    values[2] = _requestedValue[2];
+    values[3] = _requestedValue[3];
 
     // CT=1 => DMA đang phát M1 (buffer1), buffer0 là buffer inactive.
     // CT=0 => DMA đang phát M0 (buffer0), buffer1 là inactive.
@@ -353,10 +351,10 @@ void Dshot4F405::stop()
 
     GPIOB->BSRR = ALL_RESET_MASK;
 
-    _requested[0] = 0;
-    _requested[1] = 0;
-    _requested[2] = 0;
-    _requested[3] = 0;
+    _requestedValue[0] = 0;
+    _requestedValue[1] = 0;
+    _requestedValue[2] = 0;
+    _requestedValue[3] = 0;
 
     _started = false;
 
@@ -368,6 +366,7 @@ void Dshot4F405::stop()
 
 void Dshot4F405::dmaIrqHandler()
 {
+    const uint32_t startCycles=DWT->CYCCNT;
     // Transfer complete: DMA vừa chuyển sang buffer còn lại.
     if (DMA2->HISR & (1UL << 11)) // TCIF5
     {
@@ -376,11 +375,51 @@ void Dshot4F405::dmaIrqHandler()
         if (_instance != nullptr)
         {
             _instance->updateInactiveBufferFromRequested();
+            const uint32_t cycles=uint32_t(DWT->CYCCNT-startCycles);
+            _instance->_irqCycles.fetch_add(cycles,std::memory_order_relaxed);
+            _instance->_irqCalls.fetch_add(1,std::memory_order_relaxed);
+            if(cycles>_instance->_irqMaxCycles.load(std::memory_order_relaxed))
+                _instance->_irqMaxCycles.store(cycles,std::memory_order_relaxed);
         }
     }
 }
 
+Dshot4F405::IrqTiming Dshot4F405::irqTiming() const{
+    return {_irqCalls.load(std::memory_order_relaxed),_irqCycles.load(std::memory_order_relaxed),
+            _irqMaxCycles.load(std::memory_order_relaxed)};
+}
+
+Dshot4F405::OutputState Dshot4F405::outputState() const
+{
+    OutputState result{};
+    // A task-level BASEPRI lock does not mask this priority-1 ISR. Take a
+    // brief PRIMASK snapshot of raw requests and applied packets; never format inside it.
+    const uint32_t primask=__get_PRIMASK();
+    __disable_irq();
+    for(unsigned motor=0;motor<4;++motor){
+        result.requested[motor]=_requestedValue[motor];
+        result.applied[0][motor]=_appliedPacket[0][motor];
+        result.applied[1][motor]=_appliedPacket[1][motor];
+    }
+    const uint32_t control=DMA2_Stream5->CR;
+    result.dmaErrors=DMA2->HISR&((1UL<<6)|(1UL<<8)|(1UL<<9));
+    result.remaining=uint16_t(DMA2_Stream5->NDTR);
+    result.activeBuffer=(control&DMA_SxCR_CT)?1U:0U;
+    result.timerEnabled=(TIM1->CR1&TIM_CR1_CEN)!=0;
+    result.dmaEnabled=(control&DMA_SxCR_EN)!=0;
+    __set_PRIMASK(primask);
+
+    // Keep Serial pkt fields encoded while doing CRC work outside the lock.
+    for (auto& value : result.requested)
+    {
+        value = makePacket(value, false);
+    }
+    return result;
+}
+
 extern "C" void DMA2_Stream5_IRQHandler(void)
 {
     Dshot4F405::dmaIrqHandler();
 }
+
+#pragma GCC pop_options
```

#### `Tune Kalman 19/Tune Kalman 19 h/Dshot4F405.h` vs `include/Dshot4F405.h`
- Backup SHA-256: `167e8679212c807b62193c3bfbba44ecd38c2aa899b811374ea39460f9cc7711`
- Current SHA-256: `9adfab2ddd3036da959653233b453ee3747c2335a0b2ab2deee27c3f5983ad15`

```diff
diff --git a/Tune Kalman 19/Tune Kalman 19 h/Dshot4F405.h b/include/Dshot4F405.h
--- a/Tune Kalman 19/Tune Kalman 19 h/Dshot4F405.h
+++ b/include/Dshot4F405.h
@@ -1,6 +1,7 @@
 #pragma once
 
 #include <Arduino.h>
+#include <atomic>
 #include "stm32f4xx.h"
 
 class Dshot4F405
@@ -46,6 +47,17 @@ public:
     // Đây là member function nên nó tự có quyền truy cập các member private.
     static void dmaIrqHandler();
 
+    struct IrqTiming { uint32_t calls,cycles,maxCycles; };
+    IrqTiming irqTiming() const;
+    struct OutputState {
+        uint16_t requested[4],applied[2][4]; // Full encoded packets, including CRC.
+        uint32_t dmaErrors;
+        uint16_t remaining;
+        uint8_t activeBuffer;
+        bool timerEnabled,dmaEnabled;
+    };
+    OutputState outputState() const;
+
 private:
     static constexpr uint32_t HIGH_MASK =
         (1UL << 9) |   // PB9
@@ -64,12 +76,16 @@ private:
     alignas(4) uint32_t _dmaBuffer0[FRAME_SLOTS];
     alignas(4) uint32_t _dmaBuffer1[FRAME_SLOTS];
 
-    volatile uint16_t _requested[4];
+    volatile uint16_t _requestedValue[4]; // Raw 11-bit DShot values, encoded by buildFrame().
 
     uint32_t _timerClockHz;
     uint32_t _actualTickHz;
     bool _started;
 
+    // Diagnostics only. Every transfer complete still rebuilds the inactive bank.
+    uint16_t _appliedPacket[2][4]{};
+    std::atomic<uint32_t> _irqCalls{0}, _irqCycles{0}, _irqMaxCycles{0};
+
     static Dshot4F405 *_instance;
 
     static uint32_t getTimer1ClockHz();
```

#### `Tune Kalman 19/EscDshot.cpp` vs `src/EscDshot.cpp`
- Backup SHA-256: `313f56329d4d7bc22ab9757e4bb3940a13dcebaf9a72848ce47312571166efdb`
- Current SHA-256: `964496c42a34384cc531723c85bd36b701a49a4ed62e473e9b696b718cf7aa87`

```diff
diff --git a/Tune Kalman 19/EscDshot.cpp b/src/EscDshot.cpp
--- a/Tune Kalman 19/EscDshot.cpp
+++ b/src/EscDshot.cpp
@@ -121,51 +121,6 @@ void EscDshot::setMotorMicroseconds(
     }
 }
 
-void EscDshot::updateThrottle(
-    const ControlState& control,
-    const RadioState& radio,
-    EscState& esc
-)
-{
-    if (!esc.initialized)
-    {
-        return;
-    }
-
-    if (!radio.linkActive)
-    {
-        stopAll(esc);
-        return;
-    }
-
-    esc.throttleGimbal =
-        constrain(
-            static_cast<int>(
-                control.throttleCommand
-            ),
-            0,
-            1000
-        );
-
-    esc.escThrottle =
-        1000 +
-        esc.throttleGimbal;
-
-    esc.normalizedThrottle =
-        static_cast<float>(
-            esc.throttleGimbal
-        ) /
-        1000.0f;
-
-    setMotorMicroseconds(
-        esc,
-        esc.escThrottle,
-        esc.escThrottle,
-        esc.escThrottle,
-        esc.escThrottle
-    );
-}
-
 void EscDshot::updateOutput(EscState& state)
 {
     if (!state.initialized)
```

#### `Tune Kalman 19/Tune Kalman 19 h/EscDshot.h` vs `include/EscDshot.h`
- Backup SHA-256: `543cffff25540622b74d4e5db45cbebeba04e7826059900d866507b93cdc73af`
- Current SHA-256: `f023e07127b3d3ad31cae869d080073ac8202fb2af855ce32cde149dd9f95990`

```diff
diff --git a/Tune Kalman 19/Tune Kalman 19 h/EscDshot.h b/include/EscDshot.h
--- a/Tune Kalman 19/Tune Kalman 19 h/EscDshot.h
+++ b/include/EscDshot.h
@@ -10,14 +10,6 @@ namespace EscDshot
         EscState& state
     );
 
-    // Hàm test cũ: đặt bốn motor bằng nhau.
-    // AttitudeController không dùng hàm này.
-    void updateThrottle(
-        const ControlState& control,
-        const RadioState& radio,
-        EscState& esc
-    );
-
     // Nhận riêng bốn đầu ra sau mixer, theo đúng thứ tự M1...M4.
     void setMotorMicroseconds(
         EscState& state,
```

#### `Tune Kalman 19/FlightManager.cpp` vs `src/FlightManager.cpp`
- Backup SHA-256: `0bb4b47186f826e475e4e57e5ef607f7443361c98f3080e3d3f20e63d84ee98b`
- Current SHA-256: `7f9812b5d740cab74e96fe062162604ddc57534a8c55ce2ec27438b1f9d97aca`

```diff
diff --git a/Tune Kalman 19/FlightManager.cpp b/src/FlightManager.cpp
--- a/Tune Kalman 19/FlightManager.cpp
+++ b/src/FlightManager.cpp
@@ -5,8 +5,8 @@
 #include "AltitudeController.h"
 #include "FlightManager.h"
 #include "AltitudeControlConfig.h"
-#include "NavigationEstimator.h"
-#include "BarometerBMP388.h"
+#include "NavigationRuntime.h"
+#include "AppTasks.h"
 
 namespace
 {
@@ -93,10 +93,10 @@ namespace
                             float dt, uint32_t nowMs)
     {
         if(state.phase==FlightPhase::ArmedRawThrottle&&state.pilotControlEnabled&&
-            !NavigationEstimator::output().heightValid&&state.rawThrottleUs>1200.0f)
+            !NavigationRuntime::output().heightValid&&state.rawThrottleUs>1200.0f)
             state.phase=FlightPhase::AltitudeHold;
         if (state.phase != FlightPhase::AltitudeHold) return false;
-        const bool usableEstimate = NavigationEstimator::output().heightValid;
+        const bool usableEstimate = NavigationRuntime::output().heightValid;
         if (!state.altitudeDegraded && usableEstimate) return false;
         if (!state.altitudeDegraded)
         {
@@ -200,7 +200,7 @@ namespace
         armBaroCalibrationActive = true;
         armBaroCalibrationDone = false;
 
-        BarometerBMP388::startRecalibration();
+        AppTasks::startBarometerCalibration();
     }
 
 }
@@ -260,7 +260,7 @@ void FlightManager::update(
     }
     state.baroAltitudeCm = barometer.altitudeFilteredCm;
 
-    const auto& estimate=NavigationEstimator::output();
+    const auto& estimate=NavigationRuntime::output();
     const bool newImuSample=imu.lastUpdateUs&&imu.lastUpdateUs!=state.lastUpdateUs;
     float dt=state.lastUpdateUs?uint32_t(imu.lastUpdateUs-state.lastUpdateUs)*1e-6f:NOMINAL_DT_S;
     if(dt<MIN_DT_S||dt>MAX_DT_S)dt=NOMINAL_DT_S;
@@ -340,7 +340,7 @@ void FlightManager::update(
         const bool baroReady = barometer.healthy && barometer.lastUpdateMs &&
             uint32_t(nowMs-barometer.lastUpdateMs) < 200;
         if (!isFailsafe && control.armSwitchEnabled && state.armGestureActive &&
-            NavigationEstimator::motorReady() && state.estimatorReady && laserReady && baroReady)
+            NavigationRuntime::motorReady() && state.estimatorReady && laserReady && baroReady)
         {
             if (state.armGestureStartMs == 0) state.armGestureStartMs = nowMs;
             else if (static_cast<uint32_t>(nowMs - state.armGestureStartMs) >= ARM_HOLD_MS) armNow(state);
@@ -369,9 +369,9 @@ void FlightManager::update(
 
     if (armBaroCalibrationActive)
     {
-        if (BarometerBMP388::updateRecalibration(barometer))
+        if (AppTasks::updateBarometerCalibration(barometer))
         {
-            NavigationEstimator::barometerDatumChanged(barometer.lastUpdateMs);
+            NavigationRuntime::barometerDatumChanged(barometer.lastUpdateMs);
             state.baroAltitudeCm=barometer.altitudeFilteredCm;
             state.armReferenceAltitudeCm=state.altitudeEstimateCm;
             if(state.laserHealthy){armLaserReferenceCm=state.laserFilteredCm;armLaserReferenceValid=true;}
```

#### `Tune Kalman 19/main.cpp` vs `src/main.cpp`
- Backup SHA-256: `ef53f4a1e0eb33082f9e756b4696e1c8386ee8216733736942fd7328faca92b7`
- Current SHA-256: `4aad6a88dadc5c1bc68bb2a9c8b506a03af9be899fc5ecff742af7b350293419`

```diff
diff --git a/Tune Kalman 19/main.cpp b/src/main.cpp
--- a/Tune Kalman 19/main.cpp
+++ b/src/main.cpp
@@ -1,4 +1,5 @@
 #include <Arduino.h>
+#include "AppTasks.h"
 #include "Pins.h"
 #include "AppConfig.h"
 #include "DroneState.h"
@@ -11,7 +12,7 @@
 #include "EscDshot.h"
 #include "RadioLink.h"
 #include "HomeReference.h"
-#include "NavigationEstimator.h"
+#include "NavigationRuntime.h"
 #include "NavigationMeasurements.h"
 #include "FlightManager.h"
 #include "PositionController.h"
@@ -19,110 +20,68 @@
 #include "MotionMonitor.h"
 #include "Debug.h"
 #include "Telemetry.h"
+#if !defined(STM32F405xx)
+#error "This CCM linker layout is for STM32F405 only"
+#endif
+extern "C" {
+    extern uint32_t __ccm_start__[], __ccm_end__[];
+}
 namespace {
-// Polling does not transmit extra telemetry: RadioLink keeps its existing
-// per-received-packet scheduler and RF configuration. RC arrives at 100Hz.
-constexpr uint32_t RADIO_SERVICE_US=4000,GPS_MAX_SERVICE_GAP_US=4000;
-constexpr unsigned RADIO_GUARD_US=500;
-constexpr unsigned GPS_SLICE_US=180,GPS_GUARD_US=350;
-constexpr unsigned BACKGROUND_MIN_GUARD_US=500,BACKGROUND_MAX_GUARD_US=1200;
-constexpr unsigned BACKGROUND_MARGIN_US=100;
-unsigned backgroundGuard(uint16_t recentCost){
-    unsigned guard=unsigned(recentCost)+BACKGROUND_MARGIN_US;
-    if(guard<BACKGROUND_MIN_GUARD_US)guard=BACKGROUND_MIN_GUARD_US;
-    if(guard>BACKGROUND_MAX_GUARD_US)guard=BACKGROUND_MAX_GUARD_US;
-    return guard;
+// Reset_Handler -> SystemInit -> SRAM data/bss -> __libc_init_array.
+// Run once per reset, before any global constructors or FreeRTOS objects.
+void initializeCcm(){
+    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;
+    (void)RCC->AHB1ENR;
+    __DSB();
+    for(uintptr_t p=reinterpret_cast<uintptr_t>(__ccm_start__);
+        p<reinterpret_cast<uintptr_t>(__ccm_end__);p+=sizeof(uint32_t))
+        *reinterpret_cast<volatile uint32_t*>(p)=0;
+    __DSB();
 }
+__attribute__((used,section(".preinit_array.ccm")))
+void (*const ccmPreinit)()=initializeCcm;
 }
 DroneState droneState;
-void setup(){
+void AppTasks::initializeFlight(){
     pinMode(Pins::LED_BLUE,OUTPUT);digitalWrite(Pins::LED_BLUE,LOW);
     Serial.begin(115200);delay(1000);
-    EscDshot::begin(droneState.esc);PowerMonitor::begin(droneState.power);
+    EscDshot::begin(droneState.esc);AppTasks::beginPower(droneState.power);
     ImuICM20602::begin(droneState.imu);
     FlightManager::begin(droneState.altitude);PositionController::begin(droneState.position);
     AttitudeController::begin(droneState.flight);
-    BarometerBMP388::begin(droneState.barometer);
-    HomeReference::begin();NavigationEstimator::begin();NavigationMeasurements::begin();
-    MotionMonitor::begin();GpsReader::begin(droneState.gps);Magnetometer::begin(droneState.mag);
-    OpticalFlowMTF::begin(droneState.mtf);RadioLink::begin(droneState.radio);
+    AppTasks::beginBarometer(droneState.barometer);
+    AppTasks::beginGps(droneState.gps);AppTasks::beginMagnetometer(droneState.mag);
+    AppTasks::beginMtf(droneState.mtf);AppTasks::beginRadio(droneState);
 }
-void loop(){
+void AppTasks::runFlightCycle(){
     auto& s=droneState;
-    static uint32_t lastFastUs=0,nextFastUs=0;
-    static bool schedulerStarted=false;
-    static uint16_t backgroundCost[8]={};
-    static unsigned task=1;
-    static uint32_t lastRadioUs=0,lastGpsUs=0;
-    static bool radioStarted=false,gpsStarted=false,gpsServiced=false;
-    const uint32_t nowUs=micros();
-    if(!schedulerStarted||int32_t(nowUs-nextFastUs)>=0){
-        const uint32_t interval=schedulerStarted?uint32_t(nowUs-lastFastUs):AppConfig::IMU_INTERVAL_US;
-        schedulerStarted=true;gpsServiced=false;
-        lastFastUs=nowUs;nextFastUs=nowUs+AppConfig::IMU_INTERVAL_US;
-        // A one-off slow background call must not permanently raise its
-        // reservation and block future service. Decaying peaks retain recent
-        // measured cost; healthy tasks are otherwise refreshed when they run.
-        for(auto& cost:backgroundCost)if(cost){
-            const uint16_t decay=uint16_t(cost>>7);
-            cost=uint16_t(cost-(decay?decay:1));
-        }
-        // No catch-up reads: one physical sample per tick, actual dt retained.
-        if(!s.altitude.armed&&s.imuTuning.received)
-            ImuICM20602::setMountOffsets(s.imu,s.imuTuning.rollMountOffsetDeg,s.imuTuning.pitchMountOffsetDeg);
-        ImuICM20602::update(s.imu,true);
-        NavigationEstimator::update(s);
-        NavigationMeasurements::update(s.imu,s.mtf,s.position);
-        FlightManager::update(s.control,s.radio,s.imu,s.mtf,s.barometer,s.altitude);
-        PositionController::update(s.control,s.imu,s.altitude,s.position);
-        AttitudeController::update(s.control,s.radio,s.imu,s.altitude,s.position,s.pidTuning,s.flight,s.esc);
-        EscDshot::updateOutput(s.esc);
-        NavigationEstimator::recordControlTiming(uint32_t(micros()-nowUs),interval);
-        return;
-    }
-    const int32_t remaining=int32_t(nextFastUs-nowUs);
-    // Radio has its own deadline, independent of the round-robin sensor task.
-    // Never let a waiting BMP/MAG job prevent draining the radio RX FIFO.
-    // Retain the previous minimum 500us reservation; a historical burst must
-    // not raise the polling reservation and cause another RX backlog.
-    if((!radioStarted||uint32_t(nowUs-lastRadioUs)>=RADIO_SERVICE_US)&&
-       remaining>=int32_t(RADIO_GUARD_US)){
-        RadioLink::update(s.control,s.imuTuning,s.pidTuning,s.positionTuning,s.radio,s.power,
-            s.imu,s.mtf,s.altitude,s.position,s.esc,s.gps,s.mag);
-        const uint32_t cost=uint32_t(micros()-nowUs);
-        lastRadioUs=nowUs;radioStarted=true;
-        NavigationEstimator::recordBackgroundTiming(cost,0);return;
-    }
-    // Search for a job that fits THIS slot. Skipping a reservation does not
-    // call the driver or fake a fresh sensor sample. Other jobs can still run.
-    unsigned selected=8,guard=0;
-    for(unsigned offset=0;offset<8;++offset){
-        const unsigned candidate=(task+offset)%8;
-        if(candidate==0||candidate==3||candidate==7)continue;
-        const unsigned needed=backgroundGuard(backgroundCost[candidate]);
-        if(remaining>=int32_t(needed)){selected=candidate;guard=needed;break;}
-    }
-    const bool gpsUrgent=!gpsStarted||uint32_t(nowUs-lastGpsUs)>=GPS_MAX_SERVICE_GAP_US;
-    if(!gpsServiced&&remaining>=int32_t(GPS_GUARD_US)&&
-       (gpsUrgent||selected==8||remaining>=int32_t(guard+GPS_GUARD_US))){
-        gpsServiced=true;
-        // One bounded slice per fast tick; prioritize an overdue GPS service
-        // without letting repeated UART polling starve the sensor jobs.
-        GpsReader::update(s.gps,!s.altitude.armed&&!s.control.armSwitchEnabled,GPS_SLICE_US);
-        lastGpsUs=nowUs;gpsStarted=true;
-        NavigationEstimator::recordBackgroundTiming(uint32_t(micros()-nowUs),3);return;
-    }
-    if(selected==8)return;
-    switch(selected){
-    case 1:OpticalFlowMTF::update(s.mtf);break;
-    case 2:BarometerBMP388::update(s.barometer);Telemetry::captureBarometer(s);break;
-    case 4:PowerMonitor::update(s.power);break;
-    case 5:Magnetometer::update(s.mag,!s.altitude.armed);break;
-    case 6:HomeReference::update(s.imu,s.gps,s.altitude.armed);
-        MotionMonitor::update(s.imu,s.mtf,s.gps,s.barometer,s.altitude,s.position);break;
-    }
-    const uint32_t cost=micros()-nowUs;
-    if(cost>backgroundCost[selected])backgroundCost[selected]=uint16_t(
-        cost>BACKGROUND_MAX_GUARD_US?BACKGROUND_MAX_GUARD_US:cost);
-    NavigationEstimator::recordBackgroundTiming(cost,selected);task=(selected+1)%8;
+    static uint32_t lastUs=0;
+    const uint32_t start=micros(),dt=lastUs?uint32_t(start-lastUs):AppConfig::IMU_INTERVAL_US;
+    lastUs=start;
+    if(!s.altitude.armed&&s.imuTuning.received)
+        ImuICM20602::setMountOffsets(s.imu,s.imuTuning.rollMountOffsetDeg,s.imuTuning.pitchMountOffsetDeg);
+    // Dedicated SPI2 is the only synchronous acquisition in the Rate task.
+    ImuICM20602::update(s.imu,true);
+    ImuICM20602::RawSample raw;
+    const bool healthy=ImuICM20602::rawSample(raw);
+    const uint32_t imuDoneUs=micros();
+    AppTasks::serviceRadio(s);
+    AppTasks::serviceGps(s.gps,false,180);AppTasks::serviceMtf(s.mtf);
+    AppTasks::serviceBarometer(s.barometer);AppTasks::serviceMagnetometer(s.mag,false);AppTasks::servicePower(s.power);
+    const uint32_t exchangeDoneUs=micros();
+    NavigationRuntime::update(s,raw,healthy);
+    AppTasks::notifyEstimator();
+    const uint32_t predictorDoneUs=micros();
+    FlightManager::update(s.control,s.radio,s.imu,s.mtf,s.barometer,s.altitude);
+    PositionController::update(s.control,s.imu,s.altitude,s.position);
+    AttitudeController::update(s.control,s.radio,s.imu,s.altitude,s.position,s.pidTuning,s.flight,s.esc);
+    EscDshot::updateOutput(s.esc);
+    AppTasks::publishFlight(s);
+    const uint32_t cost=micros()-start;
+    NavigationRuntime::recordControlTiming(cost,dt);
+    const uint32_t stages[4]={uint32_t(imuDoneUs-start),uint32_t(exchangeDoneUs-imuDoneUs),
+        uint32_t(predictorDoneUs-exchangeDoneUs),uint32_t(start+cost-predictorDoneUs)};
+    AppTasks::recordTiming(cost,dt,stages);
 }
+void setup(){AppTasks::start();}
+void loop(){}
```

#### `Tune Kalman 19/Tune Kalman 19 h/AppConfig.h` vs `include/AppConfig.h`
- Backup SHA-256: `8a3f9d404f8ef36649050a042821ea85093759cb31f5001bad39ba8cf019621f`
- Current SHA-256: `def33254e178bab53e0a98a4e91618321e6e703c7833e9da9c64f61db76ddcd1`

```diff
diff --git a/Tune Kalman 19/Tune Kalman 19 h/AppConfig.h b/include/AppConfig.h
--- a/Tune Kalman 19/Tune Kalman 19 h/AppConfig.h
+++ b/include/AppConfig.h
@@ -6,7 +6,7 @@ namespace AppConfig
 {
     // nRF24
     constexpr uint8_t RADIO_CHANNEL = 76;
-    constexpr uint8_t RADIO_ADDRESS[6] = "DRN01";
+    // Pipe addresses are shared in RadioProtocol.h.
     constexpr uint32_t LINK_TIMEOUT_MS = 300;
 
     // Chu kỳ module
```

### So sánh với `Tune RTOS/`

- Trùng SHA-256 (IDENTICAL): `EscDshot.cpp`, `EscDshot.h`, `MotorMixer.cpp`, `AttitudeController.cpp`, `AltitudeControlConfig.h`, `STM32FreeRTOSConfig.h`, `Pins.h`
- Chỉ khác CRLF/LF hoặc dòng trống: `main.cpp` (CRLF/LF only), `ldscript_ccm.ld` (CRLF/LF only)

#### `Tune RTOS/Dshot4F405.cpp` vs `src/Dshot4F405.cpp`
- Backup SHA-256: `e14a5a760e63e8ed4d78fe0c762b4962b19fef413a4a437723326ca91710ab5b`
- Current SHA-256: `d9e3f50bd141697851cf18ec5f54da14fc595bc792628298a9017e76a0e1c21a`

```diff
diff --git a/Tune RTOS/Dshot4F405.cpp b/src/Dshot4F405.cpp
--- a/Tune RTOS/Dshot4F405.cpp
+++ b/src/Dshot4F405.cpp
@@ -1,10 +1,15 @@
 #include "Dshot4F405.h"
 
+// Limit the speed optimization experiment to this driver.
+#pragma GCC push_options
+#pragma GCC optimize ("O3")
+
 Dshot4F405 *Dshot4F405::_instance = nullptr;
 Dshot4F405 dshot4;
+static_assert(ATOMIC_INT_LOCK_FREE == 2, "DShot timing counters must be lock-free");
 
 Dshot4F405::Dshot4F405()
-    : _requested{0, 0, 0, 0},
+    : _requestedValue{0, 0, 0, 0},
       _timerClockHz(0),
       _actualTickHz(0),
       _started(false)
@@ -125,9 +130,6 @@ void Dshot4F405::clearDmaFlags()
 
 void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
 {
-    // Xóa toàn bộ frame. Phần từ ACTIVE_SLOTS..FRAME_SLOTS-1 là idle LOW.
-    memset(buffer, 0, FRAME_SLOTS * sizeof(uint32_t));
-
     const uint16_t packets[4] = {
         makePacket(values[0], false),
         makePacket(values[1], false),
@@ -135,40 +137,40 @@ void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
         makePacket(values[3], false)
     };
 
-    // Mỗi DShot bit dùng 8 timer ticks = 3.333 us.
-    // Tick 0: cả 4 chân lên HIGH.
-    // Bit 0: xuống LOW ở tick 3 -> 1.25 us HIGH.
-    // Bit 1: xuống LOW ở tick 6 -> 2.50 us HIGH.
-    // Các chân trên cùng GPIOB nên có thể set/reset đồng thời bằng một BSRR write.
-    for (uint8_t bit = 0; bit < 16; bit++)
+    // Rebuild all eight slots per bit, including the original separate falling edges.
+    for (unsigned bit = 0; bit < 16; ++bit)
     {
-        const int packetBit = 15 - bit;
-        const uint32_t base = (uint32_t)bit * 8UL;
-
-        buffer[base] = HIGH_MASK;
-
-        for (uint8_t motor = 0; motor < 4; motor++)
-        {
-            const bool one =
-                (packets[motor] & (1U << packetBit)) != 0;
-
-            uint32_t resetMask = 0;
-
-            switch (motor)
-            {
-                case 0: resetMask = RESET_MASK_M1; break;
-                case 1: resetMask = RESET_MASK_M2; break;
-                case 2: resetMask = RESET_MASK_M3; break;
-                default: resetMask = RESET_MASK_M4; break;
-            }
+        const uint16_t mask = 0x8000U >> bit;
+        const uint32_t lateReset =
+            ((packets[0] & mask) ? RESET_MASK_M1 : 0U) |
+            ((packets[1] & mask) ? RESET_MASK_M2 : 0U) |
+            ((packets[2] & mask) ? RESET_MASK_M3 : 0U) |
+            ((packets[3] & mask) ? RESET_MASK_M4 : 0U);
+
+        uint32_t *slots = buffer + bit * 8;
+        slots[0] = HIGH_MASK;
+        slots[1] = 0;
+        slots[2] = 0;
+        slots[3] = ALL_RESET_MASK ^ lateReset;
+        slots[4] = 0;
+        slots[5] = 0;
+        slots[6] = lateReset;
+        slots[7] = 0;
+    }
+    buffer[ACTIVE_SLOTS - 1] = ALL_RESET_MASK;
 
-            const uint32_t lowTick = one ? 6UL : 3UL;
-            buffer[base + lowTick] |= resetMask;
-        }
+    // Force word stores: the linked memset clears just one byte per iteration.
+    volatile uint32_t *words = buffer;
+    #pragma GCC unroll 8
+    for (unsigned slot = ACTIVE_SLOTS; slot < FRAME_SLOTS; ++slot)
+    {
+        words[slot] = 0;
     }
 
-    // Sau bit cuối, nếu bất kỳ bit nào bị lỗi timing thì vẫn ép LOW ở vùng idle.
-    buffer[ACTIVE_SLOTS - 1] |= ALL_RESET_MASK;
+    // Report the encoded packets for this bank without skipping future rebuilds.
+    const unsigned bank = (buffer == _dmaBuffer0) ? 0U : 1U;
+    memcpy(_appliedPacket[bank], packets, sizeof(_appliedPacket[bank]));
+    __DSB();
 }
 
 void Dshot4F405::configureTimerAndDma()
@@ -271,10 +273,10 @@ void Dshot4F405::begin()
     buildFrame(_dmaBuffer0, zero);
     buildFrame(_dmaBuffer1, zero);
 
-    _requested[0] = 0;
-    _requested[1] = 0;
-    _requested[2] = 0;
-    _requested[3] = 0;
+    _requestedValue[0] = 0;
+    _requestedValue[1] = 0;
+    _requestedValue[2] = 0;
+    _requestedValue[3] = 0;
 
     configureTimerAndDma();
 
@@ -288,19 +290,15 @@ void Dshot4F405::write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
     if (m3 > 2047U) m3 = 2047U;
     if (m4 > 2047U) m4 = 2047U;
 
-    // Chỉ cập nhật 4 word yêu cầu. Frame DMA đang chạy không bị sửa trực tiếp.
     const uint32_t primask = __get_PRIMASK();
     __disable_irq();
+    _requestedValue[0] = m1;
+    _requestedValue[1] = m2;
+    _requestedValue[2] = m3;
+    _requestedValue[3] = m4;
 
-    _requested[0] = m1;
-    _requested[1] = m2;
-    _requested[2] = m3;
-    _requested[3] = m4;
-
-    if (primask == 0)
-    {
-        __enable_irq();
-    }
+    __DMB();
+    __set_PRIMASK(primask);
 }
 
 void Dshot4F405::writeAll(uint16_t value)
@@ -313,10 +311,10 @@ void Dshot4F405::updateInactiveBufferFromRequested()
     uint16_t values[4];
 
     // Đọc 4 giá trị đã được ghi nguyên tử trong write().
-    values[0] = _requested[0];
-    values[1] = _requested[1];
-    values[2] = _requested[2];
-    values[3] = _requested[3];
+    values[0] = _requestedValue[0];
+    values[1] = _requestedValue[1];
+    values[2] = _requestedValue[2];
+    values[3] = _requestedValue[3];
 
     // CT=1 => DMA đang phát M1 (buffer1), buffer0 là buffer inactive.
     // CT=0 => DMA đang phát M0 (buffer0), buffer1 là inactive.
@@ -353,10 +351,10 @@ void Dshot4F405::stop()
 
     GPIOB->BSRR = ALL_RESET_MASK;
 
-    _requested[0] = 0;
-    _requested[1] = 0;
-    _requested[2] = 0;
-    _requested[3] = 0;
+    _requestedValue[0] = 0;
+    _requestedValue[1] = 0;
+    _requestedValue[2] = 0;
+    _requestedValue[3] = 0;
 
     _started = false;
 
@@ -368,6 +366,7 @@ void Dshot4F405::stop()
 
 void Dshot4F405::dmaIrqHandler()
 {
+    const uint32_t startCycles=DWT->CYCCNT;
     // Transfer complete: DMA vừa chuyển sang buffer còn lại.
     if (DMA2->HISR & (1UL << 11)) // TCIF5
     {
@@ -376,11 +375,51 @@ void Dshot4F405::dmaIrqHandler()
         if (_instance != nullptr)
         {
             _instance->updateInactiveBufferFromRequested();
+            const uint32_t cycles=uint32_t(DWT->CYCCNT-startCycles);
+            _instance->_irqCycles.fetch_add(cycles,std::memory_order_relaxed);
+            _instance->_irqCalls.fetch_add(1,std::memory_order_relaxed);
+            if(cycles>_instance->_irqMaxCycles.load(std::memory_order_relaxed))
+                _instance->_irqMaxCycles.store(cycles,std::memory_order_relaxed);
         }
     }
 }
 
+Dshot4F405::IrqTiming Dshot4F405::irqTiming() const{
+    return {_irqCalls.load(std::memory_order_relaxed),_irqCycles.load(std::memory_order_relaxed),
+            _irqMaxCycles.load(std::memory_order_relaxed)};
+}
+
+Dshot4F405::OutputState Dshot4F405::outputState() const
+{
+    OutputState result{};
+    // A task-level BASEPRI lock does not mask this priority-1 ISR. Take a
+    // brief PRIMASK snapshot of raw requests and applied packets; never format inside it.
+    const uint32_t primask=__get_PRIMASK();
+    __disable_irq();
+    for(unsigned motor=0;motor<4;++motor){
+        result.requested[motor]=_requestedValue[motor];
+        result.applied[0][motor]=_appliedPacket[0][motor];
+        result.applied[1][motor]=_appliedPacket[1][motor];
+    }
+    const uint32_t control=DMA2_Stream5->CR;
+    result.dmaErrors=DMA2->HISR&((1UL<<6)|(1UL<<8)|(1UL<<9));
+    result.remaining=uint16_t(DMA2_Stream5->NDTR);
+    result.activeBuffer=(control&DMA_SxCR_CT)?1U:0U;
+    result.timerEnabled=(TIM1->CR1&TIM_CR1_CEN)!=0;
+    result.dmaEnabled=(control&DMA_SxCR_EN)!=0;
+    __set_PRIMASK(primask);
+
+    // Keep Serial pkt fields encoded while doing CRC work outside the lock.
+    for (auto& value : result.requested)
+    {
+        value = makePacket(value, false);
+    }
+    return result;
+}
+
 extern "C" void DMA2_Stream5_IRQHandler(void)
 {
     Dshot4F405::dmaIrqHandler();
 }
+
+#pragma GCC pop_options
```

#### `Tune RTOS/Tune RTOS h/Dshot4F405.h` vs `include/Dshot4F405.h`
- Backup SHA-256: `167e8679212c807b62193c3bfbba44ecd38c2aa899b811374ea39460f9cc7711`
- Current SHA-256: `9adfab2ddd3036da959653233b453ee3747c2335a0b2ab2deee27c3f5983ad15`

```diff
diff --git a/Tune RTOS/Tune RTOS h/Dshot4F405.h b/include/Dshot4F405.h
--- a/Tune RTOS/Tune RTOS h/Dshot4F405.h
+++ b/include/Dshot4F405.h
@@ -1,6 +1,7 @@
 #pragma once
 
 #include <Arduino.h>
+#include <atomic>
 #include "stm32f4xx.h"
 
 class Dshot4F405
@@ -46,6 +47,17 @@ public:
     // Đây là member function nên nó tự có quyền truy cập các member private.
     static void dmaIrqHandler();
 
+    struct IrqTiming { uint32_t calls,cycles,maxCycles; };
+    IrqTiming irqTiming() const;
+    struct OutputState {
+        uint16_t requested[4],applied[2][4]; // Full encoded packets, including CRC.
+        uint32_t dmaErrors;
+        uint16_t remaining;
+        uint8_t activeBuffer;
+        bool timerEnabled,dmaEnabled;
+    };
+    OutputState outputState() const;
+
 private:
     static constexpr uint32_t HIGH_MASK =
         (1UL << 9) |   // PB9
@@ -64,12 +76,16 @@ private:
     alignas(4) uint32_t _dmaBuffer0[FRAME_SLOTS];
     alignas(4) uint32_t _dmaBuffer1[FRAME_SLOTS];
 
-    volatile uint16_t _requested[4];
+    volatile uint16_t _requestedValue[4]; // Raw 11-bit DShot values, encoded by buildFrame().
 
     uint32_t _timerClockHz;
     uint32_t _actualTickHz;
     bool _started;
 
+    // Diagnostics only. Every transfer complete still rebuilds the inactive bank.
+    uint16_t _appliedPacket[2][4]{};
+    std::atomic<uint32_t> _irqCalls{0}, _irqCycles{0}, _irqMaxCycles{0};
+
     static Dshot4F405 *_instance;
 
     static uint32_t getTimer1ClockHz();
```

#### `Tune RTOS/FlightManager.cpp` vs `src/FlightManager.cpp`
- Backup SHA-256: `8e47437ca829deec2faaec782f2b44e95cdc04aca3d486e0888b6e269bf4027d`
- Current SHA-256: `7f9812b5d740cab74e96fe062162604ddc57534a8c55ce2ec27438b1f9d97aca`

```diff
diff --git a/Tune RTOS/FlightManager.cpp b/src/FlightManager.cpp
--- a/Tune RTOS/FlightManager.cpp
+++ b/src/FlightManager.cpp
@@ -283,7 +283,6 @@ void FlightManager::update(
     // IMU chết -> Bắt buộc ngắt motor rơi tự do để tránh điên loạn
     if (!imuIsFresh(imu))
     {
-        AppTasks::recordDisarm(AppTasks::CutReason::Imu,state,imu,control,radio);
         forceDisarm(state);
         return;
     }
@@ -295,7 +294,6 @@ void FlightManager::update(
     {
         state.flipFaultLatched = true;
         state.flipArmSwitchReleased = false;
-        AppTasks::recordDisarm(AppTasks::CutReason::Flip,state,imu,control,radio);
         forceDisarm(state);
     }
 
@@ -314,7 +312,6 @@ void FlightManager::update(
         }
         else
         {
-            AppTasks::recordDisarm(AppTasks::CutReason::FlipLatch,state,imu,control,radio);
             forceDisarm(state);
             return;
         }
@@ -324,7 +321,6 @@ void FlightManager::update(
     // Nếu mất sóng (Failsafe) thì phớt lờ nút ARM để chạy tiếp xuống code hạ cánh!
     if (!control.armSwitchEnabled && !isFailsafe)
     {
-        AppTasks::recordDisarm(AppTasks::CutReason::Switch,state,imu,control,radio);
         forceDisarm(state);
         return;
     }
@@ -418,7 +414,6 @@ void FlightManager::update(
         {
              if (state.rawThrottleUs <= 1120.0f && state.relativeAltitudeCm < TAKEOFF_HEIGHT_CM)
              {
-                 AppTasks::recordDisarm(AppTasks::CutReason::RcTakeoff,state,imu,control,radio);
                  forceDisarm(state);
                  return;
              }
@@ -479,7 +474,6 @@ void FlightManager::update(
             }
             else if (static_cast<uint32_t>(nowMs - state.landingStartMs) >= LAND_DISARM_MS) // Confirm ground contact for 0.5 s before DISARM
             {
-                AppTasks::recordDisarm(AppTasks::CutReason::Landed,state,imu,control,radio);
                 forceDisarm(state);
                 return;
             }
```

#### `Tune RTOS/AppTasks.cpp` vs `src/AppTasks.cpp`
- Backup SHA-256: `0133a6966f5ef5b70d72b0a5f516d08dede554348952867ac5211a575607c93f`
- Current SHA-256: `b2c7d5cc13e43dfe4ba1e631be0e3d5bb3f532ed644abad7bc4f63af4276d399`

```diff
diff --git a/Tune RTOS/AppTasks.cpp b/src/AppTasks.cpp
--- a/Tune RTOS/AppTasks.cpp
+++ b/src/AppTasks.cpp
@@ -1,6 +1,7 @@
 #include "CcmRam.h"
 #include <STM32FreeRTOS.h>
 #include <Arduino.h>
+#include <HardwareTimer.h>
 #include "AppTasks.h"
 #include "AppExchange.h"
 #include "Dshot4F405.h"
@@ -35,31 +36,37 @@ static_assert(USBD_IRQ_PRIO >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
               "USB allocator locks require an RTOS-safe IRQ priority");
 
 namespace {
-constexpr uint32_t RATE_STACK_WORDS = 2304; // 9 KiB, including FPU context.
+constexpr uint32_t RATE_STACK_WORDS = 2048; // 8 KiB, including FPU context.
 constexpr UBaseType_t RATE_PRIORITY = tskIDLE_PRIORITY + 5;
 constexpr UBaseType_t RADIO_PRIORITY = tskIDLE_PRIORITY + 4;
-constexpr UBaseType_t IO_PRIORITY = tskIDLE_PRIORITY + 2;
-constexpr UBaseType_t ESTIMATOR_PRIORITY = tskIDLE_PRIORITY + 3;
+constexpr UBaseType_t IO_PRIORITY = tskIDLE_PRIORITY + 3;
+constexpr UBaseType_t ESTIMATOR_PRIORITY = tskIDLE_PRIORITY + 2;
+constexpr UBaseType_t BACKGROUND_PRIORITY = tskIDLE_PRIORITY + 1;
+static_assert(BACKGROUND_PRIORITY<ESTIMATOR_PRIORITY,"Background must yield to ESKF");
 constexpr uint32_t TELEMETRY_INTERVAL_US=20000; // 50 Hz diagnostics; all IMU samples still reach ESKF.
-static_assert(RATE_PRIORITY>RADIO_PRIORITY&&RADIO_PRIORITY>ESTIMATOR_PRIORITY&&
-              ESTIMATOR_PRIORITY>IO_PRIORITY,"Rate and Radio must preempt the estimator");
+static_assert(RATE_PRIORITY>RADIO_PRIORITY&&RADIO_PRIORITY>IO_PRIORITY&&
+              IO_PRIORITY>ESTIMATOR_PRIORITY,"Estimator backlog must not starve I/O");
 CCM_ZERO StaticTask_t rateTaskStorage;
 StackType_t rateStack[RATE_STACK_WORDS];
 CCM_ZERO StaticTask_t idleTaskStorage;
 CCM_ZERO StackType_t idleStack[configMINIMAL_STACK_SIZE];
 CCM_ZERO StaticTask_t radioTaskStorage;
-StackType_t radioStack[2048];
+StackType_t radioStack[1024];
 CCM_ZERO StaticTask_t uartTaskStorage;
-StackType_t uartStack[2048];
+StackType_t uartStack[1536];
 CCM_ZERO StaticTask_t sensorTaskStorage;
-StackType_t sensorStack[2048];
+StackType_t sensorStack[1024];
 
 CCM_ZERO StaticTask_t estimatorTaskStorage;
-CCM_ZERO StackType_t estimatorStack[4096];
+CCM_ZERO StackType_t estimatorStack[1536];
 TaskHandle_t estimatorHandle=nullptr;
 void estimatorTask(void*);
 
-TaskHandle_t taskHandles[6]={}; // Rate, delayed ESKF, radio, UART, I2C, idle
+CCM_ZERO StaticTask_t backgroundTaskStorage;
+StackType_t backgroundStack[1536];
+TaskHandle_t backgroundHandle=nullptr;
+void backgroundTask(void*);
+TaskHandle_t taskHandles[7]={}; // Rate, delayed ESKF, radio, UART, I2C, idle
 AppMessages::RateTiming timingWindow,timingPublished;
 uint32_t timingStartUs=0;
 struct RadioTiming { uint32_t jobs=0,maxUs[4]={}; } radioTiming;
@@ -110,10 +117,10 @@ void waitForNextPeriod(TickType_t& wake,TickType_t period){
     if(TickType_t(now-wake)>=period)wake=now;
     vTaskDelayUntil(&wake,period);
 }
-void taskCpuShares(unsigned (&share)[6]){
-    static uint32_t previous[6]={},lastUs=0;
+void taskCpuShares(unsigned (&share)[7]){
+    static uint32_t previous[7]={},lastUs=0;
     const uint32_t now=micros(),elapsed=uint32_t(now-lastUs);
-    for(unsigned i=0;i<6;++i){
+    for(unsigned i=0;i<7;++i){
         if(!taskHandles[i])continue;
         TaskStatus_t info{};
         // Skip stack scanning and task-state inspection; never suspend the
@@ -125,16 +132,8 @@ void taskCpuShares(unsigned (&share)[6]){
     }
     lastUs=now;
 }
-struct CutEvent {
-    uint32_t count,ms,reason,phase,flags,imuAge,reportAge,faults,rejects,rcAge;
-} cut{};
-StaticTask_t serialTaskStorage;
-StackType_t serialStack[2048];
-TaskHandle_t serialHandle=nullptr;
-
-void printTiming(){
-    static AppMessages::FlightState flight;
-    static char line[1088];static size_t length=0,offset=0;static uint32_t last=0;
+void printTiming(const AppMessages::FlightState& flight){
+    static char line[1664];static size_t length=0,offset=0;static uint32_t last=0;
     // STM32duino's USBSerial::operator bool() waits 10 ms on every call.
     // Read DTR directly so diagnostics cannot stall Radio or starve the ESKF.
     if(!Serial.dtr()){length=offset=0;return;}
@@ -144,36 +143,48 @@ void printTiming(){
             reinterpret_cast<const uint8_t*>(line+offset),n);}
         return;
     }
-    if(uint32_t(millis()-last)<500 || !AppExchange::read(flight) || !flight.timing.samples)return;
+    if(!flight.timing.samples||uint32_t(millis()-last)<500)return;
     last=millis();const auto& t=flight.timing;
     unsigned stack[5]={};for(unsigned i=0;i<5;++i)
         if(taskHandles[i])stack[i]=uxTaskGetStackHighWaterMark(taskHandles[i]);
-    unsigned cpu[6]={};taskCpuShares(cpu);
+    unsigned cpu[7]={};taskCpuShares(cpu);
     static AppMessages::SensorResponse sensors;
     static AppMessages::UartResponse uart;
     static AppMessages::NavigationReport navigation;
     AppExchange::read(sensors);AppExchange::read(uart);AppExchange::read(navigation);
     const auto& imu=flight.drone.imu;const auto& est=navigation.estimate;
     const auto& b=sensors.barometer;const auto& p=sensors.power;
-
-    const auto& motors=flight.motors;
+    RadioLink::Diagnostics radio;
+    RadioTiming radioWindow;
     taskENTER_CRITICAL();
-    const CutEvent event=cut;
-    const auto radio=RadioLink::diagnostics();
-    const RadioTiming stats=radioTiming;
-    radioTiming={};
+    radio=RadioLink::diagnostics();radioWindow=radioTiming;radioTiming={};
     taskEXIT_CRITICAL();
+    const auto irq=dshot4.irqTiming();
+    const auto output=dshot4.outputState();
+    const auto& motors=flight.motors;
+    static Dshot4F405::IrqTiming previousIrq{};static uint32_t irqSampleUs=0,previousCycles=0;
+    const uint32_t irqNow=micros(),irqElapsed=uint32_t(irqNow-irqSampleUs);
+    const uint32_t currentCycles=DWT->CYCCNT;
+    const unsigned cyclesPerObservedUs=irqSampleUs&&irqElapsed?
+        unsigned((uint64_t(uint32_t(currentCycles-previousCycles))+irqElapsed/2)/irqElapsed):0;
+    const uint32_t cyclesPerUs=SystemCoreClock/1000000U;
+    const unsigned irqShare=irqSampleUs&&irqElapsed?
+        unsigned(uint64_t(uint32_t(irq.cycles-previousIrq.cycles))*100/(uint64_t(irqElapsed)*cyclesPerUs)):0;
+    const unsigned irqHz=irqSampleUs&&irqElapsed?
+        unsigned(uint64_t(uint32_t(irq.calls-previousIrq.calls))*1000000/irqElapsed):0;
+    previousIrq=irq;irqSampleUs=irqNow;previousCycles=currentCycles;
     const int count=snprintf(line,sizeof(line),
-        "RTOS cut=%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u"
+        "RTOS n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u"
         " io=%lu/%lu/%lu imu=%u/%u/%u est=%u/%u/%lu adc=%u/%u pAge=%lu baro=%u/%u/%lu mtf=%u/%u"
         " rx=%u/%lu ack=%lu/%lu spi=%u/%02X/%lu/%u/%lX/%lX cpu=%u/%u/%u/%u/%u/%u"
-        " rJobs=%lu rp=%lu/%lu/%lu/%lu rate=%lu/%lu/%lu/%lu estAge=%lu arm=%u z=%u/%u"
+        " irq=%u/%u/%lu cycUs=%u rJobs=%lu rp=%lu/%lu/%lu/%lu rate=%lu/%lu/%lu/%lu estAge=%lu arm=%u z=%u/%u"
         " armed=%u motorUs=%u/%u/%u/%u ms=%lu phase=%u baseUs=%d mixUs=%d/%d/%d"
         " minUs=%u/%u/%u/%u stopEvt=%lu/%lu/%lu/%lu disarmEvt=%lu"
-        " lastStop=%u/%lu/%u/%d/%d/%d/%d"
+        " lastStop=%u/%lu/%u/%d/%d/%d/%d pkt=%04X/%04X/%04X/%04X pb9=%04X/%04X dma=%u/%u/%u/%u/%lX"
         " sw=%u rf=%lu/%lu/%lu/%lu/%u/%u ui=%lu/%lu/%lu/%04X"
-        " sync=%lu/%lu/%lu/%lu/%lu/%ld/%ld/%ld\n",
-        (unsigned long)event.count,(unsigned long)event.ms,(unsigned long)event.reason,(unsigned long)event.phase,(unsigned long)event.flags,(unsigned long)event.imuAge,(unsigned long)event.reportAge,(unsigned long)event.faults,(unsigned long)event.rejects,(unsigned long)event.rcAge,
+        " sync=%lu/%lu/%lu/%lu/%lu/%ld/%ld/%ld"
+        " pollMaxUs=%lu rxFull=%lu staleDrain=%lu ackReject=%lu down=%lu/%lu/%lu/%lu/%lu turn=%lu/%lu/%lu/%lu"
+        " reject=%u/%lu/%ld/%lu/%ld/%u/%u/%u/%lu/%lu bg=%u/%u\n",
         (unsigned long)t.samples,(unsigned long)t.windowUs,(unsigned long)t.dtMin,
         (unsigned long)t.dtMax,(unsigned long)t.workMax,(unsigned long)t.late,
         (unsigned long)AppExchange::runtimeDiagnostics().inputOverflow.load(),
@@ -192,9 +203,9 @@ void printTiming(){
         (unsigned long)flight.imuIo.timeouts,unsigned(flight.imuIo.lastWait),
         (unsigned long)flight.imuIo.lastStatus,(unsigned long)flight.imuIo.lastControl,
         cpu[0],cpu[1],cpu[2],cpu[3],cpu[4],cpu[5],
-        (unsigned long)stats.jobs,
-        (unsigned long)stats.maxUs[0],(unsigned long)stats.maxUs[1],
-        (unsigned long)stats.maxUs[2],(unsigned long)stats.maxUs[3],
+        irqShare,irqHz,(unsigned long)(irq.maxCycles/cyclesPerUs),cyclesPerObservedUs,(unsigned long)radioWindow.jobs,
+        (unsigned long)radioWindow.maxUs[0],(unsigned long)radioWindow.maxUs[1],
+        (unsigned long)radioWindow.maxUs[2],(unsigned long)radioWindow.maxUs[3],
         (unsigned long)t.stageMaxUs[0],(unsigned long)t.stageMaxUs[1],
         (unsigned long)t.stageMaxUs[2],(unsigned long)t.stageMaxUs[3],
         (unsigned long)navigation.inputAgeUs,unsigned(flight.motorBlocks),
@@ -212,6 +223,10 @@ void printTiming(){
         unsigned(motors.lastStopPhase),diagnosticUs(motors.lastStopBaseUs),
         diagnosticUs(motors.lastStopCorrectionUs[0]),diagnosticUs(motors.lastStopCorrectionUs[1]),
         diagnosticUs(motors.lastStopCorrectionUs[2]),
+        unsigned(output.requested[0]),unsigned(output.requested[1]),unsigned(output.requested[2]),unsigned(output.requested[3]),
+        unsigned(output.applied[0][0]),unsigned(output.applied[1][0]),
+        unsigned(output.timerEnabled),unsigned(output.dmaEnabled),unsigned(output.activeBuffer),
+        unsigned(output.remaining),(unsigned long)output.dmaErrors,
         unsigned(flight.drone.control.armSwitchEnabled),
         (unsigned long)radio.rcPackets,(unsigned long)radio.rcLost,
         (unsigned long)(radio.rcPackets?uint32_t(millis()-radio.rcLastMs):UINT32_MAX),
@@ -223,21 +238,23 @@ void printTiming(){
         (unsigned long)flight.predictor.rejectedReports,(unsigned long)flight.predictor.reportAgeUs,
         (unsigned long)flight.predictor.maxReportAgeUs,
         diagnosticScaled(flight.predictor.angleErrorRad,57295.7795f),
-        diagnosticScaled(flight.predictor.velocityErrorMps,1000),diagnosticScaled(flight.predictor.positionErrorM,1000));
-    length=count>0?min(size_t(count),sizeof(line)-1):0;offset=0;
-}
-
-void serialTask(void*){
-    ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
-    for(;;){
-        const uint32_t startUs=micros();
-        printTiming();
-        const uint32_t elapsed=micros()-startUs;
-        taskENTER_CRITICAL();
-        radioTiming.maxUs[3]=max(radioTiming.maxUs[3],elapsed);
-        taskEXIT_CRITICAL();
-        vTaskDelay(pdMS_TO_TICKS(4));
+        diagnosticScaled(flight.predictor.velocityErrorMps,1000),diagnosticScaled(flight.predictor.positionErrorM,1000),
+        (unsigned long)radio.pollMaxGapUs,(unsigned long)radio.rxFullPolls,
+        (unsigned long)radio.staleDrains,(unsigned long)radio.ackRejected,
+        (unsigned long)radio.downDone,(unsigned long)radio.downFailed,
+        (unsigned long)radio.downLate,(unsigned long)radio.downEmpty,(unsigned long)radio.downMaxUs,
+        (unsigned long)radio.turnMinUs,(unsigned long)radio.turnMaxUs,
+        (unsigned long)radio.lateGrant,(unsigned long)radio.lateStart,
+        unsigned(flight.predictor.rejectReason),(unsigned long)flight.predictor.rejectAgeUs,
+        (long)flight.predictor.rejectRawDeltaUs,(unsigned long)flight.predictor.rejectReplayDtUs,
+        (long)flight.predictor.rejectHistoryGapUs,unsigned(flight.predictor.latchReason),
+        unsigned(flight.predictor.latched),unsigned(flight.predictor.rejectArmed),
+        (unsigned long)flight.predictor.rejectAtUs,(unsigned long)flight.predictor.lastGoodAgeUs,
+        cpu[6],unsigned(uxTaskGetStackHighWaterMark(backgroundHandle)));
+    if(count<0||size_t(count)>=sizeof(line)){
+        length=offset=0;return; // Never emit a truncated CSV record.
     }
+    length=count>0?min(size_t(count),sizeof(line)-1):0;offset=0;
 }
 
 void sensorTask(void*)
@@ -320,56 +337,111 @@ void uartTask(void*)
 AppMessages::UartRequest uartRequest;
 AppMessages::UartResponse uartResponse;
 
+// TIM7 is a one-shot alarm. SPI and all radio state stay in RadioTask.
+void wakeRadio(){
+    BaseType_t higher=pdFALSE;
+    vTaskNotifyGiveFromISR(taskHandles[2],&higher);
+    portYIELD_FROM_ISR(higher);
+}
+void initRadioAlarm(){
+    static HardwareTimer alarm(TIM7);
+    alarm.setInterruptPriority(7,0);
+    alarm.setPrescaleFactor(alarm.getTimerClkFreq()/1000000U);
+    TIM7->CR1=TIM_CR1_OPM; // no ARR preload
+    TIM7->EGR=TIM_EGR_UG;
+    TIM7->SR=0;
+    alarm.attachInterrupt(wakeRadio);
+}
+void waitRadioAlarm(uint32_t delayUs){
+    if(!delayUs)return;
+    TIM7->ARR=delayUs-1;
+    TIM7->CNT=0;
+    TIM7->SR=0;
+    TIM7->CR1=TIM_CR1_OPM|TIM_CR1_CEN;
+    // Bound a missed alarm even if its IRQ never reaches FreeRTOS.
+    if(!ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(3))){
+        taskENTER_CRITICAL();
+        TIM7->CR1=TIM_CR1_OPM;
+        TIM7->SR=0;
+        NVIC_ClearPendingIRQ(TIM7_IRQn);
+        taskEXIT_CRITICAL();
+        ulTaskNotifyTake(pdTRUE,0);
+    }
+}
 void radioTask(void*)
 {
     static AppMessages::RadioRequest startup;
     static AppMessages::RadioResponse response;
     AppExchange::receive(startup);
     configASSERT(startup.job==AppMessages::RadioJob::Begin);
+    initRadioAlarm();
     RadioLink::begin(response.input.radio);
     response.profile=Telemetry::profile();
     AppExchange::publish(response.input);
     AppExchange::reply(response);
-    static AppMessages::FlightState flight;
-    static AppMessages::TelemetryState telemetry;
-    uint32_t telemetryReadUs=0;
+    xTaskNotifyGive(backgroundHandle); // Telemetry::begin has completed.
+    static AppMessages::FlightStatus flight;
     TickType_t wake=xTaskGetTickCount();
     for(;;){
         const uint32_t radioStartUs=micros();
         AppExchange::read(flight);
-        RadioLink::poll(response.input,flight.drone.altitude);
+        // Only configuration needs the arm gate. Do not copy the full navigation state at 1 kHz.
+        const bool blockConfig=flight.armed || flight.armSwitchEnabled ||
+            !flight.publishedUs || uint32_t(micros()-flight.publishedUs)>=100000U;
+        const bool changed=RadioLink::poll(response.input,blockConfig);
         const uint32_t pollDoneUs=micros();
         for(unsigned i=0;i<response.input.tuningCount;++i)
             AppExchange::send(response.input.tuning[i]);
-        AppExchange::publish(response.input);
+        if(changed)AppExchange::publish(response.input);
+        const uint32_t radioExchangeDoneUs=micros();
+
+        // Count RC exchanges as preparation credits. No formatting in this task.
+        for(unsigned i=0;i<response.input.exchanges;++i)xTaskNotifyGive(backgroundHandle);
+        const uint32_t telemetryDoneUs=micros();
+        const uint32_t radioDoneUs=micros();
+        const uint32_t stages[4]={uint32_t(pollDoneUs-radioStartUs),
+            uint32_t(radioExchangeDoneUs-pollDoneUs),uint32_t(telemetryDoneUs-radioExchangeDoneUs),
+            uint32_t(radioDoneUs-telemetryDoneUs)};
+        ++radioTiming.jobs;
+        for(unsigned i=0;i<4;++i)radioTiming.maxUs[i]=max(radioTiming.maxUs[i],stages[i]);
+        uint32_t delayUs=0;
+        if(RadioLink::nextWake(delayUs)){
+            waitRadioAlarm(delayUs);
+            wake=xTaskGetTickCount();
+        }else waitForNextPeriod(wake,pdMS_TO_TICKS(1));
+    }
+}
+void backgroundTask(void*){
+    ulTaskNotifyTake(pdTRUE,portMAX_DELAY); // Startup handshake from radio owner.
+    static AppMessages::FlightState flight;
+    static AppMessages::TelemetryState telemetry;
+    uint32_t telemetryReadUs=0;
+    TickType_t wake=xTaskGetTickCount();
+    for(;;){
+        const uint32_t credits=ulTaskNotifyTake(pdTRUE,0);
+        AppExchange::read(flight);
         AppMessages::TuningAck ack;
         while(AppExchange::take(ack)){
             if(ack.pid)Telemetry::requestPidAck();
             if(ack.position)Telemetry::requestPositionAck();
             if(ack.altitude)Telemetry::requestAltitudeAck();
         }
-        const uint32_t radioExchangeDoneUs=micros();
-        // Slow telemetry is independent of the 500 Hz navigation mailbox.
         const uint32_t nowUs=micros();
         if(!telemetryReadUs||uint32_t(nowUs-telemetryReadUs)>=TELEMETRY_INTERVAL_US){
             AppExchange::read(telemetry);telemetryReadUs=nowUs;
         }
-        // Basic UI/ACK traffic works even before the estimator publishes.
         telemetry.snapshot.drone=flight.drone;
         telemetry.snapshot.altitudeTuning=flight.altitudeTuning;
         Telemetry::captureBarometer(telemetry.snapshot);
-        for(unsigned i=0;i<response.input.exchanges;++i)Telemetry::update(telemetry.snapshot);
+        // One queued packet maximum. Discard excess credits after a stall.
+        if(credits&&Telemetry::canPrepare())Telemetry::update(telemetry.snapshot);
         const auto receipts=Telemetry::takeReceipts();
         if(receipts.altitudeQueued)AppExchange::send(AppMessages::EstimatorCommand{
             AppMessages::EstimatorCommandKind::AltitudeReceipt,receipts.altitudeUs});
         if(receipts.waitQueued)AppExchange::send(AppMessages::EstimatorCommand{
             AppMessages::EstimatorCommandKind::WaitReceipt,receipts.waitSequence});
-        const uint32_t telemetryDoneUs=micros();
-        const uint32_t stages[3]={uint32_t(pollDoneUs-radioStartUs),
-            uint32_t(radioExchangeDoneUs-pollDoneUs),uint32_t(telemetryDoneUs-radioExchangeDoneUs)};
-        ++radioTiming.jobs;
-        for(unsigned i=0;i<3;++i)radioTiming.maxUs[i]=max(radioTiming.maxUs[i],stages[i]);
-        waitForNextPeriod(wake,pdMS_TO_TICKS(4));
+        printTiming(flight);
+        waitForNextPeriod(wake,pdMS_TO_TICKS(2));
     }
 }
 AppMessages::RadioRequest radioRequest;
@@ -388,11 +460,10 @@ void estimatorTask(void*)
     static AppMessages::NavigationReport report;
     static AppMessages::TelemetryState telemetry;
     uint32_t telemetryUs=0;
-    bool loggingSet=false, motionArmed=false;
+    bool loggingSet=false;
     for(;;){
         ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
         if(!loggingSet){NavigationEstimator::setWindLogging(radioProfile==Telemetry::Profile::Wind);loggingSet=true;}
-        TickType_t ioTurn=xTaskGetTickCount();
         while(AppExchange::take(input)){
             report.inputAgeUs=uint32_t(micros()-input.raw.sampleUs);
             AppExchange::read(uart);AppExchange::read(sensors);
@@ -412,6 +483,7 @@ void estimatorTask(void*)
             NavigationEstimator::update(state,input.raw,input.rawHealthy);
             NavigationMeasurements::update(state.imu,state.mtf,state.position);
             HomeReference::update(state.imu,state.gps,state.altitude.armed);
+            MotionMonitor::update(state.imu,state.mtf,state.gps,state.barometer,state.altitude,state.position);
             report.estimate=NavigationEstimator::output();report.position=state.position;
             report.verticalAcceleration=state.imu.accZMps2;
             NavigationEstimator::correctionState(report.angleRate,report.velocitySum,report.positionSum);
@@ -419,24 +491,12 @@ void estimatorTask(void*)
             ++report.processedSamples;
             AppExchange::publish(report);
             const uint32_t nowUs=micros();
-            const bool telemetryDue=!telemetryUs||
-                uint32_t(nowUs-telemetryUs)>=TELEMETRY_INTERVAL_US;
-            if(telemetryDue||motionArmed!=state.altitude.armed){
-                MotionMonitor::update(state.imu,state.mtf,state.gps,state.barometer,state.altitude,state.position);
-                motionArmed=state.altitude.armed;
-            }
-            if(telemetryDue){
+            if(!telemetryUs||uint32_t(nowUs-telemetryUs)>=TELEMETRY_INTERVAL_US){
                 AppExchange::read(flight);
                 Telemetry::captureSnapshot(telemetry.snapshot,state,
-                    radioProfile==Telemetry::Profile::PositionWaitDebug,&flight.altitudeTuning);
+                    flight.drone.radio.tuneStream && radioProfile==Telemetry::Profile::PositionWaitDebug,&flight.altitudeTuning);
                 AppExchange::publish(telemetry);telemetryUs=nowUs;
             }
-            // A sustained backlog must still leave a turn for UART and I2C.
-            if(AppExchange::imuPending() &&
-               xTaskGetTickCount()-ioTurn>=pdMS_TO_TICKS(12)){
-                vTaskDelay(1);
-                ioTurn=xTaskGetTickCount();
-            }
         }
     }
 }
@@ -471,7 +531,6 @@ void rateTask(void*)
     AppTasks::initializeFlight();
     AppExchange::closeStartup();
     taskHandles[5]=xTaskGetIdleTaskHandle();
-    xTaskNotifyGive(serialHandle);
     configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
     configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);
 
@@ -490,19 +549,19 @@ namespace AppTasks {
     // All four NVIC bits are preemption priority bits, as required by CM4F.
     HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
     AppExchange::begin();
-    serialHandle=xTaskCreateStatic(serialTask,"SerialLog",2048,nullptr,
-        tskIDLE_PRIORITY+1,serialStack,&serialTaskStorage);
-    configASSERT(serialHandle);
-    estimatorHandle=xTaskCreateStatic(estimatorTask,"DelayedESKF",4096,nullptr,
+    estimatorHandle=xTaskCreateStatic(estimatorTask,"DelayedESKF",1536,nullptr,
         ESTIMATOR_PRIORITY,estimatorStack,&estimatorTaskStorage);
     taskHandles[1]=estimatorHandle;configASSERT(estimatorHandle);
-    taskHandles[2]=xTaskCreateStatic(radioTask,"RadioTask",2048,nullptr,
+    taskHandles[2]=xTaskCreateStatic(radioTask,"RadioTask",1024,nullptr,
         RADIO_PRIORITY,radioStack,&radioTaskStorage);
-    taskHandles[3]=xTaskCreateStatic(uartTask,"UartSensors",2048,nullptr,
+    taskHandles[3]=xTaskCreateStatic(uartTask,"UartSensors",1536,nullptr,
         IO_PRIORITY,uartStack,&uartTaskStorage);
-    taskHandles[4]=xTaskCreateStatic(sensorTask,"I2cPower",2048,nullptr,
+    taskHandles[4]=xTaskCreateStatic(sensorTask,"I2cPower",1024,nullptr,
         IO_PRIORITY,sensorStack,&sensorTaskStorage);
     configASSERT(taskHandles[2]&&taskHandles[3]&&taskHandles[4]);
+    backgroundHandle=xTaskCreateStatic(backgroundTask,"TelemetrySerial",1536,nullptr,
+        BACKGROUND_PRIORITY,backgroundStack,&backgroundTaskStorage);
+    taskHandles[6]=backgroundHandle;configASSERT(backgroundHandle);
     const TaskHandle_t task = xTaskCreateStatic(rateTask, "RateTask",
         RATE_STACK_WORDS, nullptr, RATE_PRIORITY, rateStack, &rateTaskStorage);
     taskHandles[0]=task;configASSERT(task != nullptr);
@@ -510,20 +569,6 @@ namespace AppTasks {
     appRtosFailure(); // A working scheduler must not return to Arduino main().
 }
 
-void recordDisarm(CutReason reason,const AltitudeControlState& state,const ImuState& imu,
-                  const ControlState& control,const RadioState& radio){
-    if(!state.armed)return;
-    const auto& out=NavigationRuntime::output();
-    const auto& sync=NavigationRuntime::diagnostics();
-    const uint32_t flags=(control.armSwitchEnabled?1u:0u)|(radio.linkActive?2u:0u)|
-        (imu.initialized?4u:0u)|(imu.rawHealthy?8u:0u)|(imu.attitudeHealthy?16u:0u)|
-        (out.healthy?32u:0u)|(out.heightValid?64u:0u)|(out.ready?128u:0u)|
-        (state.pilotControlEnabled?256u:0u);
-    const uint32_t us=micros(),ms=millis();
-    cut={cut.count+1,ms,uint32_t(reason),uint32_t(state.phase),flags,
-         imu.lastUpdateUs?us-imu.lastUpdateUs:UINT32_MAX,sync.reportAgeUs,out.faultMask,
-         sync.rejectedReports,radio.lastPacketTimeMs?ms-radio.lastPacketTimeMs:UINT32_MAX};
-}
 void notifyEstimator(){xTaskNotifyGive(estimatorHandle);}
 void recordTiming(uint32_t costUs,uint32_t intervalUs,const uint32_t (&stageUs)[4]){
     const uint32_t now=micros();if(!timingStartUs)timingStartUs=now;
@@ -539,17 +584,8 @@ void recordTiming(uint32_t costUs,uint32_t intervalUs,const uint32_t (&stageUs)[
 void publishFlight(const DroneState& s){
     AppExchange::publish(AppMessages::FlightStatus{micros(),s.altitude.armed,s.control.armSwitchEnabled});
     static AppMessages::FlightState flight;
-    const uint32_t nowUs=micros();
-    recordMotorDiagnostics(s,nowUs);
-    // Keep the radio arm gate current even between display snapshots.
-    if(flight.publishedUs && uint32_t(nowUs-flight.publishedUs)<TELEMETRY_INTERVAL_US &&
-       flight.drone.altitude.armed==s.altitude.armed &&
-       flight.drone.control.armSwitchEnabled==s.control.armSwitchEnabled &&
-       flight.drone.altitude.phase==s.altitude.phase)return;
-    flight.drone=s;
-    flight.publishedUs=nowUs;
-    flight.altitudeTuning=AltitudeController::tuning();
-    flight.motors=motorDiagnostics;
+    flight.drone=s;flight.publishedUs=micros();flight.altitudeTuning=AltitudeController::tuning();
+    recordMotorDiagnostics(s,flight.publishedUs);flight.motors=motorDiagnostics;
     flight.predictor=NavigationRuntime::diagnostics();
     flight.imuIo=ImuICM20602::diagnostics();
     flight.motorBlocks=NavigationRuntime::motorBlockReasons();
```

#### `Tune RTOS/Tune RTOS h/AppConfig.h` vs `include/AppConfig.h`
- Backup SHA-256: `8a3f9d404f8ef36649050a042821ea85093759cb31f5001bad39ba8cf019621f`
- Current SHA-256: `def33254e178bab53e0a98a4e91618321e6e703c7833e9da9c64f61db76ddcd1`

```diff
diff --git a/Tune RTOS/Tune RTOS h/AppConfig.h b/include/AppConfig.h
--- a/Tune RTOS/Tune RTOS h/AppConfig.h
+++ b/include/AppConfig.h
@@ -6,7 +6,7 @@ namespace AppConfig
 {
     // nRF24
     constexpr uint8_t RADIO_CHANNEL = 76;
-    constexpr uint8_t RADIO_ADDRESS[6] = "DRN01";
+    // Pipe addresses are shared in RadioProtocol.h.
     constexpr uint32_t LINK_TIMEOUT_MS = 300;
 
     // Chu kỳ module
```

#### `Tune RTOS/platformio.ini` vs `platformio.ini`
- Backup SHA-256: `821f3d9b3e581fe41101c8cd7d29713bf06ee44569722a8255872c49d0abd673`
- Current SHA-256: `babac3282b691868ead4aa41519bfe4e21c27b8c03cf4e5e571fd3f30945fca1`

```diff
diff --git a/Tune RTOS/platformio.ini b/platformio.ini
--- a/Tune RTOS/platformio.ini
+++ b/platformio.ini
@@ -1,63 +1,25 @@
-; Standalone RTOS bench build. Sources and headers stay inside this folder.
-[platformio]
-default_envs = rtos_f405
-src_dir = .
-include_dir = Tune RTOS h
-build_dir = .pio/build
-libdeps_dir = .pio/libdeps
-
-[env:rtos_f405]
-platform = ststm32@19.4.0
+[env:genericSTM32F405RG]
+platform = ststm32
 board = genericSTM32F405RG
 board_build.ldscript = ldscript_ccm.ld
 framework = arduino
+
 upload_protocol = stlink
-monitor_port = COM4
+
 monitor_speed = 115200
 monitor_dtr = 1
 
 build_flags =
-    -I"Tune RTOS h"
-    -DPIO_FRAMEWORK_ARDUINO_ENABLE_CDC
-    -DUSBCON
+    ; Also expose the application RTOS config to the library's C sources.
+    -Iinclude
+    -D PIO_FRAMEWORK_ARDUINO_ENABLE_CDC
+    -D USBCON
     -DSD_BUS_WIDE=SD_BUS_WIDE_1B
+    ; USB CDC allocates from its IRQ; keep it below the RTOS syscall ceiling.
     -DUSBD_IRQ_PRIO=6
+    ; STM32duino Wire transaction timeout, milliseconds at the 1 kHz HAL tick.
     -DI2C_TIMEOUT_TICK=3
 
 lib_deps =
-    nrf24/RF24@1.6.2
+    nrf24/RF24@^1.6.1
     stm32duino/STM32duino FreeRTOS@10.3.3
-
-; Explicit source list excludes .pio, headers and temporary verification files.
-build_src_filter =
-    -<*>
-    +<AltitudeController.cpp>
-    +<AppExchange.cpp>
-    +<AppTasks.cpp>
-    +<AttitudeController.cpp>
-    +<BarometerBMP388.cpp>
-    +<Debug.cpp>
-    +<Dshot4F405.cpp>
-    +<EscDshot.cpp>
-    +<FlightManager.cpp>
-    +<GpsAutoConfig.cpp>
-    +<GpsParser.cpp>
-    +<GpsQuality.cpp>
-    +<GpsReader.cpp>
-    +<HomeReference.cpp>
-    +<ImuICM20602.cpp>
-    +<Magnetometer.cpp>
-    +<MotionMonitor.cpp>
-    +<MotorMixer.cpp>
-    +<NavigationEskf.cpp>
-    +<NavigationEstimator.cpp>
-    +<NavigationMeasurements.cpp>
-    +<NavigationRuntime.cpp>
-    +<OpticalFlowMTF.cpp>
-    +<ParameterManager.cpp>
-    +<PositionController.cpp>
-    +<PowerMonitor.cpp>
-    +<RadioLink.cpp>
-    +<SensorI2c.cpp>
-    +<Telemetry.cpp>
-    +<main.cpp>
```

### So sánh với `Dshot RTOS/`

- Không có trong backup: `EscDshot.cpp`, `EscDshot.h`, `MotorMixer.cpp`, `AttitudeController.cpp`, `FlightManager.cpp`, `AppTasks.cpp`, `main.cpp`, `AppConfig.h`, `AltitudeControlConfig.h`, `STM32FreeRTOSConfig.h`, `Pins.h`, `platformio.ini`, `ldscript_ccm.ld`

#### `Dshot RTOS/Dshot4F405.cpp` vs `src/Dshot4F405.cpp`
- Backup SHA-256: `af75ab4ba318f925b4629e9b95295f3f78c2535164e2553bc0b54d2032408513`
- Current SHA-256: `d9e3f50bd141697851cf18ec5f54da14fc595bc792628298a9017e76a0e1c21a`

```diff
diff --git a/Dshot RTOS/Dshot4F405.cpp b/src/Dshot4F405.cpp
--- a/Dshot RTOS/Dshot4F405.cpp
+++ b/src/Dshot4F405.cpp
@@ -1,12 +1,15 @@
 #include "Dshot4F405.h"
 
+// Limit the speed optimization experiment to this driver.
+#pragma GCC push_options
+#pragma GCC optimize ("O3")
+
 Dshot4F405 *Dshot4F405::_instance = nullptr;
 Dshot4F405 dshot4;
-static_assert(ATOMIC_INT_LOCK_FREE==2,"DShot timing counters must be lock-free");
+static_assert(ATOMIC_INT_LOCK_FREE == 2, "DShot timing counters must be lock-free");
 
 Dshot4F405::Dshot4F405()
-    : _requestedPacket{0, 0, 0, 0},
-      _appliedPacket{},
+    : _requestedValue{0, 0, 0, 0},
       _timerClockHz(0),
       _actualTickHz(0),
       _started(false)
@@ -125,33 +128,49 @@ void Dshot4F405::clearDmaFlags()
         (1UL << 11);   // CTCIF5
 }
 
-void Dshot4F405::prefillFrame(uint32_t *buffer)
+void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
 {
-    // Startup only. The edge positions and idle area never change in the ISR.
-    memset(buffer, 0, FRAME_SLOTS * sizeof(uint32_t));
-    for (uint8_t bit = 0; bit < 16; bit++)
+    const uint16_t packets[4] = {
+        makePacket(values[0], false),
+        makePacket(values[1], false),
+        makePacket(values[2], false),
+        makePacket(values[3], false)
+    };
+
+    // Rebuild all eight slots per bit, including the original separate falling edges.
+    for (unsigned bit = 0; bit < 16; ++bit)
     {
-        const uint32_t base = (uint32_t)bit * 8UL;
-        buffer[base] = HIGH_MASK;
-        // A zero bit is already LOW by slot 6; resetting it again is harmless.
-        buffer[base + 6UL] = ALL_RESET_MASK;
+        const uint16_t mask = 0x8000U >> bit;
+        const uint32_t lateReset =
+            ((packets[0] & mask) ? RESET_MASK_M1 : 0U) |
+            ((packets[1] & mask) ? RESET_MASK_M2 : 0U) |
+            ((packets[2] & mask) ? RESET_MASK_M3 : 0U) |
+            ((packets[3] & mask) ? RESET_MASK_M4 : 0U);
+
+        uint32_t *slots = buffer + bit * 8;
+        slots[0] = HIGH_MASK;
+        slots[1] = 0;
+        slots[2] = 0;
+        slots[3] = ALL_RESET_MASK ^ lateReset;
+        slots[4] = 0;
+        slots[5] = 0;
+        slots[6] = lateReset;
+        slots[7] = 0;
     }
     buffer[ACTIVE_SLOTS - 1] = ALL_RESET_MASK;
-}
 
-void Dshot4F405::updateFrameData(uint32_t *buffer, const uint16_t packets[4])
-{
-    const uint16_t p0=packets[0],p1=packets[1],p2=packets[2],p3=packets[3];
-    uint16_t mask=0x8000U;
-    for (unsigned slot=3; slot<ACTIVE_SLOTS; slot+=8,mask>>=1)
+    // Force word stores: the linked memset clears just one byte per iteration.
+    volatile uint32_t *words = buffer;
+    #pragma GCC unroll 8
+    for (unsigned slot = ACTIVE_SLOTS; slot < FRAME_SLOTS; ++slot)
     {
-        // Only zero bits fall at slot 3; all remaining pins fall at slot 6.
-        // Assign rather than OR so a previous packet cannot leave stale bits.
-        buffer[slot] = ((p0&mask)?0U:RESET_MASK_M1) |
-                       ((p1&mask)?0U:RESET_MASK_M2) |
-                       ((p2&mask)?0U:RESET_MASK_M3) |
-                       ((p3&mask)?0U:RESET_MASK_M4);
+        words[slot] = 0;
     }
+
+    // Report the encoded packets for this bank without skipping future rebuilds.
+    const unsigned bank = (buffer == _dmaBuffer0) ? 0U : 1U;
+    memcpy(_appliedPacket[bank], packets, sizeof(_appliedPacket[bank]));
+    __DSB();
 }
 
 void Dshot4F405::configureTimerAndDma()
@@ -250,19 +269,14 @@ void Dshot4F405::begin()
 
     configureGpio();
 
-    const uint16_t stopPacket=makePacket(0,false);
-    const uint16_t zero[4] = {stopPacket,stopPacket,stopPacket,stopPacket};
-    prefillFrame(_dmaBuffer0);
-    prefillFrame(_dmaBuffer1);
-    updateFrameData(_dmaBuffer0,zero);
-    updateFrameData(_dmaBuffer1,zero);
-    for (unsigned motor=0;motor<4;++motor)
-    {
-        _requestedPacket[motor]=stopPacket;
-        _appliedPacket[0][motor]=stopPacket;
-        _appliedPacket[1][motor]=stopPacket;
-    }
-    __DSB(); // Complete both SRAM frames before DMA can read either one.
+    const uint16_t zero[4] = {0, 0, 0, 0};
+    buildFrame(_dmaBuffer0, zero);
+    buildFrame(_dmaBuffer1, zero);
+
+    _requestedValue[0] = 0;
+    _requestedValue[1] = 0;
+    _requestedValue[2] = 0;
+    _requestedValue[3] = 0;
 
     configureTimerAndDma();
 
@@ -271,19 +285,18 @@ void Dshot4F405::begin()
 
 void Dshot4F405::write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
 {
-    // Encode outside the lock. makePacket preserves command values 0..47 and
-    // saturates above 2047, exactly as before. This API requests no telemetry.
-    const uint16_t packets[4]={makePacket(m1,false),makePacket(m2,false),
-                               makePacket(m3,false),makePacket(m4,false)};
-    // BASEPRI/taskENTER_CRITICAL cannot mask the priority-1 DShot IRQ, and a
-    // uint64_t store is not guaranteed atomic on CM4. Mask IRQs for four stores.
+    if (m1 > 2047U) m1 = 2047U;
+    if (m2 > 2047U) m2 = 2047U;
+    if (m3 > 2047U) m3 = 2047U;
+    if (m4 > 2047U) m4 = 2047U;
+
     const uint32_t primask = __get_PRIMASK();
     __disable_irq();
+    _requestedValue[0] = m1;
+    _requestedValue[1] = m2;
+    _requestedValue[2] = m3;
+    _requestedValue[3] = m4;
 
-    _requestedPacket[0] = packets[0];
-    _requestedPacket[1] = packets[1];
-    _requestedPacket[2] = packets[2];
-    _requestedPacket[3] = packets[3];
     __DMB();
     __set_PRIMASK(primask);
 }
@@ -295,23 +308,24 @@ void Dshot4F405::writeAll(uint16_t value)
 
 void Dshot4F405::updateInactiveBufferFromRequested()
 {
-    // Hardware has already toggled CT before this TC interrupt:
-    // CT=1 => M1 active/M0 inactive; CT=0 => M0 active/M1 inactive.
-    const unsigned inactiveIdx=(DMA2_Stream5->CR&DMA_SxCR_CT)?0U:1U;
-    const uint16_t packets[4]={_requestedPacket[0],_requestedPacket[1],
-                               _requestedPacket[2],_requestedPacket[3]};
-    uint16_t *const applied=_appliedPacket[inactiveIdx];
-    if (packets[0]==applied[0]&&packets[1]==applied[1]&&
-        packets[2]==applied[2]&&packets[3]==applied[3])
+    uint16_t values[4];
+
+    // Đọc 4 giá trị đã được ghi nguyên tử trong write().
+    values[0] = _requestedValue[0];
+    values[1] = _requestedValue[1];
+    values[2] = _requestedValue[2];
+    values[3] = _requestedValue[3];
+
+    // CT=1 => DMA đang phát M1 (buffer1), buffer0 là buffer inactive.
+    // CT=0 => DMA đang phát M0 (buffer0), buffer1 là inactive.
+    if (DMA2_Stream5->CR & DMA_SxCR_CT)
     {
-        __DSB(); // Complete the TC-flag clear even on the unchanged fast path.
-        return;
+        buildFrame(_dmaBuffer0, values);
+    }
+    else
+    {
+        buildFrame(_dmaBuffer1, values);
     }
-    uint32_t *const buffer=inactiveIdx==0?_dmaBuffer0:_dmaBuffer1;
-    updateFrameData(buffer,packets);
-    applied[0]=packets[0];applied[1]=packets[1];
-    applied[2]=packets[2];applied[3]=packets[3];
-    __DSB(); // Publish the complete inactive frame before the next bank switch.
 }
 
 void Dshot4F405::stop()
@@ -337,10 +351,10 @@ void Dshot4F405::stop()
 
     GPIOB->BSRR = ALL_RESET_MASK;
 
-    _requestedPacket[0] = 0;
-    _requestedPacket[1] = 0;
-    _requestedPacket[2] = 0;
-    _requestedPacket[3] = 0;
+    _requestedValue[0] = 0;
+    _requestedValue[1] = 0;
+    _requestedValue[2] = 0;
+    _requestedValue[3] = 0;
 
     _started = false;
 
@@ -379,11 +393,11 @@ Dshot4F405::OutputState Dshot4F405::outputState() const
 {
     OutputState result{};
     // A task-level BASEPRI lock does not mask this priority-1 ISR. Take a
-    // brief PRIMASK snapshot of the packet caches; never format inside it.
+    // brief PRIMASK snapshot of raw requests and applied packets; never format inside it.
     const uint32_t primask=__get_PRIMASK();
     __disable_irq();
     for(unsigned motor=0;motor<4;++motor){
-        result.requested[motor]=_requestedPacket[motor];
+        result.requested[motor]=_requestedValue[motor];
         result.applied[0][motor]=_appliedPacket[0][motor];
         result.applied[1][motor]=_appliedPacket[1][motor];
     }
@@ -394,6 +408,12 @@ Dshot4F405::OutputState Dshot4F405::outputState() const
     result.timerEnabled=(TIM1->CR1&TIM_CR1_CEN)!=0;
     result.dmaEnabled=(control&DMA_SxCR_EN)!=0;
     __set_PRIMASK(primask);
+
+    // Keep Serial pkt fields encoded while doing CRC work outside the lock.
+    for (auto& value : result.requested)
+    {
+        value = makePacket(value, false);
+    }
     return result;
 }
 
@@ -401,3 +421,5 @@ extern "C" void DMA2_Stream5_IRQHandler(void)
 {
     Dshot4F405::dmaIrqHandler();
 }
+
+#pragma GCC pop_options
```

#### `Dshot RTOS/Dshot4F405.h` vs `include/Dshot4F405.h`
- Backup SHA-256: `95c605c8e508dd0106055556e53864eb880196bff54d2c724b19b88d2037e8e2`
- Current SHA-256: `9adfab2ddd3036da959653233b453ee3747c2335a0b2ab2deee27c3f5983ad15`

```diff
diff --git a/Dshot RTOS/Dshot4F405.h b/include/Dshot4F405.h
--- a/Dshot RTOS/Dshot4F405.h
+++ b/include/Dshot4F405.h
@@ -1,8 +1,8 @@
 #pragma once
 
 #include <Arduino.h>
-#include "stm32f4xx.h"
 #include <atomic>
+#include "stm32f4xx.h"
 
 class Dshot4F405
 {
@@ -75,15 +76,15 @@ private:
     alignas(4) uint32_t _dmaBuffer0[FRAME_SLOTS];
     alignas(4) uint32_t _dmaBuffer1[FRAME_SLOTS];
 
-    // write() publishes all four encoded packets under a short PRIMASK lock.
-    // Only the DMA ISR consumes them; each DMA bank has its own applied state.
-    volatile uint16_t _requestedPacket[4];
-    uint16_t _appliedPacket[2][4];
+    volatile uint16_t _requestedValue[4]; // Raw 11-bit DShot values, encoded by buildFrame().
 
     uint32_t _timerClockHz;
     uint32_t _actualTickHz;
     bool _started;
-    std::atomic<uint32_t> _irqCalls{0},_irqCycles{0},_irqMaxCycles{0};
+
+    // Diagnostics only. Every transfer complete still rebuilds the inactive bank.
+    uint16_t _appliedPacket[2][4]{};
+    std::atomic<uint32_t> _irqCalls{0}, _irqCycles{0}, _irqMaxCycles{0};
 
     static Dshot4F405 *_instance;
 
@@ -93,8 +94,7 @@ private:
     static void clearDmaFlags();
 
     void configureTimerAndDma();
-    static void prefillFrame(uint32_t *buffer);
-    static void updateFrameData(uint32_t *buffer, const uint16_t packets[4]);
+    void buildFrame(uint32_t *buffer, const uint16_t values[4]);
     void updateInactiveBufferFromRequested();
 
 };
```

# 2. Git log & commit liên quan DShot, RTOS, CPU load, compiler flag/`-O3`, CCMRAM, linker

- Tổng số commit: `28`

## 2.1 `git status --short` (trạng thái working tree hiện tại)
```text
 D "Tune RTOS sap final/monitor/__pycache__/filter_rtos_csv.cpython-311.pyc"
 D "Tune RTOS sap final/monitor/filter_rtos_csv.py"
 M include/RadioLink.h
 M src/AppTasks.cpp
 M src/RadioLink.cpp
?? .graphifyignore
?? graphify-out/
?? monitor/__pycache__/
```

## 2.2 `git diff --stat` (thay đổi chưa commit)
```text
 .../__pycache__/filter_rtos_csv.cpython-311.pyc    | Bin 13899 -> 0 bytes
 Tune RTOS sap final/monitor/filter_rtos_csv.py     | 218 ---------------------
 include/RadioLink.h                                |   3 +
 src/AppTasks.cpp                                   |  43 +++-
 src/RadioLink.cpp                                  |  36 +++-
 5 files changed, 76 insertions(+), 224 deletions(-)
```

## 2.3 `git log --oneline -n 30`
```text
9831aae update fix sóng
4ab35d5 update trước khi bỏ ack
586ecc0 Trước khi sang ccmram
9e52d06 update trước khi tắt truyền tune
882a6eb Update trước khi sửa nrf
a213578 Update RTOS còn bị lỗi Dshot
3e9096a RTOS Nhom 6: Rate 500Hz tach delayed ESKF va correction muot
c8434c4 RTOS Nhom 5: I2C worker doc lap timeout 3ms
6c1e2e9 RTOS Nhom 4: UART tu chay va SPI2 timeout huu han
420f0d2 RTOS Nhom 3: Radio tu lap lich va telemetry snapshot
b92680f RTOS Nhom 2: AppExchange mailbox va FIFO khong cho
6bff8b5 Update ESKF19 trạng thái
02e87d8 update lọc baro, mtf,gps,times
6317f2a Bo theo doi thu muc build .pio
d6ec5f0 đổi lên x2 nhiệt độ
7324bba thông số ổn nhất
f8518bc update thông số
eb5455a 7-12
820ea91 bản trước khi đổi sang EKF3
187d31a thêm Vz gps vào giữ độ cao
6f84e03 Fix lỗi logic baro
d9b24d6 test vscode
9201abe thêm thuật toán bù gió
59ea762 Bản giữ vị trí còn lỗi pos wait
11d8778 kalman 17 biến alt
cf0a96e gps update
b949b4b update giữ vị trí
12dd099 first commit
```

## 2.4 `git show --stat` và dòng diff khớp từ khóa cho các commit liên quan

### `9831aae` (2026-12-18) — update fix sóng
- Nhóm khớp: `RTOS`
```text
 include/AppConfig.h     |   2 +-
 include/RadioLink.h     |   5 +-
 include/RadioProtocol.h |   9 +-
 include/Telemetry.h     |   6 +-
 src/AppTasks.cpp        |  19 +--
 src/RadioLink.cpp       | 308 ++++++++++++++++++++----------------------------
 src/Telemetry.cpp       |  63 ++++++----
 7 files changed, 191 insertions(+), 221 deletions(-)
```

### `4ab35d5` (2026-12-18) — update trước khi bỏ ack
- Nhóm khớp: `CCMRAM_LINKER, COMPILER_OPT, RTOS`
```text
 include/CcmRam.h            |  18 ++++
 ldscript_ccm.ld             | 208 ++++++++++++++++++++++++++++++++++++++++++++
 platformio.ini              |   1 +
 src/AppExchange.cpp         |  33 +++----
 src/AppTasks.cpp            |  19 ++--
 src/NavigationEstimator.cpp |  14 ++-
 src/RadioLink.cpp           |   4 +-
 src/main.cpp                |  21 +++++
 8 files changed, 287 insertions(+), 31 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[CCMRAM_LINKER] include/CcmRam.h: +#define CCM_ZERO __attribute__((section(".bss.ccmram"),aligned(8)))
[CCMRAM_LINKER] include/CcmRam.h: +// Keep native tests of navigation code independent of the ARM linker.
[CCMRAM_LINKER] ldscript_ccm.ld: + * @file      LinkerScript.ld
[CCMRAM_LINKER] ldscript_ccm.ld: + * @brief     Linker script for STM32F405RGTx Device from STM32F4 series
[CCMRAM_LINKER] ldscript_ccm.ld: + *                      64Kbytes CCMRAM
[CCMRAM_LINKER] ldscript_ccm.ld: +  CCMRAM    (rw)    : ORIGIN = 0x10000000,   LENGTH = 64K
[CCMRAM_LINKER] ldscript_ccm.ld: +  .ccmram ORIGIN(CCMRAM) (NOLOAD) :
[CCMRAM_LINKER] ldscript_ccm.ld: +    *(.bss.ccmram .bss.ccmram.*)
[CCMRAM_LINKER] ldscript_ccm.ld: +  } >CCMRAM
[CCMRAM_LINKER] ldscript_ccm.ld: +  ASSERT(SIZEOF(.ccmram) > 0 && SIZEOF(.ccmram) <= LENGTH(CCMRAM), "Invalid CCM allocation")
[CCMRAM_LINKER] ldscript_ccm.ld: +  /* Retain the STM32duino .noinit extension when using a local linker script. */
[RTOS] ldscript_ccm.ld: +  /* STM32FreeRTOS Newlib reserves 1024 MSP words at the top of SRAM. */
[CCMRAM_LINKER] platformio.ini: +board_build.ldscript = ldscript_ccm.ld
[CCMRAM_LINKER] src/AppExchange.cpp: +#include "CcmRam.h"
[CCMRAM_LINKER] src/AppTasks.cpp: +#include "CcmRam.h"
[CCMRAM_LINKER] src/NavigationEstimator.cpp: +#include "CcmRam.h"
[CCMRAM_LINKER] src/main.cpp: +#error "This CCM linker layout is for STM32F405 only"
[RTOS] src/main.cpp: +// Run once per reset, before any global constructors or FreeRTOS objects.
```
</details>

### `586ecc0` (2026-12-18) — Trước khi sang ccmram
- Nhóm khớp: `CCMRAM_LINKER, RTOS`
```text
 include/DroneState.h        |   3 +
 include/NavigationRuntime.h |  10 ++
 include/RadioProtocol.h     |  12 +++
 include/Telemetry.h         |   6 +-
 monitor/filter_rtos_csv.py  | 224 ++++++++++++++++++++++++++++++++++++++++++++
 src/AppTasks.cpp            |  91 ++++++++++++------
 src/NavigationRuntime.cpp   |  61 +++++++++---
 src/RadioLink.cpp           |  56 ++++++++++-
 src/Telemetry.cpp           | 111 +++++++++++++---------
 9 files changed, 484 insertions(+), 90 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] src/AppTasks.cpp: +        cpu[6],unsigned(uxTaskGetStackHighWaterMark(backgroundHandle)));
[RTOS] src/AppTasks.cpp: +    xTaskNotifyGive(backgroundHandle); // Telemetry::begin has completed.
[RTOS] src/AppTasks.cpp: +        for(unsigned i=0;i<response.input.exchanges;++i)xTaskNotifyGive(backgroundHandle);
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +    backgroundHandle=xTaskCreateStatic(backgroundTask,"TelemetrySerial",1536,nullptr,
[RTOS] src/Telemetry.cpp: +#include <STM32FreeRTOS.h>
```
</details>

### `9e52d06` (2026-12-18) — update trước khi tắt truyền tune
- Nhóm khớp: `RTOS`
```text
 include/DroneState.h |  2 +-
 include/RadioLink.h  |  1 +
 src/AppTasks.cpp     |  9 ++++++---
 src/RadioLink.cpp    | 48 +++++++++++++++++++++++++++++++++++-------------
 4 files changed, 43 insertions(+), 17 deletions(-)
```

### `882a6eb` (2026-12-18) — Update trước khi sửa nrf
- Nhóm khớp: `COMPILER_OPT, DSHOT, RTOS`
```text
 Drone final 3.zip                                  |  Bin 131169 -> 0 bytes
 Drone final5.zip => Drone final 5.zip              |  Bin
 Drone final 8 RTOS.zip                             |  Bin 0 -> 187079 bytes
 Dshot RTOS/Dshot4F405.cpp                          |  403 +++++
 Dshot RTOS/Dshot4F405.h                            |  102 ++
 Tune Kalman 17/AltitudeController.cpp              |  290 ++++
 Tune Kalman 17/AttitudeController.cpp              |  522 ++++++
 Tune Kalman 17/BarometerBMP388.cpp                 |  516 ++++++
 Tune Kalman 17/Debug.cpp                           |   67 +
 Tune Kalman 17/Dshot4F405.cpp                      |  386 +++++
 Tune Kalman 17/EscDshot.cpp                        |  201 +++
 Tune Kalman 17/FlightManager.cpp                   |  555 ++++++
 Tune Kalman 17/GpsAutoConfig.cpp                   |  164 ++
 Tune Kalman 17/GpsParser.cpp                       |  375 ++++
 Tune Kalman 17/GpsQuality.cpp                      |  165 ++
 Tune Kalman 17/GpsReader.cpp                       |  139 ++
 Tune Kalman 17/HomeReference.cpp                   |  188 ++
 Tune Kalman 17/ImuICM20602.cpp                     |  412 +++++
 Tune Kalman 17/Magnetometer.cpp                    |   78 +
 Tune Kalman 17/MotionMonitor.cpp                   |   57 +
 Tune Kalman 17/MotorMixer.cpp                      |   56 +
 Tune Kalman 17/NavigationEskf.cpp                  |  427 +++++
 Tune Kalman 17/NavigationEstimator.cpp             | 1791 ++++++++++++++++++++
 Tune Kalman 17/NavigationMeasurements.cpp          |  600 +++++++
 Tune Kalman 17/OpticalFlowMTF.cpp                  |  269 +++
 Tune Kalman 17/ParameterManager.cpp                |   63 +
 Tune Kalman 17/PositionController.cpp              |  736 ++++++++
 Tune Kalman 17/PowerMonitor.cpp                    |  207 +++
 Tune Kalman 17/RadioLink.cpp                       |  380 +++++
 Tune Kalman 17/SensorI2c.cpp                       |   17 +
 .../TUne kalman 17 h/AltitudeControlConfig.h       |   30 +
 .../TUne kalman 17 h/AltitudeController.h          |   12 +
 Tune Kalman 17/TUne kalman 17 h/AppConfig.h        |   27 +
 .../TUne kalman 17 h/AttitudeController.h          |   24 +
 Tune Kalman 17/TUne kalman 17 h/BarometerBMP388.h  |   11 +
 .../TUne kalman 17 h/CalibrationConfig.h           |   22 +
 Tune Kalman 17/TUne kalman 17 h/ControlConfig.h    |    6 +
 Tune Kalman 17/TUne kalman 17 h/Debug.h            |    8 +
 Tune Kalman 17/TUne kalman 17 h/DroneState.h       |  385 +++++
 Tune Kalman 17/TUne kalman 17 h/Dshot4F405.h       |   86 +
... (96 file khác) ...
 136 files changed, 15367 insertions(+), 751 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] include/AppTasks.h: +namespace AppTasks {
[DSHOT] include/Dshot4F405.h: +    volatile uint16_t _requestedValue[4]; // Raw 11-bit DShot values, encoded by buildFrame().
[RTOS] include/STM32FreeRTOSConfig.h: +// Native application configuration entry point of STM32duino FreeRTOS 10.3.3.
[RTOS] include/STM32FreeRTOSConfig.h: +#include <FreeRTOSConfig_Default.h>
[RTOS] include/STM32FreeRTOSConfig.h: +// Keep the core SysTick_Handler: HAL_IncTick -> osSystickHandler -> RTOS tick.
[DSHOT] include/STM32FreeRTOSConfig.h: +// Existing DShot DMA priority 1 stays above that ceiling and calls no RTOS API.
[RTOS] include/STM32FreeRTOSConfig.h: +#define INCLUDE_xTaskGetCurrentTaskHandle        1
[RTOS] include/STM32FreeRTOSConfig.h: +#define INCLUDE_xTaskGetIdleTaskHandle           1
[COMPILER_OPT] include/STM32FreeRTOSConfig.h: +// platformio.ini assigns that IRQ priority 6, below the syscall ceiling of 5.
[RTOS] include/STM32FreeRTOSConfig.h: +#define portGET_RUN_TIME_COUNTER_VALUE()         appRtosRunTimeCounter()
[RTOS] include/STM32FreeRTOSConfig.h: +void appRtosFailure(void) __attribute__((noreturn));
[RTOS] include/STM32FreeRTOSConfig.h: +uint32_t appRtosRunTimeCounter(void);
[RTOS] include/STM32FreeRTOSConfig.h: +#define configASSERT(condition) do { if (!(condition)) appRtosFailure(); } while (0)
[RTOS] src/AppExchange.cpp: +#include <STM32FreeRTOS.h>
[RTOS] src/AppExchange.cpp: +        if(!server)server=xTaskGetCurrentTaskHandle();
[RTOS] src/AppExchange.cpp: +        configASSERT(server==xTaskGetCurrentTaskHandle());
[RTOS] src/AppExchange.cpp: +        configASSERT(server==xTaskGetCurrentTaskHandle());
[RTOS] src/AppExchange.cpp: +    configASSERT(controlOwner&&controlOwner==xTaskGetCurrentTaskHandle());
[RTOS] src/AppExchange.cpp: +void bindControlOwner(){configASSERT(!controlOwner);controlOwner=xTaskGetCurrentTaskHandle();}
[RTOS] src/AppExchange.cpp: +void closeStartup(){configASSERT(controlOwner==xTaskGetCurrentTaskHandle());startupClosed=true;}
[RTOS] src/AppTasks.cpp: +#include <STM32FreeRTOS.h>
[RTOS] src/AppTasks.cpp: +#include "AppTasks.h"
[DSHOT] src/AppTasks.cpp: +#include "Dshot4F405.h"
[DSHOT] src/AppTasks.cpp: +              "Keep DShot priority 1 outside the RTOS interrupt mask");
[RTOS] src/AppTasks.cpp: +              "USB allocator locks require an RTOS-safe IRQ priority");
[DSHOT] src/AppTasks.cpp: +        // EscDshot canonicalizes STOP to 1000 us (including invalid inputs).
[RTOS] src/AppTasks.cpp: +    const TickType_t now=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +    vTaskDelayUntil(&wake,period);
[RTOS] src/AppTasks.cpp: +        vTaskGetInfo(taskHandles[i],&info,pdFALSE,eReady);
[RTOS] src/AppTasks.cpp: +        if(taskHandles[i])stack[i]=uxTaskGetStackHighWaterMark(taskHandles[i]);
[DSHOT] src/AppTasks.cpp: +    const auto irq=dshot4.irqTiming();
[DSHOT] src/AppTasks.cpp: +    const auto output=dshot4.outputState();
[DSHOT] src/AppTasks.cpp: +    static Dshot4F405::IrqTiming previousIrq{};static uint32_t irqSampleUs=0,previousCycles=0;
[RTOS] src/AppTasks.cpp: +        "RTOS n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u"
[RTOS] src/AppTasks.cpp: +        default:appRtosFailure();
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +        else appRtosFailure();
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +    // and RTOS ticks must advance together. No flight sample exists yet.
```
</details>

### `a213578` (2026-12-12) — Update RTOS còn bị lỗi Dshot
- Nhóm khớp: `CCMRAM_LINKER, DSHOT, RTOS`
```text
 Bao_Cao_Ra_Soat_Code_DroneF405.docx                | Bin 0 -> 45016 bytes
 Drone final 7 ESKF19.zip                           | Bin 0 -> 167209 bytes
 Tune Kalman 17/TUne kalman 17 h/RadioLink.h        |  23 --
 Tune Kalman 17/TUne kalman 17 h/Telemetry.h        |  15 -
 Tune Kalman 17/main.cpp                            | 128 -------
 Tune Kalman 19/RadioLink.cpp                       |   2 +-
 Tune RTOS.zip                                      | Bin 0 -> 7886578 bytes
 .../AltitudeController.cpp                         |   0
 {src => Tune RTOS}/AppExchange.cpp                 |   5 +-
 {src => Tune RTOS}/AppTasks.cpp                    | 249 ++++++++++++--
 .../AttitudeController.cpp                         |   0
 {Tune Kalman 17 => Tune RTOS}/BarometerBMP388.cpp  |  90 -----
 {Tune Kalman 17 => Tune RTOS}/Debug.cpp            |   0
 {Tune Kalman 17 => Tune RTOS}/Dshot4F405.cpp       | 181 +++++-----
 {Tune Kalman 17 => Tune RTOS}/EscDshot.cpp         |  45 ---
 {Tune Kalman 17 => Tune RTOS}/FlightManager.cpp    |  18 +-
 {Tune Kalman 17 => Tune RTOS}/GpsAutoConfig.cpp    |   0
 {Tune Kalman 17 => Tune RTOS}/GpsParser.cpp        |   0
 {Tune Kalman 17 => Tune RTOS}/GpsQuality.cpp       |   0
 {Tune Kalman 17 => Tune RTOS}/GpsReader.cpp        |   0
 {Tune Kalman 17 => Tune RTOS}/HomeReference.cpp    |   0
 {Tune Kalman 17 => Tune RTOS}/ImuICM20602.cpp      | 114 ++++---
 {Tune Kalman 17 => Tune RTOS}/Magnetometer.cpp     |   0
 {Tune Kalman 17 => Tune RTOS}/MotionMonitor.cpp    |   0
 {Tune Kalman 17 => Tune RTOS}/MotorMixer.cpp       |   0
 {Tune Kalman 17 => Tune RTOS}/NavigationEskf.cpp   | 105 +++++-
 .../NavigationEstimator.cpp                        | 292 +++++++++++++---
 .../NavigationMeasurements.cpp                     |   0
 Tune RTOS/NavigationRuntime.cpp                    | 241 ++++++++++++++
 {Tune Kalman 17 => Tune RTOS}/OpticalFlowMTF.cpp   |   7 -
 {Tune Kalman 17 => Tune RTOS}/ParameterManager.cpp |  17 +-
 .../PositionController.cpp                         |  10 +-
 {Tune Kalman 17 => Tune RTOS}/PowerMonitor.cpp     |   0
 Tune RTOS/RadioLink.cpp                            | 367 +++++++++++++++++++++
 {Tune Kalman 17 => Tune RTOS}/SensorI2c.cpp        |   0
 {Tune Kalman 17 => Tune RTOS}/Telemetry.cpp        | 146 +++++---
 .../Tune RTOS h}/AltitudeControlConfig.h           |   0
 .../Tune RTOS h}/AltitudeController.h              |   0
 .../Tune RTOS h}/AppConfig.h                       |   0
 {include => Tune RTOS/Tune RTOS h}/AppExchange.h   |   2 +
... (77 file khác) ...
 117 files changed, 3812 insertions(+), 1471 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[CCMRAM_LINKER] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +:: Thứ tự ưu tiên hành động: Ưu tiên đo timing thực tế và xử lý việc chờ I/O trước. Việc dọn dẹp các hàm không được gọi chủ yếu giúp mã nguồn sạch và dễ bảo trì hơn (do compiler/l
[DSHOT] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +Dshot4F405.cpp
[DSHOT] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +Dshot4F405.cpp
[DSHOT] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +LƯU Ý BẢO TOÀN ĐỐI VỚI Dshot4F405::write()
[DSHOT] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +Hàm Dshot4F405::write() thực hiện khóa ngắt ngắn hạn để cập nhật đồng bộ 4 giá trị động cơ. Đoạn mã này thực thi rất nhanh và có mục đích bảo vệ tính toàn vẹn dữ liệu  --  giữ ngu
[RTOS] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +Worker chờ queue bằng portMAX_DELAY: Cơ chế chuẩn của FreeRTOS giúp task đi vào trạng thái ngủ chờ việc, không quay vòng chiếm dụng CPU.
[DSHOT] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +Hàm appRtosFailure(): Được thiết kế để cố ý dừng chương trình an toàn sau khi đã ngắt xung DShot; không phải vòng lặp vô ích để xóa.
[DSHOT] Bao_Cao_Ra_Soat_Code_DroneF405.docx: +EscDshot.cpp
[DSHOT] src/EscDshot.cpp: +void EscDshot::updateThrottle(
[RTOS] src/FlightManager.cpp: -#include "AppTasks.h"
[RTOS] src/FlightManager.cpp: -        AppTasks::startBarometerCalibration();
[RTOS] src/FlightManager.cpp: -        if (AppTasks::updateBarometerCalibration(barometer))
[RTOS] src/main.cpp: -#include "AppTasks.h"
[RTOS] src/main.cpp: -void AppTasks::initializeFlight(){
[DSHOT] src/main.cpp: -    EscDshot::begin(droneState.esc);AppTasks::beginPower(droneState.power);
[DSHOT] src/main.cpp: +    EscDshot::begin(droneState.esc);PowerMonitor::begin(droneState.power);
[RTOS] src/main.cpp: -    AppTasks::beginBarometer(droneState.barometer);
[RTOS] src/main.cpp: -    AppTasks::beginGps(droneState.gps);AppTasks::beginMagnetometer(droneState.mag);
[RTOS] src/main.cpp: -    AppTasks::beginMtf(droneState.mtf);AppTasks::beginRadio(droneState);
[RTOS] src/main.cpp: -void AppTasks::runFlightCycle(){
[RTOS] src/main.cpp: -    AppTasks::serviceRadio(s);
[RTOS] src/main.cpp: -    AppTasks::serviceGps(s.gps,false,180);AppTasks::serviceMtf(s.mtf);
[RTOS] src/main.cpp: -    AppTasks::serviceBarometer(s.barometer);AppTasks::serviceMagnetometer(s.mag,false);AppTasks::servicePower(s.power);
[RTOS] src/main.cpp: -    AppTasks::notifyEstimator();
[DSHOT] src/main.cpp: -    EscDshot::updateOutput(s.esc);
[RTOS] src/main.cpp: -    AppTasks::publishFlight(s);
[RTOS] src/main.cpp: -    AppTasks::recordTiming(cost,dt);
[DSHOT] src/main.cpp: +        EscDshot::updateOutput(s.esc);
[RTOS] src/main.cpp: -void setup(){AppTasks::start();}
```
</details>

### `3e9096a` (2026-12-11) — RTOS Nhom 6: Rate 500Hz tach delayed ESKF va correction muot
- Nhóm khớp: `DSHOT, RTOS`
```text
 include/AppExchange.h         |  11 ++-
 include/AppMessages.h         |   8 +-
 include/AppTasks.h            |  13 ++--
 include/NavigationEstimator.h |   4 +
 include/NavigationRuntime.h   |  13 ++++
 include/Telemetry.h           |   2 +-
 src/AppExchange.cpp           |  10 ++-
 src/AppTasks.cpp              | 171 ++++++++++++++++++++++++++++++++----------
 src/FlightManager.cpp         |  12 +--
 src/NavigationEstimator.cpp   |  17 ++++-
 src/NavigationRuntime.cpp     | 171 ++++++++++++++++++++++++++++++++++++++++++
 src/PositionController.cpp    |  10 +--
 src/Telemetry.cpp             |   4 +-
 src/main.cpp                  | 132 +++++++-------------------------
 14 files changed, 404 insertions(+), 174 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] include/AppExchange.h: -// One request and one reply per channel, copied by FreeRTOS static queues.
[RTOS] src/AppExchange.cpp: +void closeStartup(){configASSERT(controlOwner==xTaskGetCurrentTaskHandle());startupClosed=true;}
[RTOS] src/AppTasks.cpp: +        if(taskHandles[i])stack[i]=uxTaskGetStackHighWaterMark(taskHandles[i]);
[RTOS] src/AppTasks.cpp: +        "RTOS n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u\n",
[RTOS] src/AppTasks.cpp: -    AppTasks::legacySetup();
[RTOS] src/AppTasks.cpp: +    AppTasks::initializeFlight();
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: -        // No vTaskDelay here: rounding its sub-ms service slots to RTOS ticks
[RTOS] src/AppTasks.cpp: -        AppTasks::legacyLoop();
[RTOS] src/AppTasks.cpp: +        AppTasks::runFlightCycle();
[RTOS] src/AppTasks.cpp: +        const TickType_t now=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +        vTaskDelayUntil(&wake,pdMS_TO_TICKS(2));
[RTOS] src/AppTasks.cpp: -    configASSERT(xTaskCreateStatic(radioTask,"RadioTask",2048,nullptr,
[RTOS] src/AppTasks.cpp: -    configASSERT(xTaskCreateStatic(uartTask,"UartSensors",2048,nullptr,
[RTOS] src/AppTasks.cpp: -    configASSERT(xTaskCreateStatic(sensorTask,"I2cPower",2048,nullptr,
[RTOS] src/AppTasks.cpp: -    const TaskHandle_t task = xTaskCreateStatic(legacyMainTask, "LegacyMainTask",
[RTOS] src/AppTasks.cpp: +    estimatorHandle=xTaskCreateStatic(estimatorTask,"DelayedESKF",1536,nullptr,
[RTOS] src/AppTasks.cpp: +    taskHandles[2]=xTaskCreateStatic(radioTask,"RadioTask",1024,nullptr,
[RTOS] src/AppTasks.cpp: +    taskHandles[3]=xTaskCreateStatic(uartTask,"UartSensors",1536,nullptr,
[RTOS] src/AppTasks.cpp: +    taskHandles[4]=xTaskCreateStatic(sensorTask,"I2cPower",1024,nullptr,
[RTOS] src/AppTasks.cpp: +    const TaskHandle_t task = xTaskCreateStatic(rateTask, "RateTask",
[RTOS] src/AppTasks.cpp: +void notifyEstimator(){xTaskNotifyGive(estimatorHandle);}
[RTOS] src/main.cpp: -void AppTasks::legacySetup(){
[RTOS] src/main.cpp: +void AppTasks::initializeFlight(){
[RTOS] src/main.cpp: -    MotionMonitor::begin();AppTasks::beginGps(droneState.gps);AppTasks::beginMagnetometer(droneState.mag);
[RTOS] src/main.cpp: +    AppTasks::beginGps(droneState.gps);AppTasks::beginMagnetometer(droneState.mag);
[RTOS] src/main.cpp: -void AppTasks::legacyLoop(){
[RTOS] src/main.cpp: +void AppTasks::runFlightCycle(){
[DSHOT] src/main.cpp: -        EscDshot::updateOutput(s.esc);
[RTOS] src/main.cpp: -        AppTasks::serviceRadio(s);
[RTOS] src/main.cpp: -        AppTasks::serviceGps(s.gps,!s.altitude.armed&&!s.control.armSwitchEnabled,GPS_SLICE_US);
[RTOS] src/main.cpp: -    case 1:AppTasks::serviceMtf(s.mtf);break;
[RTOS] src/main.cpp: -    case 2:AppTasks::serviceBarometer(s.barometer);AppTasks::captureBarometer(s);break;
[RTOS] src/main.cpp: -    case 4:AppTasks::servicePower(s.power);break;
[RTOS] src/main.cpp: -    case 5:AppTasks::serviceMagnetometer(s.mag,!s.altitude.armed);break;
[RTOS] src/main.cpp: -    AppTasks::start();
[RTOS] src/main.cpp: +    AppTasks::serviceRadio(s);
[RTOS] src/main.cpp: +    AppTasks::serviceGps(s.gps,false,180);AppTasks::serviceMtf(s.mtf);
[RTOS] src/main.cpp: +    AppTasks::serviceBarometer(s.barometer);AppTasks::serviceMagnetometer(s.mag,false);AppTasks::servicePower(s.power);
[RTOS] src/main.cpp: +    AppTasks::notifyEstimator();
```
</details>

### `c8434c4` (2026-12-11) — RTOS Nhom 5: I2C worker doc lap timeout 3ms
- Nhóm khớp: `COMPILER_OPT, RTOS`
```text
 .vscode/c_cpp_properties.json |  1 +
 platformio.ini                |  2 ++
 src/AppTasks.cpp              | 67 +++++++++++++++++++++++++++++--------------
 3 files changed, 49 insertions(+), 21 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +        vTaskDelayUntil(&wake,pdMS_TO_TICKS(1));
```
</details>

### `6c1e2e9` (2026-12-11) — RTOS Nhom 4: UART tu chay va SPI2 timeout huu han
- Nhóm khớp: `RTOS`
```text
 src/AppTasks.cpp    | 37 ++++++++++----------
 src/ImuICM20602.cpp | 97 +++++++++++++++++++++++++++--------------------------
 2 files changed, 70 insertions(+), 64 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] src/AppTasks.cpp: -        default:appRtosFailure();
[RTOS] src/AppTasks.cpp: +        else appRtosFailure();
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +        vTaskDelayUntil(&wake,pdMS_TO_TICKS(2));
```
</details>

### `420f0d2` (2026-12-11) — RTOS Nhom 3: Radio tu lap lich va telemetry snapshot
- Nhóm khớp: `RTOS`
```text
 include/AppMessages.h |   3 --
 src/AppTasks.cpp      | 130 ++++++++++++++++++++++++--------------------------
 2 files changed, 62 insertions(+), 71 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] src/AppTasks.cpp: +    TickType_t wake=xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: -        default:appRtosFailure();
[RTOS] src/AppTasks.cpp: +        vTaskDelayUntil(&wake,pdMS_TO_TICKS(4));
[RTOS] src/AppTasks.cpp: -            default:appRtosFailure();
```
</details>

### `b92680f` (2026-12-11) — RTOS Nhom 2: AppExchange mailbox va FIFO khong cho
- Nhóm khớp: `COMPILER_OPT, DSHOT, RTOS`
```text
 .vscode/c_cpp_properties.json                      |    7 +-
 Tune Kalman 19/AltitudeController.cpp              |  290 +++
 Tune Kalman 19/AttitudeController.cpp              |  522 ++++++
 Tune Kalman 19/BarometerBMP388.cpp                 |  516 +++++
 Tune Kalman 19/Debug.cpp                           |   67 +
 Tune Kalman 19/Dshot4F405.cpp                      |  386 ++++
 Tune Kalman 19/EscDshot.cpp                        |  201 ++
 Tune Kalman 19/FlightManager.cpp                   |  555 ++++++
 Tune Kalman 19/GpsAutoConfig.cpp                   |  164 ++
 Tune Kalman 19/GpsParser.cpp                       |  375 ++++
 Tune Kalman 19/GpsQuality.cpp                      |  165 ++
 Tune Kalman 19/GpsReader.cpp                       |  139 ++
 Tune Kalman 19/HomeReference.cpp                   |  188 ++
 Tune Kalman 19/ImuICM20602.cpp                     |  412 ++++
 Tune Kalman 19/Magnetometer.cpp                    |   78 +
 Tune Kalman 19/MotionMonitor.cpp                   |   57 +
 Tune Kalman 19/MotorMixer.cpp                      |   56 +
 Tune Kalman 19/NavigationEskf.cpp                  |  524 ++++++
 Tune Kalman 19/NavigationEstimator.cpp             | 1976 ++++++++++++++++++++
 Tune Kalman 19/NavigationMeasurements.cpp          |  600 ++++++
 Tune Kalman 19/OpticalFlowMTF.cpp                  |  269 +++
 Tune Kalman 19/ParameterManager.cpp                |   63 +
 Tune Kalman 19/PositionController.cpp              |  736 ++++++++
 Tune Kalman 19/PowerMonitor.cpp                    |  207 ++
 Tune Kalman 19/RadioLink.cpp                       |  380 ++++
 Tune Kalman 19/SensorI2c.cpp                       |   17 +
 Tune Kalman 19/Telemetry.cpp                       |  876 +++++++++
 .../Tune Kalman 19 h/AltitudeControlConfig.h       |   30 +
 .../Tune Kalman 19 h/AltitudeController.h          |   12 +
 Tune Kalman 19/Tune Kalman 19 h/AppConfig.h        |   27 +
 .../Tune Kalman 19 h/AttitudeController.h          |   24 +
 Tune Kalman 19/Tune Kalman 19 h/BarometerBMP388.h  |   11 +
 .../Tune Kalman 19 h/CalibrationConfig.h           |   22 +
 Tune Kalman 19/Tune Kalman 19 h/ControlConfig.h    |    6 +
 Tune Kalman 19/Tune Kalman 19 h/Debug.h            |    8 +
 Tune Kalman 19/Tune Kalman 19 h/DroneState.h       |  385 ++++
 Tune Kalman 19/Tune Kalman 19 h/Dshot4F405.h       |   86 +
 Tune Kalman 19/Tune Kalman 19 h/EscDshot.h         |   33 +
 Tune Kalman 19/Tune Kalman 19 h/FlightManager.h    |   19 +
 Tune Kalman 19/Tune Kalman 19 h/FusionStatus.h     |   17 +
... (49 file khác) ...
 89 files changed, 13018 insertions(+), 294 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[RTOS] include/AppExchange.h: +// One request and one reply per channel, copied by FreeRTOS static queues.
[RTOS] include/AppTasks.h: +namespace AppTasks {
[RTOS] include/STM32FreeRTOSConfig.h: +// Native application configuration entry point of STM32duino FreeRTOS 10.3.3.
[RTOS] include/STM32FreeRTOSConfig.h: +#include <FreeRTOSConfig_Default.h>
[RTOS] include/STM32FreeRTOSConfig.h: +// Keep the core SysTick_Handler: HAL_IncTick -> osSystickHandler -> RTOS tick.
[DSHOT] include/STM32FreeRTOSConfig.h: +// Existing DShot DMA priority 1 stays above that ceiling and calls no RTOS API.
[RTOS] include/STM32FreeRTOSConfig.h: +#define INCLUDE_xTaskGetCurrentTaskHandle        1
[COMPILER_OPT] include/STM32FreeRTOSConfig.h: +// platformio.ini assigns that IRQ priority 6, below the syscall ceiling of 5.
[RTOS] include/STM32FreeRTOSConfig.h: +void appRtosFailure(void) __attribute__((noreturn));
[RTOS] include/STM32FreeRTOSConfig.h: +#define configASSERT(condition) do { if (!(condition)) appRtosFailure(); } while (0)
[RTOS] platformio.ini: +    ; Also expose the application RTOS config to the library's C sources.
[RTOS] platformio.ini: +    ; USB CDC allocates from its IRQ; keep it below the RTOS syscall ceiling.
[RTOS] platformio.ini: +    stm32duino/STM32duino FreeRTOS@10.3.3
[RTOS] src/AppExchange.cpp: +#include <STM32FreeRTOS.h>
[RTOS] src/AppExchange.cpp: +        if(!server)server=xTaskGetCurrentTaskHandle();
[RTOS] src/AppExchange.cpp: +        configASSERT(server==xTaskGetCurrentTaskHandle());
[RTOS] src/AppExchange.cpp: +        configASSERT(server==xTaskGetCurrentTaskHandle());
[RTOS] src/AppExchange.cpp: +    configASSERT(controlOwner&&controlOwner==xTaskGetCurrentTaskHandle());
[RTOS] src/AppExchange.cpp: +void bindControlOwner(){configASSERT(!controlOwner);controlOwner=xTaskGetCurrentTaskHandle();}
[RTOS] src/AppTasks.cpp: +#include <STM32FreeRTOS.h>
[RTOS] src/AppTasks.cpp: +#include "AppTasks.h"
[DSHOT] src/AppTasks.cpp: +#include "Dshot4F405.h"
[DSHOT] src/AppTasks.cpp: +              "Keep DShot priority 1 outside the RTOS interrupt mask");
[RTOS] src/AppTasks.cpp: +              "USB allocator locks require an RTOS-safe IRQ priority");
[RTOS] src/AppTasks.cpp: +        default:appRtosFailure();
[RTOS] src/AppTasks.cpp: +        default:appRtosFailure();
[RTOS] src/AppTasks.cpp: +        default:appRtosFailure();
[RTOS] src/AppTasks.cpp: +    // and RTOS ticks must advance together. No flight sample exists yet.
[RTOS] src/AppTasks.cpp: +    const TickType_t tickStart = xTaskGetTickCount();
[RTOS] src/AppTasks.cpp: +    vTaskDelay(pdMS_TO_TICKS(10));
[RTOS] src/AppTasks.cpp: +    const uint32_t elapsedTicks = xTaskGetTickCount() - tickStart;
[RTOS] src/AppTasks.cpp: +    AppTasks::legacySetup();
[DSHOT] src/AppTasks.cpp: +    configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
[DSHOT] src/AppTasks.cpp: +    configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);
[RTOS] src/AppTasks.cpp: +        // No vTaskDelay here: rounding its sub-ms service slots to RTOS ticks
[RTOS] src/AppTasks.cpp: +        AppTasks::legacyLoop();
[RTOS] src/AppTasks.cpp: +namespace AppTasks {
[RTOS] src/AppTasks.cpp: +    configASSERT(xTaskCreateStatic(radioTask,"RadioTask",2048,nullptr,
[RTOS] src/AppTasks.cpp: +    configASSERT(xTaskCreateStatic(uartTask,"UartSensors",2048,nullptr,
[RTOS] src/AppTasks.cpp: +    configASSERT(xTaskCreateStatic(sensorTask,"I2cPower",2048,nullptr,
```
</details>

### `6bff8b5` (2026-12-11) — Update ESKF19 trạng thái
- Nhóm khớp: `COMPILER_OPT, DSHOT`
```text
 Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md    | 627 ----------------
 Tune EKF3/ControllerBridge.cpp                     | 399 -----------
 Tune EKF3/EstimatorSensorAdapter.cpp               | 524 --------------
 Tune EKF3/GpsAutoConfig.cpp                        |  94 ---
 Tune EKF3/Tune EKF3 h/ControllerBridge.h           | 130 ----
 Tune EKF3/Tune EKF3 h/EstimatorInputConfig.h       |  35 -
 Tune EKF3/Tune EKF3 h/EstimatorInputTypes.h        | 176 -----
 Tune EKF3/Tune EKF3 h/EstimatorSensorAdapter.h     |  33 -
 Tune EKF3/Tune EKF3 h/OpticalFlowMTF.h             |  14 -
 .../AltitudeController.cpp                         |   2 +-
 .../AttitudeController.cpp                         |   0
 {Tune EKF3 => Tune Kalman 17}/BarometerBMP388.cpp  | 231 +++---
 {Tune EKF3 => Tune Kalman 17}/Debug.cpp            |   0
 {Tune EKF3 => Tune Kalman 17}/Dshot4F405.cpp       |   0
 {Tune EKF3 => Tune Kalman 17}/EscDshot.cpp         |   0
 {Tune EKF3 => Tune Kalman 17}/FlightManager.cpp    |   0
 Tune Kalman 17/GpsAutoConfig.cpp                   | 164 +++++
 {Tune EKF3 => Tune Kalman 17}/GpsParser.cpp        |  68 +-
 Tune Kalman 17/GpsQuality.cpp                      | 165 +++++
 {Tune EKF3 => Tune Kalman 17}/GpsReader.cpp        |   4 +-
 {Tune EKF3 => Tune Kalman 17}/HomeReference.cpp    |   0
 {Tune EKF3 => Tune Kalman 17}/ImuICM20602.cpp      | 124 +---
 {Tune EKF3 => Tune Kalman 17}/Magnetometer.cpp     |   3 +-
 {Tune EKF3 => Tune Kalman 17}/MotionMonitor.cpp    |   0
 {Tune EKF3 => Tune Kalman 17}/MotorMixer.cpp       |   0
 {Tune EKF3 => Tune Kalman 17}/NavigationEskf.cpp   |  72 +-
 .../NavigationEstimator.cpp                        | 789 +++++++++------------
 .../NavigationMeasurements.cpp                     |  90 ++-
 {Tune EKF3 => Tune Kalman 17}/OpticalFlowMTF.cpp   |  26 -
 {Tune EKF3 => Tune Kalman 17}/ParameterManager.cpp |   0
 .../PositionController.cpp                         | 127 +++-
 {Tune EKF3 => Tune Kalman 17}/PowerMonitor.cpp     |   0
 Tune Kalman 17/RadioLink.cpp                       | 380 ++++++++++
 {Tune EKF3 => Tune Kalman 17}/SensorI2c.cpp        |   0
 .../TUne kalman 17 h}/AltitudeControlConfig.h      |  12 +-
 .../TUne kalman 17 h}/AltitudeController.h         |   0
 .../TUne kalman 17 h}/AppConfig.h                  |   0
 .../TUne kalman 17 h}/AttitudeController.h         |   0
 .../TUne kalman 17 h}/BarometerBMP388.h            |   0
 .../TUne kalman 17 h}/CalibrationConfig.h          |  10 +-
... (44 file khác) ...
 84 files changed, 2281 insertions(+), 3287 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -Đã kiểm tra cấu trúc toàn bộ gói và đọc sâu luồng chạy, IMU, đầu ra EKF, controller, quản lý chuyến bay, mixer, DShot, tham số và các giao diện liên quan. Hai tệp cấu hình/radio đ
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -**Đã nhận đủ hai tệp từng thiếu trong ZIP:** `platformio(2).ini` làm cấu hình `platformio.ini`, và `RadioLink(20261205-174555).cpp` làm `src/RadioLink.cpp`. Đã chuẩn bị bản sao dù
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -8. `EscDshot::updateOutput`: chuyển lệnh bốn motor sang DShot.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -    M --> D["DShot hiện tại"]
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -Nhánh FlightManager→DShot thể hiện quyền ARM/STOP; không thêm một vòng xuất motor song song.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| Chấp hành | `MotorMixer`, `EscDshot`, `Dshot4F405` | Ghép phân phối lực và phản hồi giới hạn; giữ driver phần cứng |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -`MotorMixer.cpp` kẹp riêng từng motor 1.000–2.000 µs rồi gọi EscDshot, chưa trả cờ saturation. Không lấy thứ tự Quad X mặc định của ArduPilot rồi gán motor cùng số: phải đối chiếu
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -### 6.3. DShot cần giữ đúng
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -- Driver dùng TIM1 + DMA2 Stream5 Channel6 ghi `GPIOB->BSRR`; PB6..PB9 là GPIO output, không dùng PWM TIM4 ở đây.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -- `DSHOT_PERIOD_US=1000` là gate; main chỉ gọi output khoảng mỗi 2 ms, không có vòng điều khiển 1 kHz độc lập.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -- EscDshot STOP khi <1.050 µs; vùng chạy kẹp tối thiểu 1.120 µs.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -- Mapping thực ở `Dshot4F405.cpp:74–85`: `map(throttle,1000,2000,48,2047)` sau khi kẹp 1.120–2.000. Vì vậy 1.120 µs ra khoảng **287**, không phải 48 như comment đầu mút có thể khi
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| Mixer/actuator facade | Bố trí motor, giới hạn thực, actuator, nối driver DShot hiện tại |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -**Tệp:** MotorMixer, facade EscDshot, diagnostics; giữ driver DMA.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -**Đạt khi:** yêu cầu từng trục tạo đúng tổ hợp motor; mọi output hữu hạn và có giới hạn; saturation phản ánh thực tế và nối anti-windup. Không âm thầm đổi 1.120 µs→DShot khoảng 28
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -Đo baseline rồi thời gian từng module, phân vị/cực đại, sensor/RC service gaps, ISR DShot, tuổi mẫu/độ đầy queue. Chỉ chạy core đối chiếu trên F405 sau khi đo còn tài nguyên; ưu t
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| `EscDshot.cpp/.h` | Nếu cần facade motor mới | Giữ mapping, phản chiếu limit thực, STOP/idle |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| `Dshot4F405`, parser sensor, pinout | Giữ làm nền | Đổi ở đợt riêng nếu có vấn đề được chứng minh |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -Chưa cần thay EKF, cấu hình BMP388, parser MTF/GPS, driver DShot hoặc tay điều khiển để làm cầu nối. Nếu sau đó đổi giao thức tune, tách thành đợt riêng có schema rõ.
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -## 15. Bổ sung từ platformio.ini và RadioLink hiện tại
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| `platformio(2).ini` | `platformio.ini` | `b6031c9ca3bd64f726bc2cba39b2398ab6cd8c74ef4280edef5743e329fcc704` |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| Các dependency khác khai báo | Adafruit BMP3XX, BusIO, Unified Sensor, DshotSTM32 từ GitHub, STM32duino STM32SD |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -Platform không có số phiên bản; RF24 dùng khoảng caret, DshotSTM32 là URL Git không có commit và các thư viện còn lại cũng chưa khóa version. Do đó build mới có thể phân giải pack
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -Trong mã đang có, parser BMP388 và driver DShot đều tự viết; không thấy include trực tiếp Adafruit, DshotSTM32 hay STM32SD. Tuy vậy lần thử cho thấy PlatformIO vẫn biên dịch các t
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: -| DshotSTM32 | 0.1.0, Git commit prefix `1870674` |
```
</details>

### `d6ec5f0` (2026-12-09) — đổi lên x2 nhiệt độ
- Nhóm khớp: `COMPILER_OPT, DSHOT`
```text
 .clangd                                            |    4 +
 .gitignore                                         |    3 +
 .pio/build/genericSTM32F405RG/.sconsign311.dblite  |  Bin 3345213 -> 2894581 bytes
 .pio/build/genericSTM32F405RG/firmware.bin         |  Bin 177776 -> 51500 bytes
 .pio/build/genericSTM32F405RG/firmware.elf         |  Bin 306080 -> 118012 bytes
 .pio/build/genericSTM32F405RG/firmware.map         | 6312 +++++++-------------
 .pio/build/genericSTM32F405RG/idedata.json         |    1 -
 .pio/build/genericSTM32F405RG/lib32c/libRF24.a     |  Bin 39696 -> 39696 bytes
 .../build/genericSTM32F405RG/libFrameworkArduino.a |  Bin 107708 -> 107708 bytes
 .pio/build/genericSTM32F405RG/liba48/libSPI.a      |  Bin 10304 -> 10304 bytes
 .pio/build/genericSTM32F405RG/libace/libWire.a     |  Bin 21944 -> 21944 bytes
 .../src/AltitudeController.cpp.o                   |  Bin 5656 -> 0 bytes
 .../src/AttitudeController.cpp.o                   |  Bin 6596 -> 0 bytes
 .../genericSTM32F405RG/src/BarometerBMP388.cpp.o   |  Bin 9228 -> 9228 bytes
 .pio/build/genericSTM32F405RG/src/Debug.cpp.o      |  Bin 5996 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/Dshot4F405.cpp.o |  Bin 6536 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/EscDshot.cpp.o   |  Bin 3556 -> 0 bytes
 .../genericSTM32F405RG/src/FlightManager.cpp.o     |  Bin 9672 -> 0 bytes
 .../genericSTM32F405RG/src/GpsAutoConfig.cpp.o     |  Bin 3860 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/GpsParser.cpp.o  |  Bin 10680 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/GpsReader.cpp.o  |  Bin 7888 -> 0 bytes
 .../genericSTM32F405RG/src/HomeReference.cpp.o     |  Bin 12088 -> 0 bytes
 .../genericSTM32F405RG/src/Magnetometer.cpp.o      |  Bin 4088 -> 0 bytes
 .../genericSTM32F405RG/src/MotionMonitor.cpp.o     |  Bin 4128 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/MotorMixer.cpp.o |  Bin 1544 -> 0 bytes
 .../genericSTM32F405RG/src/NavigationEskf.cpp.o    |  Bin 16780 -> 0 bytes
 .../src/NavigationEstimator.cpp.o                  |  Bin 81476 -> 0 bytes
 .../src/NavigationMeasurements.cpp.o               |  Bin 10660 -> 0 bytes
 .../genericSTM32F405RG/src/ParameterManager.cpp.o  |  Bin 3196 -> 0 bytes
 .../src/PositionController.cpp.o                   |  Bin 8380 -> 0 bytes
 .../genericSTM32F405RG/src/PowerMonitor.cpp.o      |  Bin 2608 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/RadioLink.cpp.o  |  Bin 9524 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/Telemetry.cpp.o  |  Bin 33872 -> 0 bytes
 .pio/build/genericSTM32F405RG/src/main.cpp.o       |  Bin 8148 -> 9900 bytes
 .pio/build/project.checksum                        |    2 +-
 .vscode/settings.json                              |    7 +
 Ban code 3-12 them Vz gps.zip                      |  Bin 40306 -> 0 bytes
 Ban code 4-12 fix gate.zip                         |  Bin 47957 -> 0 bytes
 Calib baro/main.cpp                                |  322 +
 Calib baro/main2.cpp                               |    4 +-
... (18 file khác) ...
 58 files changed, 4322 insertions(+), 8663 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -Đã kiểm tra cấu trúc toàn bộ gói và đọc sâu luồng chạy, IMU, đầu ra EKF, controller, quản lý chuyến bay, mixer, DShot, tham số và các giao diện liên quan. Đây là phân tích tĩnh, c
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -- `platformio.ini`: chưa biết chính xác board, STM32 core, thư viện, build flags và bố trí bộ nhớ.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -8. `EscDshot::updateOutput`: chuyển lệnh bốn motor sang DShot.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -    M --> D["DShot hiện tại"]
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -Nhánh FlightManager→DShot thể hiện quyền ARM/STOP; không thêm một vòng xuất motor song song.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -| Chấp hành | `MotorMixer`, `EscDshot`, `Dshot4F405` | Ghép phân phối lực và phản hồi giới hạn; giữ driver phần cứng |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -`MotorMixer.cpp` kẹp riêng từng motor 1.000–2.000 µs rồi gọi EscDshot, chưa trả cờ saturation. Không lấy thứ tự Quad X mặc định của ArduPilot rồi gán motor cùng số: phải đối chiếu
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -### 6.3. DShot cần giữ đúng
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -- Driver dùng TIM1 + DMA2 Stream5 Channel6 ghi `GPIOB->BSRR`; PB6..PB9 là GPIO output, không dùng PWM TIM4 ở đây.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -- `DSHOT_PERIOD_US=1000` là gate; main chỉ gọi output khoảng mỗi 2 ms, không có vòng điều khiển 1 kHz độc lập.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -- EscDshot STOP khi <1.050 µs; vùng chạy kẹp tối thiểu 1.120 µs.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -- Mapping thực ở `Dshot4F405.cpp:74–85`: `map(throttle,1000,2000,48,2047)` sau khi kẹp 1.120–2.000. Vì vậy 1.120 µs ra khoảng **287**, không phải 48 như comment đầu mút có thể khi
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -| Mixer/actuator facade | Bố trí motor, giới hạn thực, actuator, nối driver DShot hiện tại |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -**Tệp:** MotorMixer, facade EscDshot, diagnostics; giữ driver DMA.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -**Đạt khi:** yêu cầu từng trục tạo đúng tổ hợp motor; mọi output hữu hạn và có giới hạn; saturation phản ánh thực tế và nối anti-windup. Không âm thầm đổi 1.120 µs→DShot khoảng 28
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -Đo baseline rồi thời gian từng module, phân vị/cực đại, sensor/RC service gaps, ISR DShot, tuổi mẫu/độ đầy queue. Chỉ chạy core đối chiếu trên F405 sau khi đo còn tài nguyên; ưu t
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -| `EscDshot.cpp/.h` | Nếu cần facade motor mới | Giữ mapping, phản chiếu limit thực, STOP/idle |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -| `Dshot4F405`, parser sensor, pinout | Giữ làm nền | Đổi ở đợt riêng nếu có vấn đề được chứng minh |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: -Chưa cần thay EKF, cấu hình BMP388, parser MTF/GPS, driver DShot hoặc tay điều khiển để làm cầu nối. Nếu sau đó đổi giao thức tune, tách thành đợt riêng có schema rõ.
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-g++.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\USBSerial.cpp
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\cdc\\cdc_queu
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\cdc\\usbd_cdc
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\cdc\\usbd_cdc
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\hid\\usbd_hid
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\hid\\usbd_hid
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usb_device_co
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usb_device_ct
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usb_device_io
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usbd_conf.c.o
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usbd_desc.c.o
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usbd_ep_conf.
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\USBDevice\\src\\usbd_if.c.o -
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\Peri
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\Peri
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\Peri
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-gcc.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\gene
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-g++.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\vari
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-g++.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\vari
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-g++.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduinoVariant\\vari
[COMPILER_OPT] compile_commands.json: +        "command": "C:\\Users\\Admin\\.platformio\\packages\\toolchain-gccarmnoneeabi\\bin\\arm-none-eabi-g++.exe -o .pio\\build\\genericSTM32F405RG\\FrameworkArduino\\HardwareSer
```
</details>

### `820ea91` (2026-12-06) — bản trước khi đổi sang EKF3
- Nhóm khớp: `COMPILER_OPT, DSHOT`
```text
 .pio/build/genericSTM32F405RG/.sconsign311.dblite  |   Bin 3831072 -> 3373465 bytes
 .pio/build/genericSTM32F405RG/firmware.bin         |   Bin 169800 -> 177488 bytes
 .pio/build/genericSTM32F405RG/firmware.elf         |   Bin 293268 -> 301292 bytes
 .pio/build/genericSTM32F405RG/firmware.map         |  3378 +-
 .pio/build/genericSTM32F405RG/idedata.json         |     1 -
 .pio/build/genericSTM32F405RG/lib32c/libRF24.a     |   Bin 39696 -> 39696 bytes
 .../Adafruit BusIO/Adafruit_BusIO_Register.cpp.o   |   Bin 7320 -> 0 bytes
 .../Adafruit BusIO/Adafruit_GenericDevice.cpp.o    |   Bin 2620 -> 0 bytes
 .../lib859/Adafruit BusIO/Adafruit_I2CDevice.cpp.o |   Bin 3892 -> 0 bytes
 .../lib859/Adafruit BusIO/Adafruit_SPIDevice.cpp.o |   Bin 6788 -> 0 bytes
 .../genericSTM32F405RG/lib859/libAdafruit BusIO.a  |   Bin 24348 -> 0 bytes
 .../build/genericSTM32F405RG/libFrameworkArduino.a |   Bin 107708 -> 107708 bytes
 .../Adafruit Unified Sensor/Adafruit_Sensor.cpp.o  |   Bin 3580 -> 0 bytes
 .../liba26/libAdafruit Unified Sensor.a            |   Bin 3862 -> 0 bytes
 .../Adafruit BMP3XX Library/Adafruit_BMP3XX.cpp.o  |   Bin 7844 -> 0 bytes
 .../liba3e/Adafruit BMP3XX Library/bmp3.c.o        |   Bin 10108 -> 0 bytes
 .../liba3e/libAdafruit BMP3XX Library.a            |   Bin 19294 -> 0 bytes
 .pio/build/genericSTM32F405RG/liba48/libSPI.a      |   Bin 10304 -> 10304 bytes
 .pio/build/genericSTM32F405RG/libace/libWire.a     |   Bin 21944 -> 21944 bytes
 .../libd1f/STM32duino STM32SD/SD.cpp.o             |   Bin 11056 -> 0 bytes
 .../libd1f/STM32duino STM32SD/Sd2Card.cpp.o        |   Bin 3300 -> 0 bytes
 .../libd1f/STM32duino STM32SD/SdFatFs.cpp.o        |   Bin 1976 -> 0 bytes
 .../libd1f/STM32duino STM32SD/bsp_sd.c.o           |   Bin 7356 -> 0 bytes
 .../libd1f/libSTM32duino STM32SD.a                 |   Bin 25454 -> 0 bytes
 .../genericSTM32F405RG/libd83/FatFs/diskio.c.o     |   Bin 1936 -> 0 bytes
 .../libd83/FatFs/drivers/sd_diskio.c.o             |   Bin 2396 -> 0 bytes
 .pio/build/genericSTM32F405RG/libd83/FatFs/ff.c.o  |   Bin 30020 -> 0 bytes
 .../genericSTM32F405RG/libd83/FatFs/ff_gen_drv.c.o |   Bin 1964 -> 0 bytes
 .../libd83/FatFs/option/cc932.c.o                  |   Bin 716 -> 0 bytes
 .../libd83/FatFs/option/cc936.c.o                  |   Bin 716 -> 0 bytes
 .../libd83/FatFs/option/cc949.c.o                  |   Bin 716 -> 0 bytes
 .../libd83/FatFs/option/cc950.c.o                  |   Bin 716 -> 0 bytes
 .../libd83/FatFs/option/ccsbcs.c.o                 |   Bin 2604 -> 0 bytes
 .../libd83/FatFs/option/syscall.c.o                |   Bin 1100 -> 0 bytes
 .pio/build/genericSTM32F405RG/libd83/libFatFs.a    |   Bin 44144 -> 0 bytes
 .../genericSTM32F405RG/src/ControllerBridge.cpp.o  |   Bin 0 -> 15544 bytes
 .../genericSTM32F405RG/src/NavigationEskf.cpp.o    |   Bin 16676 -> 16740 bytes
 .../src/NavigationEstimator.cpp.o                  |   Bin 73148 -> 80068 bytes
 .../src/NavigationMeasurements.cpp.o               |   Bin 7312 -> 10660 bytes
 .pio/build/genericSTM32F405RG/src/main.cpp.o       |   Bin 7432 -> 8148 bytes
... (221 file khác) ...
 261 files changed, 199451 insertions(+), 69727 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +Đã kiểm tra cấu trúc toàn bộ gói và đọc sâu luồng chạy, IMU, đầu ra EKF, controller, quản lý chuyến bay, mixer, DShot, tham số và các giao diện liên quan. Đây là phân tích tĩnh, c
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +- `platformio.ini`: chưa biết chính xác board, STM32 core, thư viện, build flags và bố trí bộ nhớ.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +8. `EscDshot::updateOutput`: chuyển lệnh bốn motor sang DShot.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +    M --> D["DShot hiện tại"]
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +Nhánh FlightManager→DShot thể hiện quyền ARM/STOP; không thêm một vòng xuất motor song song.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +| Chấp hành | `MotorMixer`, `EscDshot`, `Dshot4F405` | Ghép phân phối lực và phản hồi giới hạn; giữ driver phần cứng |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +`MotorMixer.cpp` kẹp riêng từng motor 1.000–2.000 µs rồi gọi EscDshot, chưa trả cờ saturation. Không lấy thứ tự Quad X mặc định của ArduPilot rồi gán motor cùng số: phải đối chiếu
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +### 6.3. DShot cần giữ đúng
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +- Driver dùng TIM1 + DMA2 Stream5 Channel6 ghi `GPIOB->BSRR`; PB6..PB9 là GPIO output, không dùng PWM TIM4 ở đây.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +- `DSHOT_PERIOD_US=1000` là gate; main chỉ gọi output khoảng mỗi 2 ms, không có vòng điều khiển 1 kHz độc lập.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +- EscDshot STOP khi <1.050 µs; vùng chạy kẹp tối thiểu 1.120 µs.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +- Mapping thực ở `Dshot4F405.cpp:74–85`: `map(throttle,1000,2000,48,2047)` sau khi kẹp 1.120–2.000. Vì vậy 1.120 µs ra khoảng **287**, không phải 48 như comment đầu mút có thể khi
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +| Mixer/actuator facade | Bố trí motor, giới hạn thực, actuator, nối driver DShot hiện tại |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +**Tệp:** MotorMixer, facade EscDshot, diagnostics; giữ driver DMA.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +**Đạt khi:** yêu cầu từng trục tạo đúng tổ hợp motor; mọi output hữu hạn và có giới hạn; saturation phản ánh thực tế và nối anti-windup. Không âm thầm đổi 1.120 µs→DShot khoảng 28
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +Đo baseline rồi thời gian từng module, phân vị/cực đại, sensor/RC service gaps, ISR DShot, tuổi mẫu/độ đầy queue. Chỉ chạy core đối chiếu trên F405 sau khi đo còn tài nguyên; ưu t
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +| `EscDshot.cpp/.h` | Nếu cần facade motor mới | Giữ mapping, phản chiếu limit thực, STOP/idle |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +| `Dshot4F405`, parser sensor, pinout | Giữ làm nền | Đổi ở đợt riêng nếu có vấn đề được chứng minh |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot.md: +Chưa cần thay EKF, cấu hình BMP388, parser MTF/GPS, driver DShot hoặc tay điều khiển để làm cầu nối. Nếu sau đó đổi giao thức tune, tách thành đợt riêng có schema rõ.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +Đã kiểm tra cấu trúc toàn bộ gói và đọc sâu luồng chạy, IMU, đầu ra EKF, controller, quản lý chuyến bay, mixer, DShot, tham số và các giao diện liên quan. Hai tệp cấu hình/radio đ
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +**Đã nhận đủ hai tệp từng thiếu trong ZIP:** `platformio(2).ini` làm cấu hình `platformio.ini`, và `RadioLink(20261205-174555).cpp` làm `src/RadioLink.cpp`. Đã chuẩn bị bản sao dù
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +8. `EscDshot::updateOutput`: chuyển lệnh bốn motor sang DShot.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +    M --> D["DShot hiện tại"]
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +Nhánh FlightManager→DShot thể hiện quyền ARM/STOP; không thêm một vòng xuất motor song song.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +| Chấp hành | `MotorMixer`, `EscDshot`, `Dshot4F405` | Ghép phân phối lực và phản hồi giới hạn; giữ driver phần cứng |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +`MotorMixer.cpp` kẹp riêng từng motor 1.000–2.000 µs rồi gọi EscDshot, chưa trả cờ saturation. Không lấy thứ tự Quad X mặc định của ArduPilot rồi gán motor cùng số: phải đối chiếu
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +### 6.3. DShot cần giữ đúng
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +- Driver dùng TIM1 + DMA2 Stream5 Channel6 ghi `GPIOB->BSRR`; PB6..PB9 là GPIO output, không dùng PWM TIM4 ở đây.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +- `DSHOT_PERIOD_US=1000` là gate; main chỉ gọi output khoảng mỗi 2 ms, không có vòng điều khiển 1 kHz độc lập.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +- EscDshot STOP khi <1.050 µs; vùng chạy kẹp tối thiểu 1.120 µs.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +- Mapping thực ở `Dshot4F405.cpp:74–85`: `map(throttle,1000,2000,48,2047)` sau khi kẹp 1.120–2.000. Vì vậy 1.120 µs ra khoảng **287**, không phải 48 như comment đầu mút có thể khi
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +| Mixer/actuator facade | Bố trí motor, giới hạn thực, actuator, nối driver DShot hiện tại |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +**Tệp:** MotorMixer, facade EscDshot, diagnostics; giữ driver DMA.
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +**Đạt khi:** yêu cầu từng trục tạo đúng tổ hợp motor; mọi output hữu hạn và có giới hạn; saturation phản ánh thực tế và nối anti-windup. Không âm thầm đổi 1.120 µs→DShot khoảng 28
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +Đo baseline rồi thời gian từng module, phân vị/cực đại, sensor/RC service gaps, ISR DShot, tuổi mẫu/độ đầy queue. Chỉ chạy core đối chiếu trên F405 sau khi đo còn tài nguyên; ưu t
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +| `EscDshot.cpp/.h` | Nếu cần facade motor mới | Giữ mapping, phản chiếu limit thực, STOP/idle |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +| `Dshot4F405`, parser sensor, pinout | Giữ làm nền | Đổi ở đợt riêng nếu có vấn đề được chứng minh |
[DSHOT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +Chưa cần thay EKF, cấu hình BMP388, parser MTF/GPS, driver DShot hoặc tay điều khiển để làm cầu nối. Nếu sau đó đổi giao thức tune, tách thành đợt riêng có schema rõ.
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +## 15. Bổ sung từ platformio.ini và RadioLink hiện tại
[COMPILER_OPT] Phan_tich_Final5_va_lo_trinh_ghep_ArduPilot2.md: +| `platformio(2).ini` | `platformio.ini` | `b6031c9ca3bd64f726bc2cba39b2398ab6cd8c74ef4280edef5743e329fcc704` |
```
</details>

### `59ea762` (2026-10-30) — Bản giữ vị trí còn lỗi pos wait
- Nhóm khớp: `COMPILER_OPT, DSHOT`
```text
 .pio/build/genericSTM32F405RG/.sconsign311.dblite  |   Bin 3536186 -> 3837647 bytes
 .pio/build/genericSTM32F405RG/firmware.bin         |   Bin 155880 -> 162176 bytes
 .pio/build/genericSTM32F405RG/firmware.elf         |   Bin 273244 -> 280852 bytes
 .pio/build/genericSTM32F405RG/firmware.map         |  3387 +++---
 .pio/build/genericSTM32F405RG/idedata.json         |     2 +-
 .pio/build/genericSTM32F405RG/lib32c/libRF24.a     |   Bin 39696 -> 39696 bytes
 .../genericSTM32F405RG/lib859/libAdafruit BusIO.a  |   Bin 24348 -> 24348 bytes
 .../build/genericSTM32F405RG/libFrameworkArduino.a |   Bin 107708 -> 107708 bytes
 .../liba26/libAdafruit Unified Sensor.a            |   Bin 3862 -> 3862 bytes
 .../liba3e/libAdafruit BMP3XX Library.a            |   Bin 19294 -> 19294 bytes
 .pio/build/genericSTM32F405RG/liba48/libSPI.a      |   Bin 10304 -> 10304 bytes
 .pio/build/genericSTM32F405RG/libace/libWire.a     |   Bin 21944 -> 21944 bytes
 .../libd1f/STM32duino STM32SD/SD.cpp.o             |   Bin 0 -> 11056 bytes
 .../libd1f/STM32duino STM32SD/Sd2Card.cpp.o        |   Bin 0 -> 3300 bytes
 .../libd1f/STM32duino STM32SD/SdFatFs.cpp.o        |   Bin 0 -> 1976 bytes
 .../libd1f/STM32duino STM32SD/bsp_sd.c.o           |   Bin 0 -> 7356 bytes
 .../libd1f/libSTM32duino STM32SD.a                 |   Bin 0 -> 25454 bytes
 .../genericSTM32F405RG/libd83/FatFs/diskio.c.o     |   Bin 0 -> 1936 bytes
 .../libd83/FatFs/drivers/sd_diskio.c.o             |   Bin 0 -> 2396 bytes
 .pio/build/genericSTM32F405RG/libd83/FatFs/ff.c.o  |   Bin 0 -> 30020 bytes
 .../genericSTM32F405RG/libd83/FatFs/ff_gen_drv.c.o |   Bin 0 -> 1964 bytes
 .../libd83/FatFs/option/cc932.c.o                  |   Bin 0 -> 716 bytes
 .../libd83/FatFs/option/cc936.c.o                  |   Bin 0 -> 716 bytes
 .../libd83/FatFs/option/cc949.c.o                  |   Bin 0 -> 716 bytes
 .../libd83/FatFs/option/cc950.c.o                  |   Bin 0 -> 716 bytes
 .../libd83/FatFs/option/ccsbcs.c.o                 |   Bin 0 -> 2604 bytes
 .../libd83/FatFs/option/syscall.c.o                |   Bin 0 -> 1100 bytes
 .pio/build/genericSTM32F405RG/libd83/libFatFs.a    |   Bin 0 -> 44144 bytes
 .../src/AltitudeController.cpp.o                   |   Bin 5764 -> 5664 bytes
 .../src/AttitudeController.cpp.o                   |   Bin 5040 -> 6580 bytes
 .pio/build/genericSTM32F405RG/src/Debug.cpp.o      |   Bin 5996 -> 5996 bytes
 .../genericSTM32F405RG/src/FlightManager.cpp.o     |   Bin 9764 -> 9672 bytes
 .../genericSTM32F405RG/src/HomeReference.cpp.o     |   Bin 12088 -> 12088 bytes
 .../build/genericSTM32F405RG/src/ImuICM20602.cpp.o |   Bin 10768 -> 10840 bytes
 .../genericSTM32F405RG/src/MotionMonitor.cpp.o     |   Bin 4128 -> 4128 bytes
 .../genericSTM32F405RG/src/NavigationEskf.cpp.o    |   Bin 12888 -> 15708 bytes
 .../src/NavigationEstimator.cpp.o                  |   Bin 57732 -> 65496 bytes
 .../src/NavigationMeasurements.cpp.o               |   Bin 6364 -> 6364 bytes
 .../src/PositionController.cpp.o                   |   Bin 7972 -> 7988 bytes
 .pio/build/genericSTM32F405RG/src/RadioLink.cpp.o  |   Bin 15780 -> 9524 bytes
... (98 file khác) ...
 138 files changed, 48329 insertions(+), 2261 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] platformio.ini: -    https://github.com/simondlevy/DshotSTM32.git
[DSHOT] platformio.ini: +    https://github.com/simondlevy/DshotSTM32.git
```
</details>

### `11d8778` (2026-10-23) — kalman 17 biến alt
- Nhóm khớp: `DSHOT`
```text
 .pio/build/genericSTM32F405RG/.sconsign311.dblite  |    Bin 3361802 -> 3536186 bytes
 .pio/build/genericSTM32F405RG/firmware.bin         |    Bin 109860 -> 155880 bytes
 .pio/build/genericSTM32F405RG/firmware.elf         |    Bin 207632 -> 273244 bytes
 .pio/build/genericSTM32F405RG/firmware.map         |   3919 +-
 .pio/build/genericSTM32F405RG/lib32c/libRF24.a     |    Bin 39696 -> 39696 bytes
 .../genericSTM32F405RG/lib859/libAdafruit BusIO.a  |    Bin 24348 -> 24348 bytes
 .../build/genericSTM32F405RG/libFrameworkArduino.a |    Bin 107708 -> 107708 bytes
 .../liba26/libAdafruit Unified Sensor.a            |    Bin 3862 -> 3862 bytes
 .../liba3e/libAdafruit BMP3XX Library.a            |    Bin 19294 -> 19294 bytes
 .pio/build/genericSTM32F405RG/liba48/libSPI.a      |    Bin 10304 -> 10304 bytes
 .pio/build/genericSTM32F405RG/libace/libWire.a     |    Bin 21944 -> 21944 bytes
 .../src/AltitudeController.cpp.o                   |    Bin 11872 -> 5764 bytes
 .../genericSTM32F405RG/src/AltitudeKalman.cpp.o    |    Bin 6900 -> 0 bytes
 .../src/AttitudeController.cpp.o                   |    Bin 0 -> 5040 bytes
 .../genericSTM32F405RG/src/BarometerBMP388.cpp.o   |    Bin 9172 -> 9228 bytes
 .pio/build/genericSTM32F405RG/src/Debug.cpp.o      |    Bin 4916 -> 5996 bytes
 .../genericSTM32F405RG/src/FlightController.cpp.o  |    Bin 5872 -> 0 bytes
 .../genericSTM32F405RG/src/FlightManager.cpp.o     |    Bin 0 -> 9764 bytes
 .../genericSTM32F405RG/src/GpsAutoConfig.cpp.o     |    Bin 0 -> 3752 bytes
 .pio/build/genericSTM32F405RG/src/GpsParser.cpp.o  |    Bin 10144 -> 10680 bytes
 .pio/build/genericSTM32F405RG/src/GpsReader.cpp.o  |    Bin 3084 -> 4588 bytes
 .../genericSTM32F405RG/src/HomeReference.cpp.o     |    Bin 0 -> 12088 bytes
 .../build/genericSTM32F405RG/src/ImuICM20602.cpp.o |    Bin 11080 -> 10768 bytes
 .../genericSTM32F405RG/src/MotionMonitor.cpp.o     |    Bin 0 -> 4128 bytes
 .pio/build/genericSTM32F405RG/src/MotorMixer.cpp.o |    Bin 0 -> 1544 bytes
 .../genericSTM32F405RG/src/NavigationEskf.cpp.o    |    Bin 0 -> 12888 bytes
 .../src/NavigationEstimator.cpp.o                  |    Bin 0 -> 57732 bytes
 .../src/NavigationMeasurements.cpp.o               |    Bin 0 -> 6364 bytes
 .../genericSTM32F405RG/src/OpticalFlowMTF.cpp.o    |    Bin 4776 -> 4924 bytes
 .../genericSTM32F405RG/src/ParameterManager.cpp.o  |    Bin 0 -> 3196 bytes
 .../src/PositionController.cpp.o                   |    Bin 13372 -> 7972 bytes
 .../genericSTM32F405RG/src/PositionKalman.cpp.o    |    Bin 5332 -> 0 bytes
 .../genericSTM32F405RG/src/PowerMonitor.cpp.o      |    Bin 2608 -> 2608 bytes
 .pio/build/genericSTM32F405RG/src/RadioLink.cpp.o  |    Bin 8460 -> 15780 bytes
 .pio/build/genericSTM32F405RG/src/Telemetry.cpp.o  |    Bin 0 -> 20716 bytes
 .pio/build/genericSTM32F405RG/src/main.cpp.o       |    Bin 4960 -> 7176 bytes
 .pio/build/project.checksum                        |      2 +-
 Alt hold/RadioLink.cpp                             |    353 -
 Alt hold/RadioLink.h                               |     20 -
 Alt hold/RadioProtocol.h                           |    101 -
... (188 file khác) ...
 228 files changed, 1136775 insertions(+), 612459 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] include/RadioProtocol.h: +        uint16_t motorCommandUs10[4]; // 0.1 equivalent us/count; DShot output
[DSHOT] src/AttitudeController.cpp: -    EscDshot::setMotorMicroseconds(
[DSHOT] src/Debug.cpp: -    Serial.print(">DshotNormalized:");
[DSHOT] src/MotorMixer.cpp: +#include "EscDshot.h"
[DSHOT] src/MotorMixer.cpp: +    EscDshot::setMotorMicroseconds(
[DSHOT] src/main.cpp: -    EscDshot::begin(droneState.esc);
[DSHOT] src/main.cpp: +    EscDshot::begin(droneState.esc);PowerMonitor::begin(droneState.power);
[DSHOT] src/main.cpp: +        EscDshot::updateOutput(s.esc);
[DSHOT] src/main.cpp: -    EscDshot::updateOutput(droneState.esc);
```
</details>

### `b949b4b` (2026-09-30) — update giữ vị trí
- Nhóm khớp: `DSHOT`
```text
 .pio/build/genericSTM32F405RG/.sconsign311.dblite  |    Bin 3012055 -> 3259914 bytes
 .pio/build/genericSTM32F405RG/firmware.bin         |    Bin 25384 -> 82964 bytes
 .pio/build/genericSTM32F405RG/firmware.elf         |    Bin 73312 -> 161416 bytes
 .pio/build/genericSTM32F405RG/firmware.map         |   4693 +-
 .pio/build/genericSTM32F405RG/lib32c/libRF24.a     |    Bin 39696 -> 39696 bytes
 .../genericSTM32F405RG/lib859/libAdafruit BusIO.a  |    Bin 24348 -> 24348 bytes
 .../build/genericSTM32F405RG/libFrameworkArduino.a |    Bin 107708 -> 107708 bytes
 .../liba26/libAdafruit Unified Sensor.a            |    Bin 3862 -> 3862 bytes
 .../liba3e/libAdafruit BMP3XX Library.a            |    Bin 19294 -> 19294 bytes
 .pio/build/genericSTM32F405RG/liba48/libSPI.a      |    Bin 10304 -> 10304 bytes
 .pio/build/genericSTM32F405RG/libace/libWire.a     |    Bin 21944 -> 21944 bytes
 .../src/AltitudeController.cpp.o                   |    Bin 0 -> 11880 bytes
 .../genericSTM32F405RG/src/AltitudeKalman.cpp.o    |    Bin 0 -> 6900 bytes
 .../genericSTM32F405RG/src/BarometerBMP388.cpp.o   |    Bin 0 -> 9752 bytes
 .pio/build/genericSTM32F405RG/src/Debug.cpp.o      |    Bin 0 -> 4916 bytes
 .pio/build/genericSTM32F405RG/src/EscDshot.cpp.o   |    Bin 0 -> 3556 bytes
 .../genericSTM32F405RG/src/FlightController.cpp.o  |    Bin 0 -> 5872 bytes
 .../build/genericSTM32F405RG/src/ImuICM20602.cpp.o |    Bin 0 -> 11080 bytes
 .../genericSTM32F405RG/src/OpticalFlowMTF.cpp.o    |    Bin 0 -> 4776 bytes
 .../src/PositionController.cpp.o                   |    Bin 0 -> 10448 bytes
 .../genericSTM32F405RG/src/PositionKalman.cpp.o    |    Bin 0 -> 4400 bytes
 .../genericSTM32F405RG/src/PowerMonitor.cpp.o      |    Bin 0 -> 2608 bytes
 .pio/build/genericSTM32F405RG/src/RadioLink.cpp.o  |    Bin 0 -> 7400 bytes
 .pio/build/genericSTM32F405RG/src/main.cpp.o       |    Bin 4176 -> 4448 bytes
 .pio/build/project.checksum                        |      2 +-
 EscDshot_integrated_4motor.zip                     |    Bin 0 -> 2583 bytes
 .../PositionController4.cpp                        |      9 +-
 Pos hold/PositionKalman4.cpp                       |    468 +
 Test mtf+imu/RadioLink.cpp                         |    190 +
 Test mtf+imu/RadioLink.h                           |     42 +
 Test mtf+imu/RadioProtocol.h                       |     62 +
 Test mtf+imu/main4.cpp                             |    192 +
 Test mtf/RadioLink.cpp                             |    154 +
 Test mtf/RadioLink.h                               |     38 +
 Test mtf/RadioProtocol.h                           |     64 +
 Test mtf/main4.cpp                                 |    157 +
 code drone.zip                                     |    Bin 0 -> 62004 bytes
 data/main4.cpp                                     |    375 +
 .../ICM20602_BIAS_20260928_181507_907552.zip       |    Bin 0 -> 25783274 bytes
 .../events.log                                     |    100 +
... (22 file khác) ...
 62 files changed, 607708 insertions(+), 1805 deletions(-)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] src/EscDshot.cpp: +#include "EscDshot.h"
[DSHOT] src/EscDshot.cpp: +#include "Dshot4F405.h"
[DSHOT] src/EscDshot.cpp: +    // Dshot4F405 tự phát frame liên tục ở 8 kHz bằng TIM1 + DMA.
[DSHOT] src/EscDshot.cpp: +    uint32_t lastDshotUs = 0;
[DSHOT] src/EscDshot.cpp: +    uint16_t motorUsToDshot(float motorUs)
[DSHOT] src/EscDshot.cpp: +        return Dshot4F405::throttleToDshot(throttleUs);
[DSHOT] src/EscDshot.cpp: +void EscDshot::begin(EscState& state)
[DSHOT] src/EscDshot.cpp: +    dshot4.begin();
[DSHOT] src/EscDshot.cpp: +    lastDshotUs = micros();
[DSHOT] src/EscDshot.cpp: +void EscDshot::stopAll(EscState& state)
[DSHOT] src/EscDshot.cpp: +    // Driver vẫn phát DShot frame 0 liên tục ở 8 kHz.
[DSHOT] src/EscDshot.cpp: +    dshot4.writeAll(0);
[DSHOT] src/EscDshot.cpp: +void EscDshot::setMotorMicroseconds(
[DSHOT] src/EscDshot.cpp: +void EscDshot::updateThrottle(
[DSHOT] src/EscDshot.cpp: +void EscDshot::updateOutput(EscState& state)
[DSHOT] src/EscDshot.cpp: +            nowUs - lastDshotUs
[DSHOT] src/EscDshot.cpp: +        AppConfig::DSHOT_PERIOD_US
[DSHOT] src/EscDshot.cpp: +    lastDshotUs = nowUs;
[DSHOT] src/EscDshot.cpp: +    // Chuyển lại về DShot raw value theo đúng mapping của testdc.cpp:
[DSHOT] src/EscDshot.cpp: +    const uint16_t m1 = motorUsToDshot(state.motorMicroseconds[0]);
[DSHOT] src/EscDshot.cpp: +    const uint16_t m2 = motorUsToDshot(state.motorMicroseconds[1]);
[DSHOT] src/EscDshot.cpp: +    const uint16_t m3 = motorUsToDshot(state.motorMicroseconds[2]);
[DSHOT] src/EscDshot.cpp: +    const uint16_t m4 = motorUsToDshot(state.motorMicroseconds[3]);
[DSHOT] src/EscDshot.cpp: +    // Dshot4F405 sẽ phát lặp liên tục ở 8 kHz bằng DMA.
[DSHOT] src/EscDshot.cpp: +    dshot4.write(m1, m2, m3, m4);
[DSHOT] src/main.cpp: -#include "Dshot4F405.h"
[DSHOT] src/main.cpp: -// TEST 4 MOTOR - STM32F405 - DSHOT300
[DSHOT] src/main.cpp: -// Driver KHÔNG dùng dshot_stm32 library.
[DSHOT] src/main.cpp: -// Dùng TIM1 + DMA2 Stream5 Ch6 + GPIOB->BSRR.
[DSHOT] src/main.cpp: -// Tất cả 4 motor phát frame DShot đồng thời trên cùng GPIOB.
[DSHOT] src/main.cpp: -static uint16_t currentDshot = 0;
[DSHOT] src/main.cpp: -    Serial.println("STM32F405 - 4 MOTOR DSHOT300");
[DSHOT] src/main.cpp: -    Serial.print("TIM1 clock = ");
[DSHOT] src/main.cpp: -    Serial.println(dshot4.timerClockHz());
[DSHOT] src/main.cpp: -    Serial.println(dshot4.tickHz());
[DSHOT] src/main.cpp: -    Serial.print("DShot bit   = ");
[DSHOT] src/main.cpp: -    Serial.println(dshot4.actualDshotBitRate());
[DSHOT] src/main.cpp: -    Serial.println(dshot4.actualUpdateRate());
[DSHOT] src/main.cpp: +#include "EscDshot.h"
[DSHOT] src/main.cpp: +    EscDshot::begin(droneState.esc);
```
</details>

### `12dd099` (2026-09-25) — first commit
- Nhóm khớp: `COMPILER_OPT, DSHOT`
```text
 .gitignore                                         |      5 +
 .pio/build/genericSTM32F405RG/.sconsign311.dblite  |    Bin 0 -> 3012055 bytes
 .../FrameworkArduino/HardwareSerial.cpp.o          |    Bin 0 -> 11888 bytes
 .../FrameworkArduino/IPAddress.cpp.o               |    Bin 0 -> 3920 bytes
 .../FrameworkArduino/Print.cpp.o                   |    Bin 0 -> 12200 bytes
 .../FrameworkArduino/RingBuffer.cpp.o              |    Bin 0 -> 1180 bytes
 .../FrameworkArduino/Stream.cpp.o                  |    Bin 0 -> 6384 bytes
 .../genericSTM32F405RG/FrameworkArduino/Tone.cpp.o |    Bin 0 -> 3776 bytes
 .../FrameworkArduino/WInterrupts.cpp.o             |    Bin 0 -> 3612 bytes
 .../FrameworkArduino/WMath.cpp.o                   |    Bin 0 -> 1712 bytes
 .../FrameworkArduino/WSerial.cpp.o                 |    Bin 0 -> 1248 bytes
 .../FrameworkArduino/WString.cpp.o                 |    Bin 0 -> 21304 bytes
 .../genericSTM32F405RG/FrameworkArduino/abi.cpp.o  |    Bin 0 -> 992 bytes
 .../FrameworkArduino/avr/dtostrf.c.o               |    Bin 0 -> 1964 bytes
 .../genericSTM32F405RG/FrameworkArduino/board.c.o  |    Bin 0 -> 904 bytes
 .../FrameworkArduino/core_debug.c.o                |    Bin 0 -> 956 bytes
 .../genericSTM32F405RG/FrameworkArduino/hooks.c.o  |    Bin 0 -> 852 bytes
 .../genericSTM32F405RG/FrameworkArduino/itoa.c.o   |    Bin 0 -> 1472 bytes
 .../genericSTM32F405RG/FrameworkArduino/main.cpp.o |    Bin 0 -> 1760 bytes
 .../FrameworkArduino/pins_arduino.c.o              |    Bin 0 -> 1896 bytes
 .../FrameworkArduino/stm32/startup_stm32yyxx.S.o   |    Bin 0 -> 5840 bytes
 .../FrameworkArduino/wiring_analog.c.o             |    Bin 0 -> 4200 bytes
 .../FrameworkArduino/wiring_digital.c.o            |    Bin 0 -> 2840 bytes
 .../FrameworkArduino/wiring_pulse.cpp.o            |    Bin 0 -> 1780 bytes
 .../FrameworkArduino/wiring_shift.c.o              |    Bin 0 -> 1612 bytes
 .../FrameworkArduino/wiring_time.c.o               |    Bin 0 -> 1588 bytes
 .../FrameworkArduinoVariant/PeripheralPins.c.o     |    Bin 0 -> 6660 bytes
 .../PeripheralPins_FEATHER_F405.c.o                |    Bin 0 -> 736 bytes
 .../PeripheralPins_MICROMOD_F405.c.o               |    Bin 0 -> 740 bytes
 .../FrameworkArduinoVariant/generic_clock.c.o      |    Bin 0 -> 1204 bytes
 .../variant_FEATHER_F405.cpp.o                     |    Bin 0 -> 732 bytes
 .../variant_MICROMOD_F405.cpp.o                    |    Bin 0 -> 732 bytes
 .../FrameworkArduinoVariant/variant_generic.cpp.o  |    Bin 0 -> 1244 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal.c.o           |    Bin 0 -> 6216 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal_adc.c.o       |    Bin 0 -> 7632 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal_adc_ex.c.o    |    Bin 0 -> 5596 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal_can.c.o       |    Bin 0 -> 728 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal_ccb.c.o       |    Bin 0 -> 728 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal_cec.c.o       |    Bin 0 -> 728 bytes
 .../SrcWrapper/src/HAL/stm32yyxx_hal_comp.c.o      |    Bin 0 -> 728 bytes
... (451 file khác) ...
 491 files changed, 986346 insertions(+)
```
<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>

```diff
[DSHOT] include/AppConfig.h: +    // DShot
[DSHOT] include/AppConfig.h: +    constexpr uint32_t DSHOT_UPDATE_HZ = 1000;
[DSHOT] include/AppConfig.h: +    constexpr uint32_t DSHOT_PERIOD_US =
[DSHOT] include/AppConfig.h: +        1000000UL / DSHOT_UPDATE_HZ;
[DSHOT] include/Dshot4F405.h: +class Dshot4F405
[DSHOT] include/Dshot4F405.h: +    // DShot300 = 300 kbit/s, 16 bit/frame.
[DSHOT] include/Dshot4F405.h: +    // Dùng 8 DMA ticks / 1 DShot bit => 2.4 MHz DMA rate.
[DSHOT] include/Dshot4F405.h: +    static constexpr uint32_t DSHOT_RATE_HZ   = 300000UL;
[DSHOT] include/Dshot4F405.h: +    static constexpr uint32_t TICK_RATE_HZ    = DSHOT_RATE_HZ * 8UL;
[DSHOT] include/Dshot4F405.h: +    Dshot4F405();
[DSHOT] include/Dshot4F405.h: +    // Giá trị DShot trực tiếp: 0..2047.
[DSHOT] include/Dshot4F405.h: +    static uint16_t throttleToDshot(int throttle);
[DSHOT] include/Dshot4F405.h: +    float actualDshotBitRate() const { return (float)_actualTickHz / 8.0f; }
[DSHOT] include/Dshot4F405.h: +    // Gọi từ DMA2_Stream5_IRQHandler().
[DSHOT] include/Dshot4F405.h: +    static Dshot4F405 *_instance;
[DSHOT] include/Dshot4F405.h: +extern Dshot4F405 dshot4;
[DSHOT] include/EscDshot.h: +namespace EscDshot
[DSHOT] include/Pins.h: +    // DShot300
[COMPILER_OPT] platformio.ini: +build_flags =
[DSHOT] platformio.ini: +    https://github.com/simondlevy/DshotSTM32.git
[DSHOT] src/Dshot4F405.cpp: +#include "Dshot4F405.h"
[DSHOT] src/Dshot4F405.cpp: +Dshot4F405 *Dshot4F405::_instance = nullptr;
[DSHOT] src/Dshot4F405.cpp: +Dshot4F405 dshot4;
[DSHOT] src/Dshot4F405.cpp: +Dshot4F405::Dshot4F405()
[DSHOT] src/Dshot4F405.cpp: +uint32_t Dshot4F405::getTimer1ClockHz()
[DSHOT] src/Dshot4F405.cpp: +    // TIM1 nằm trên APB2. Khi APB2 prescaler != 1, timer clock = 2 x PCLK2.
[DSHOT] src/Dshot4F405.cpp: +uint16_t Dshot4F405::makePacket(uint16_t value, bool telemetry)
[DSHOT] src/Dshot4F405.cpp: +uint16_t Dshot4F405::throttleToDshot(int throttle)
[DSHOT] src/Dshot4F405.cpp: +void Dshot4F405::configureGpio()
[DSHOT] src/Dshot4F405.cpp: +void Dshot4F405::clearDmaFlags()
[DSHOT] src/Dshot4F405.cpp: +void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
[DSHOT] src/Dshot4F405.cpp: +    // Mỗi DShot bit dùng 8 timer ticks = 3.333 us.
[DSHOT] src/Dshot4F405.cpp: +void Dshot4F405::configureTimerAndDma()
[DSHOT] src/Dshot4F405.cpp: +    TIM1->CR1 = 0;
[DSHOT] src/Dshot4F405.cpp: +    TIM1->CR2 = 0;
[DSHOT] src/Dshot4F405.cpp: +    TIM1->SMCR = 0;
[DSHOT] src/Dshot4F405.cpp: +    TIM1->DIER = 0;
[DSHOT] src/Dshot4F405.cpp: +    TIM1->CCER = 0;
[DSHOT] src/Dshot4F405.cpp: +    TIM1->CNT = 0;
[DSHOT] src/Dshot4F405.cpp: +    TIM1->PSC = 0;
```
</details>

### Working tree (chưa commit): `src/AppTasks.cpp`, `src/RadioLink.cpp`, `include/RadioLink.h`
```diff
diff --git a/include/RadioLink.h b/include/RadioLink.h
index 8f5cd45..a7bd643 100644
--- a/include/RadioLink.h
+++ b/include/RadioLink.h
@@ -5,6 +5,7 @@ struct Diagnostics {
     uint32_t pollMaxGapUs=0,rxFullPolls=0,staleDrains=0,ackRejected=0;
     uint32_t ackAttempts=0,ackQueued=0; // Legacy CSV positions: grants and TX starts.
     uint32_t downDone=0,downFailed=0,downLate=0,downEmpty=0,downMaxUs=0;
+    uint32_t turnMinUs=0,turnMaxUs=0,lateGrant=0,lateStart=0;
     uint32_t rcPackets=0,rcLost=0,rcLastMs=0,rcMaxGapMs=0;
     uint32_t uiQueued=0,uiLastMs=0,uiMaxGapMs=0;
     uint16_t uiFlags=0;
@@ -12,6 +13,8 @@ struct Diagnostics {
 };
 const Diagnostics& diagnostics(); // Radio task only.
 bool begin(RadioState&);
+// Delay to next turnaround event. False means normal RX polling.
+bool nextWake(uint32_t& delayUs);
 // Radio task decodes into private input. Controller tuning is applied by its owner.
 bool poll(AppMessages::RadioInput&,bool blockConfig);
 }
diff --git a/src/AppTasks.cpp b/src/AppTasks.cpp
index 23a4c62..e15d8bc 100644
--- a/src/AppTasks.cpp
+++ b/src/AppTasks.cpp
@@ -1,6 +1,7 @@
 #include "CcmRam.h"
 #include <STM32FreeRTOS.h>
 #include <Arduino.h>
+#include <HardwareTimer.h>
 #include "AppTasks.h"
 #include "AppExchange.h"
 #include "Dshot4F405.h"
@@ -182,7 +183,7 @@ void printTiming(const AppMessages::FlightState& flight){
         " lastStop=%u/%lu/%u/%d/%d/%d/%d pkt=%04X/%04X/%04X/%04X pb9=%04X/%04X dma=%u/%u/%u/%u/%lX"
         " sw=%u rf=%lu/%lu/%lu/%lu/%u/%u ui=%lu/%lu/%lu/%04X"
         " sync=%lu/%lu/%lu/%lu/%lu/%ld/%ld/%ld"
-        " pollMaxUs=%lu rxFull=%lu staleDrain=%lu ackReject=%lu down=%lu/%lu/%lu/%lu/%lu"
+        " pollMaxUs=%lu rxFull=%lu staleDrain=%lu ackReject=%lu down=%lu/%lu/%lu/%lu/%lu turn=%lu/%lu/%lu/%lu"
         " reject=%u/%lu/%ld/%lu/%ld/%u/%u/%u/%lu/%lu bg=%u/%u\n",
         (unsigned long)t.samples,(unsigned long)t.windowUs,(unsigned long)t.dtMin,
         (unsigned long)t.dtMax,(unsigned long)t.workMax,(unsigned long)t.late,
@@ -242,6 +243,8 @@ void printTiming(const AppMessages::FlightState& flight){
         (unsigned long)radio.staleDrains,(unsigned long)radio.ackRejected,
         (unsigned long)radio.downDone,(unsigned long)radio.downFailed,
         (unsigned long)radio.downLate,(unsigned long)radio.downEmpty,(unsigned long)radio.downMaxUs,
+        (unsigned long)radio.turnMinUs,(unsigned long)radio.turnMaxUs,
+        (unsigned long)radio.lateGrant,(unsigned long)radio.lateStart,
         unsigned(flight.predictor.rejectReason),(unsigned long)flight.predictor.rejectAgeUs,
         (long)flight.predictor.rejectRawDeltaUs,(unsigned long)flight.predictor.rejectReplayDtUs,
         (long)flight.predictor.rejectHistoryGapUs,unsigned(flight.predictor.latchReason),
@@ -334,12 +337,44 @@ void uartTask(void*)
 AppMessages::UartRequest uartRequest;
 AppMessages::UartResponse uartResponse;
 
+// TIM7 is a one-shot alarm. SPI and all radio state stay in RadioTask.
+void wakeRadio(){
+    BaseType_t higher=pdFALSE;
+    vTaskNotifyGiveFromISR(taskHandles[2],&higher);
+    portYIELD_FROM_ISR(higher);
+}
+void initRadioAlarm(){
+    static HardwareTimer alarm(TIM7);
+    alarm.setInterruptPriority(7,0);
+    alarm.setPrescaleFactor(alarm.getTimerClkFreq()/1000000U);
+    TIM7->CR1=TIM_CR1_OPM; // no ARR preload
+    TIM7->EGR=TIM_EGR_UG;
+    TIM7->SR=0;
+    alarm.attachInterrupt(wakeRadio);
+}
+void waitRadioAlarm(uint32_t delayUs){
+    if(!delayUs)return;
+    TIM7->ARR=delayUs-1;
+    TIM7->CNT=0;
+    TIM7->SR=0;
+    TIM7->CR1=TIM_CR1_OPM|TIM_CR1_CEN;
+    // Bound a missed alarm even if its IRQ never reaches FreeRTOS.
+    if(!ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(3))){
+        taskENTER_CRITICAL();
+        TIM7->CR1=TIM_CR1_OPM;
+        TIM7->SR=0;
+        NVIC_ClearPendingIRQ(TIM7_IRQn);
+        taskEXIT_CRITICAL();
+        ulTaskNotifyTake(pdTRUE,0);
+    }
+}
 void radioTask(void*)
 {
     static AppMessages::RadioRequest startup;
     static AppMessages::RadioResponse response;
     AppExchange::receive(startup);
     configASSERT(startup.job==AppMessages::RadioJob::Begin);
+    initRadioAlarm();
     RadioLink::begin(response.input.radio);
     response.profile=Telemetry::profile();
     AppExchange::publish(response.input);
@@ -369,7 +404,11 @@ void radioTask(void*)
             uint32_t(radioDoneUs-telemetryDoneUs)};
         ++radioTiming.jobs;
         for(unsigned i=0;i<4;++i)radioTiming.maxUs[i]=max(radioTiming.maxUs[i],stages[i]);
-        waitForNextPeriod(wake,pdMS_TO_TICKS(1));
+        uint32_t delayUs=0;
+        if(RadioLink::nextWake(delayUs)){
+            waitRadioAlarm(delayUs);
+            wake=xTaskGetTickCount();
+        }else waitForNextPeriod(wake,pdMS_TO_TICKS(1));
     }
 }
 void backgroundTask(void*){
diff --git a/src/RadioLink.cpp b/src/RadioLink.cpp
index 0e2ff1d..06cb5fe 100644
--- a/src/RadioLink.cpp
+++ b/src/RadioLink.cpp
@@ -24,7 +24,10 @@ namespace
     uint32_t previousPollUs=0, slotUs=0, turnedUs=0, sentUs=0;
     bool grant=false;
     Telemetry::Frame pending;
-    constexpr uint32_t LATEST_START_US=2350;
+    constexpr uint32_t LATEST_START_US=2450;
+    constexpr uint32_t REPLY_DELAY_US=590; // from detection of the marked RC
+    constexpr uint32_t CHECK_TX_US=1500;   // 32 bytes, CRC16, 250 kbps
+    uint32_t detectedUs=0;
     constexpr uint32_t TURN_MIN_US=140;
 
     void resumeListening(){
@@ -45,7 +48,9 @@ namespace
         }
         radio.clearStatusFlags();
         const uint32_t now=micros();
-        if(now-slotUs>LATEST_START_US || now-turnedUs<TURN_MIN_US){
+        if(now-slotUs>LATEST_START_US || now-turnedUs<TURN_MIN_US ||
+           now-detectedUs<REPLY_DELAY_US){
+            ++ackDiagnostics.lateStart;
             ++ackDiagnostics.downLate;
             resumeListening();
             return;
@@ -57,6 +62,10 @@ namespace
             return;
         }
         sentUs=micros();
+        const uint32_t turn=sentUs-detectedUs;
+        if(!ackDiagnostics.turnMinUs || turn<ackDiagnostics.turnMinUs)
+            ackDiagnostics.turnMinUs=turn;
+        ackDiagnostics.turnMaxUs=max(ackDiagnostics.turnMaxUs,turn);
         phase=Phase::Sending;
         ++ackDiagnostics.ackQueued;
         if(magic==RadioProtocol::UI_TELEMETRY_MAGIC){
@@ -319,7 +328,7 @@ bool RadioLink::begin(RadioState& state)
     radio.setPayloadSize(32);
     radio.openWritingPipe(RadioProtocol::DOWNLINK);
     radio.openReadingPipe(1,RadioProtocol::UPLINK);
-    // The Turn phase provides the settling interval across separate ticks.
+    // The Turn phase enforces settling before the CE pulse.
     radio.txDelay=1;
     resumeListening();
     Telemetry::begin(Telemetry::Profile::PositionWaitDebug);
@@ -336,6 +345,21 @@ bool RadioLink::begin(RadioState& state)
 }
 const RadioLink::Diagnostics& RadioLink::diagnostics(){return ackDiagnostics;}
 
+bool RadioLink::nextWake(uint32_t& delayUs)
+{
+    if(phase==Phase::Listen)return false;
+    const uint32_t now=micros();
+    if(phase==Phase::Turn){
+        const uint32_t age=now-detectedUs, settled=now-turnedUs;
+        delayUs=max(age<REPLY_DELAY_US?REPLY_DELAY_US-age:0U,
+                    settled<TURN_MIN_US?TURN_MIN_US-settled:0U);
+    }else{
+        const uint32_t age=now-sentUs;
+        delayUs=age<CHECK_TX_US?CHECK_TX_US-age:100U;
+    }
+    return true;
+}
+
 bool RadioLink::poll(AppMessages::RadioInput& input,bool blockConfig)
 {
     input.tuningCount=0;input.exchanges=0;
@@ -360,13 +384,17 @@ bool RadioLink::poll(AppMessages::RadioInput& input,bool blockConfig)
             if(grant){
                 ++ackDiagnostics.ackAttempts;
                 slotUs=previousPollUs;
+                detectedUs=nowUs;
                 if(!Telemetry::takePrepared(pending)){
                     // The radio owner can always provide live RC counters.
                     ++ackDiagnostics.downEmpty;
                     const uint32_t magic=RadioProtocol::RC_LINK_MAGIC;
                     memcpy(pending.data,&magic,sizeof(magic));
                 }
-                if(micros()-slotUs>2050U || radio.available())++ackDiagnostics.downLate;
+                if(micros()-slotUs>2050U || radio.available()){
+                    ++ackDiagnostics.lateGrant;
+                    ++ackDiagnostics.downLate;
+                }
                 else {
                     radio.stopListening();
                     turnedUs=micros();
```

# 3. Thống kê 7 file CSV trong `data/` (không in nguyên văn CSV thô)

## 3.1 Tổng quan schema 7 CSV

- Baseline: `RTOS-COM4-20261213-093740.csv` (125 cột)
- `RTOS-COM4-20261213-095326.csv`: 125 cột | +`[]` | -`[]`
- `RTOS-COM4-20261213-125626.csv`: 125 cột | +`[]` | -`[]`
- `RTOS-COM4-20261213-131345.csv`: 125 cột | +`[]` | -`[]`
- `RTOS-COM4-20261218-184524.csv`: 137 cột | +`['predictor_reject_reason', 'predictor_reject_age_us', 'predictor_reject_raw_delta_us', 'predictor_reject_replay_dt_us', 'predictor_reject_history_gap_us', 'predictor_latch_reason', 'predictor_latched', 'predictor_reject_armed', 'predictor_reject_at_us', 'predictor_last_good_age_us', 'cpu_background_percent', 'stack_background_words']` | -`[]`
- `RTOS-COM4-20261218-185232.csv`: 137 cột | +`['predictor_reject_reason', 'predictor_reject_age_us', 'predictor_reject_raw_delta_us', 'predictor_reject_replay_dt_us', 'predictor_reject_history_gap_us', 'predictor_latch_reason', 'predictor_latched', 'predictor_reject_armed', 'predictor_reject_at_us', 'predictor_last_good_age_us', 'cpu_background_percent', 'stack_background_words']` | -`[]`
- `RTOS-COM4-20261218-202617.csv`: 137 cột | +`['predictor_reject_reason', 'predictor_reject_age_us', 'predictor_reject_raw_delta_us', 'predictor_reject_replay_dt_us', 'predictor_reject_history_gap_us', 'predictor_latch_reason', 'predictor_latched', 'predictor_reject_armed', 'predictor_reject_at_us', 'predictor_last_good_age_us', 'cpu_background_percent', 'stack_background_words']` | -`[]`

- Các cột liên quan armed/motorUs/packet/DMA/lỗi có mặt trong bộ CSV:
  `late_cycles`, `imu_dropped_total`, `est_fault_mask`, `baro_read_fail_total`, `rc_packets_per_second`, `spi_timeouts_total`, `cpu_rate_percent`, `cpu_eskf_percent`, `cpu_radio_percent`, `cpu_uart_percent`, `cpu_i2c_percent`, `cpu_idle_percent`, `dshot_irq_percent`, `dshot_irq_hz`, `dshot_irq_max_us`, `motor_block_mask`, `armed`, `motor_m1_pb9_us`, `motor_m2_pb7_us`, `motor_m3_pb8_us`, `motor_m4_pb6_us`, `flight_phase`, `base_throttle_us`, `roll_correction_us`, `pitch_correction_us`, `yaw_correction_us`, `motor_m1_min_us`, `motor_m2_min_us`, `motor_m3_min_us`, `motor_m4_min_us`, `motor_m1_stop_events`, `motor_m2_stop_events`, `motor_m3_stop_events`, `motor_m4_stop_events`, `disarm_events`, `last_stop_mask`, `last_stop_age_ms`, `last_stop_phase`, `last_stop_base_us`, `last_stop_roll_us`, `last_stop_pitch_us`, `last_stop_yaw_us`, `dshot_m1_packet_hex`, `dshot_m2_packet_hex`, `dshot_m3_packet_hex`, `dshot_m4_packet_hex`, `pb9_buffer0_packet_hex`, `pb9_buffer1_packet_hex`, `dshot_timer_enabled`, `dshot_dma_enabled`, `dshot_dma_active_buffer`, `dshot_dma_remaining_words`, `dshot_dma_error_flags_hex`, `arm_switch_enabled`, `rf_rc_lost_total`, `rf_rc_gap_max_ms`, `predictor_rejected_reports`, `predictor_angle_error_mdeg`, `predictor_velocity_error_mmps`, `predictor_position_error_mm`, `parse_errors`, `predictor_reject_reason`, `predictor_reject_age_us`, `predictor_reject_raw_delta_us`, `predictor_reject_replay_dt_us`, `predictor_reject_history_gap_us`, `predictor_latch_reason`, `predictor_latched`, `predictor_reject_armed`, `predictor_reject_at_us`, `cpu_background_percent`

## 3.2 `RTOS-COM4-20261213-093740.csv`
- Kích thước file: `69853` bytes | Tổng số dòng dữ liệu: `66` | Số cột: `125`
- Phân bố `record_type`: `rtos`=66
- `received_at`: `2026-12-13T09:37:40.551000+07:00` -> `2026-12-13T09:38:13.123000+07:00` (elapsed=32.572s)
- Chu kỳ `received_at` (ms): min=499.0, med=501.0, p95=502.0, max=503.0
- `uptime_ms`: `190779` -> `223409` (delta=32630 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=502, med=502.0, p95=502, max=502
- `window_us`: n=66, min=500000, med=501890.5, max=502116, nz=66 | `dt_min_us`: min=1869 | `dt_max_us`: max=2132 | `work_max_us`: max=1007
- Phân bố `armed`: `0`=66
- Chuyển trạng thái `armed` (0 lần): không có

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | n=0 |
| `motor_m2_pb7_us` | 1000/1000/0 | n=0 |
| `motor_m3_pb8_us` | 1000/1000/0 | n=0 |
| `motor_m4_pb6_us` | 1000/1000/0 | n=0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=66, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=66, min=4593, med=5018.0, max=5444, nz=66 |
| `baro_read_fail_total` | n=66, min=7, med=9.0, max=9, nz=66 |
| `spi_timeouts_total` | n=66, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=66, min=0, med=2.0, max=2, nz=50 |
| `motor_block_mask` | n=66, min=14, med=14.0, max=14, nz=66 |
| `arm_switch_enabled` | n=66, min=0, med=0.0, max=0, nz=0 |
| `flight_phase` | n=66, min=0, med=0.0, max=0, nz=0 |
| `base_throttle_us` | n=66, min=1000, med=1000.0, max=1000, nz=66 |
| `roll_correction_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `pitch_correction_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `yaw_correction_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_min_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_min_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_min_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_min_us` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_stop_events` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_stop_events` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_stop_events` | n=66, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_stop_events` | n=66, min=0, med=0.0, max=0, nz=0 |
| `disarm_events` | n=66, min=0, med=0.0, max=0, nz=0 |
| `last_stop_mask` | n=66, min=0, med=0.0, max=0, nz=0 |
| `last_stop_age_ms` | n=66, min=0, med=0.0, max=0, nz=0 |
| `last_stop_phase` | n=66, min=0, med=0.0, max=0, nz=0 |
| `dshot_timer_enabled` | n=66, min=1, med=1.0, max=1, nz=66 |
| `dshot_dma_enabled` | n=66, min=1, med=1.0, max=1, nz=66 |
| `dshot_dma_active_buffer` | n=66, min=0, med=0.0, max=1, nz=27 |
| `dshot_dma_remaining_words` | n=66, min=8, med=81.0, max=150, nz=66 |
| `dshot_irq_percent` | n=66, min=48, med=48.0, max=48, nz=66 |
| `dshot_irq_hz` | n=66, min=7998, med=8000.0, max=8000, nz=66 |
| `dshot_irq_max_us` | n=66, min=61, med=61.0, max=61, nz=66 |
| `cpu_rate_percent` | n=66, min=42, med=42.0, max=43, nz=66 |
| `cpu_eskf_percent` | n=66, min=16, med=18.0, max=24, nz=66 |
| `cpu_radio_percent` | n=66, min=10, med=10.0, max=11, nz=66 |
| `cpu_uart_percent` | n=66, min=3, med=3.0, max=4, nz=66 |
| `cpu_i2c_percent` | n=66, min=19, med=20.0, max=20, nz=66 |
| `cpu_idle_percent` | n=66, min=1, med=7.5, max=10, nz=66 |
| `observed_cycles_per_us` | n=66, min=12, med=168.0, max=168, nz=66 |
| `rf_rc_lost_total` | n=66, min=1, med=1.0, max=1, nz=66 |
| `rf_rc_gap_max_ms` | n=66, min=68, med=68.0, max=68, nz=66 |
| `predictor_rejected_reports` | n=66, min=0, med=0.0, max=0, nz=0 |
- `dshot_dma_error_flags_hex`: {'0': 66}
- `est_fault_mask` unique: {'2': 50, '0': 16}

### Sự kiện `motorUs < 1050` khi `armed=1`: **0 dòng**

### Bất thường packet/motorUs/DMA khi `armed=0`: **0 dòng**

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **0 dòng**

## 3.3 `RTOS-COM4-20261213-095326.csv`
- Kích thước file: `78637` bytes | Tổng số dòng dữ liệu: `76` | Số cột: `125`
- Phân bố `record_type`: `rtos`=76
- `received_at`: `2026-12-13T09:53:26.865000+07:00` -> `2026-12-13T09:54:04.427000+07:00` (elapsed=37.562s)
- Chu kỳ `received_at` (ms): min=498.0, med=501.0, p95=503.0, max=505.0
- `uptime_ms`: `12771` -> `50361` (delta=37590 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=500, med=501.0, p95=502, max=503
- `window_us`: n=76, min=500000, med=500020.0, max=502074, nz=76 | `dt_min_us`: min=1872 | `dt_max_us`: max=2129 | `work_max_us`: max=1021
- Phân bố `armed`: `0`=76
- Chuyển trạng thái `armed` (0 lần): không có

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | n=0 |
| `motor_m2_pb7_us` | 1000/1000/0 | n=0 |
| `motor_m3_pb8_us` | 1000/1000/0 | n=0 |
| `motor_m4_pb6_us` | 1000/1000/0 | n=0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=76, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=76, min=80, med=729.0, max=1306, nz=76 |
| `baro_read_fail_total` | n=76, min=0, med=2.0, max=2, nz=74 |
| `spi_timeouts_total` | n=76, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=76, min=0, med=2.0, max=2, nz=54 |
| `motor_block_mask` | n=76, min=14, med=14.0, max=14, nz=76 |
| `arm_switch_enabled` | n=76, min=0, med=0.0, max=1, nz=9 |
| `flight_phase` | n=76, min=0, med=0.0, max=0, nz=0 |
| `base_throttle_us` | n=76, min=1000, med=1000.0, max=1000, nz=76 |
| `roll_correction_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `pitch_correction_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `yaw_correction_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_min_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_min_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_min_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_min_us` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_stop_events` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_stop_events` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_stop_events` | n=76, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_stop_events` | n=76, min=0, med=0.0, max=0, nz=0 |
| `disarm_events` | n=76, min=0, med=0.0, max=0, nz=0 |
| `last_stop_mask` | n=76, min=0, med=0.0, max=0, nz=0 |
| `last_stop_age_ms` | n=76, min=0, med=0.0, max=0, nz=0 |
| `last_stop_phase` | n=76, min=0, med=0.0, max=0, nz=0 |
| `dshot_timer_enabled` | n=76, min=1, med=1.0, max=1, nz=76 |
| `dshot_dma_enabled` | n=76, min=1, med=1.0, max=1, nz=76 |
| `dshot_dma_active_buffer` | n=76, min=0, med=0.0, max=1, nz=24 |
| `dshot_dma_remaining_words` | n=76, min=4, med=80.0, max=300, nz=76 |
| `dshot_irq_percent` | n=76, min=0, med=45.0, max=45, nz=75 |
| `dshot_irq_hz` | n=76, min=0, med=8000.0, max=8001, nz=75 |
| `dshot_irq_max_us` | n=76, min=57, med=57.0, max=57, nz=76 |
| `cpu_rate_percent` | n=76, min=0, med=40.0, max=40, nz=75 |
| `cpu_eskf_percent` | n=76, min=0, med=17.0, max=34, nz=75 |
| `cpu_radio_percent` | n=76, min=0, med=9.0, max=11, nz=75 |
| `cpu_uart_percent` | n=76, min=0, med=3.0, max=4, nz=75 |
| `cpu_i2c_percent` | n=76, min=0, med=18.0, max=20, nz=75 |
| `cpu_idle_percent` | n=76, min=0, med=14.0, max=21, nz=74 |
| `observed_cycles_per_us` | n=76, min=0, med=168.0, max=168, nz=75 |
| `rf_rc_lost_total` | n=76, min=0, med=0.0, max=0, nz=0 |
| `rf_rc_gap_max_ms` | n=76, min=60, med=64.0, max=76, nz=76 |
| `predictor_rejected_reports` | n=76, min=0, med=0.0, max=0, nz=0 |
- `dshot_dma_error_flags_hex`: {'0': 76}
- `est_fault_mask` unique: {'2': 54, '0': 22}

### Sự kiện `motorUs < 1050` khi `armed=1`: **0 dòng**

### Bất thường packet/motorUs/DMA khi `armed=0`: **0 dòng**

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **0 dòng**

## 3.4 `RTOS-COM4-20261213-125626.csv`
- Kích thước file: `120450` bytes | Tổng số dòng dữ liệu: `113` | Số cột: `125`
- Phân bố `record_type`: `rtos`=112, `partial`=1
- `received_at`: `2026-12-13T12:56:26.204000+07:00` -> `2026-12-13T12:57:22.157000+07:00` (elapsed=55.953s)
- Chu kỳ `received_at` (ms): min=464.0, med=499.5, p95=502.0, max=535.0
- `uptime_ms`: `13008` -> `69027` (delta=56019 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=499, med=500.0, p95=501, max=504
- `window_us`: n=113, min=500000, med=500020.0, max=502074, nz=113 | `dt_min_us`: min=1928 | `dt_max_us`: max=2072 | `work_max_us`: max=642
- Phân bố `armed`: `0`=73, `1`=40
- Chuyển trạng thái `armed` (4 lần): row 50 (line 50, 2026-12-13T12:56:50.686+07:00, up=37516ms): 0->1; row 54 (line 54, 2026-12-13T12:56:52.683+07:00, up=39515ms): 1->0; row 59 (line 59, 2026-12-13T12:56:55.179+07:00, up=42015ms): 0->1; row 95 (line 95, 2026-12-13T12:57:13.171+07:00, up=60024ms): 1->0

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | 1120/1152/1324/0 |
| `motor_m2_pb7_us` | 1000/1000/0 | 1120/1350/1489/0 |
| `motor_m3_pb8_us` | 1000/1000/0 | 1000/1120/1337/3 |
| `motor_m4_pb6_us` | 1000/1000/0 | 1120/1274/1436/0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=113, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=113, min=0, med=0.0, max=0, nz=0 |
| `baro_read_fail_total` | n=113, min=0, med=0.0, max=0, nz=0 |
| `spi_timeouts_total` | n=113, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=113, min=0, med=0.0, max=0, nz=0 |
| `motor_block_mask` | n=113, min=0, med=0.0, max=0, nz=0 |
| `arm_switch_enabled` | n=112, min=0, med=1.0, max=1, nz=57 |
| `flight_phase` | n=113, min=0, med=0.0, max=1, nz=40 |
| `base_throttle_us` | n=112, min=1000, med=1000.0, max=1380, nz=112 |
| `roll_correction_us` | n=112, min=-54, med=0.0, max=0, nz=27 |
| `pitch_correction_us` | n=112, min=-114, med=0.0, max=0, nz=28 |
| `yaw_correction_us` | n=112, min=-20, med=0.0, max=9, nz=24 |
| `motor_m1_min_us` | n=112, min=0, med=1000.0, max=1120, nz=63 |
| `motor_m2_min_us` | n=112, min=0, med=1120.0, max=1120, nz=63 |
| `motor_m3_min_us` | n=112, min=0, med=1000.0, max=1120, nz=63 |
| `motor_m4_min_us` | n=112, min=0, med=1120.0, max=1120, nz=63 |
| `motor_m1_stop_events` | n=112, min=0, med=0.0, max=14, nz=50 |
| `motor_m2_stop_events` | n=112, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_stop_events` | n=112, min=0, med=0.0, max=50, nz=51 |
| `motor_m4_stop_events` | n=112, min=0, med=0.0, max=0, nz=0 |
| `disarm_events` | n=112, min=0, med=1.0, max=2, nz=59 |
| `last_stop_mask` | n=112, min=0, med=0.0, max=5, nz=51 |
| `last_stop_age_ms` | n=112, min=0, med=0.0, max=9921, nz=51 |
| `last_stop_phase` | n=112, min=0, med=0.0, max=1, nz=51 |
| `dshot_timer_enabled` | n=112, min=1, med=1.0, max=1, nz=112 |
| `dshot_dma_enabled` | n=112, min=1, med=1.0, max=1, nz=112 |
| `dshot_dma_active_buffer` | n=112, min=0, med=1.0, max=1, nz=60 |
| `dshot_dma_remaining_words` | n=112, min=6, med=157.5, max=300, nz=112 |
| `dshot_irq_percent` | n=113, min=0, med=4.0, max=4, nz=112 |
| `dshot_irq_hz` | n=113, min=0, med=8000.0, max=8001, nz=112 |
| `dshot_irq_max_us` | n=113, min=6, med=6.0, max=6, nz=113 |
| `cpu_rate_percent` | n=113, min=0, med=28.0, max=28, nz=112 |
| `cpu_eskf_percent` | n=113, min=0, med=32.0, max=34, nz=112 |
| `cpu_radio_percent` | n=113, min=0, med=6.0, max=6, nz=112 |
| `cpu_uart_percent` | n=113, min=0, med=2.0, max=2, nz=112 |
| `cpu_i2c_percent` | n=113, min=0, med=11.0, max=12, nz=112 |
| `cpu_idle_percent` | n=113, min=0, med=22.0, max=23, nz=112 |
| `observed_cycles_per_us` | n=113, min=0, med=168.0, max=168, nz=112 |
| `rf_rc_lost_total` | n=112, min=0, med=0.0, max=0, nz=0 |
| `rf_rc_gap_max_ms` | n=112, min=60, med=72.0, max=72, nz=112 |
| `predictor_rejected_reports` | n=112, min=0, med=0.0, max=0, nz=0 |
| `parse_errors` | non_numeric_cnt=1, unique={'serial capture ended before newline': 1} |
- `dshot_dma_error_flags_hex`: {'0': 112, '': 1}

### Sự kiện `motorUs < 1050` khi `armed=1`: **3 dòng**

| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | baseUs | mixUs (r/p/y) | minUs | stopEvt | disarmEvt | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | irq (%/Hz/max) | cpu (r/e/ra/u/i/id/bg) | sw | blk |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 62 | 62 | 2026-12-13T12:56:56.678+07:00 | 43516 | 1 | 1120/1191/1000/1188 | 1121 | -3/-68/1 | 1120/1120/1000/1120 | 0/0/1/0 | 1 | 23EF/3560/0000/35AC | 23EF/23EF | 1/1/0/216/0 | 4/8001/6 | 28/31/5/2/11/22/ | 1 | 0 |
| 73 | 73 | 2026-12-13T12:57:02.179+07:00 | 49020 | 1 | 1122/1325/1000/1244 | 1180 | -43/-104/2 | 1000/1120/1000/1120 | 10/0/23/0 | 1 | 2460/586B/0000/4224 | 2460/2460 | 1/1/0/270/0 | 4/8000/6 | 28/31/6/2/11/22/ | 1 | 0 |
| 92 | 92 | 2026-12-13T12:57:11.673+07:00 | 58523 | 1 | 1127/1318/1000/1229 | 1175 | -47/-98/2 | 1000/1120/1000/1120 | 14/0/49/0 | 1 | 25AD/5566/0000/3F2E | 25AD/25AD | 1/1/0/22/0 | 4/7999/6 | 28/31/6/2/11/22/ | 1 | 0 |

### Bất thường packet/motorUs/DMA khi `armed=0`: **3 dòng**

| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | lý do |
|---|---|---|---|---|---|---|---|---|---|
| 54 | 54 | 2026-12-13T12:56:52.683+07:00 | 39515 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/229/0 | `disarmEvt_chg=0->1(prevArmed=1)` |
| 95 | 95 | 2026-12-13T12:57:13.171+07:00 | 60024 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/137/0 | `disarmEvt_chg=1->2(prevArmed=1)` |
| 113 | 113 | 2026-12-13T12:57:22.157+07:00 | 69027 | 0 | 1000/1000/1000/1000 | /// | / | //// | `dshot_m1_packet_hex=; dshot_m2_packet_hex=; dshot_m3_packet_hex=; dshot_m4_packet_hex=; pb9_buffer0_packet_hex=; pb9_buffer1_packet_hex=; timer_en=; dma_en=; stopEvt_chg=(14, 0, 50, 0)->(None, None, None, None); disarmEvt_chg=2->None(prevArmed=0)` |

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **3 dòng**

| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | ghi nhận |
|---|---|---|---|---|---|---|---|---|---|
| 62 | 62 | 2026-12-13T12:56:56.678+07:00 | 43516 | 1 | 1120/1191/1000/1188 | 23EF/3560/0000/35AC | 23EF/23EF | 1/1/0/216/0 | `dshot_m3_packet_hex=0000` |
| 73 | 73 | 2026-12-13T12:57:02.179+07:00 | 49020 | 1 | 1122/1325/1000/1244 | 2460/586B/0000/4224 | 2460/2460 | 1/1/0/270/0 | `dshot_m3_packet_hex=0000` |
| 92 | 92 | 2026-12-13T12:57:11.673+07:00 | 58523 | 1 | 1127/1318/1000/1229 | 25AD/5566/0000/3F2E | 25AD/25AD | 1/1/0/22/0 | `dshot_m3_packet_hex=0000` |

### Thay đổi `last_stop_*` khác 0: **14 lần**
- row 62 (2026-12-13T12:56:56.678+07:00, up=43516ms, age=2ms): mask=4, phase=1, base=1121, r/p/y=-3/-68/1
- row 63 (2026-12-13T12:56:57.178+07:00, up=44016ms, age=24ms): mask=5, phase=1, base=1160, r/p/y=-5/-118/2
- row 64 (2026-12-13T12:56:57.677+07:00, up=44515ms, age=461ms): mask=4, phase=1, base=1123, r/p/y=1/-70/3
- row 65 (2026-12-13T12:56:58.177+07:00, up=45016ms, age=16ms): mask=4, phase=1, base=1184, r/p/y=0/-116/20
- row 66 (2026-12-13T12:56:58.681+07:00, up=45520ms, age=488ms): mask=4, phase=1, base=1190, r/p/y=-5/-118/20
- row 69 (2026-12-13T12:57:00.179+07:00, up=47020ms, age=216ms): mask=4, phase=1, base=1127, r/p/y=-6/-71/4
- row 70 (2026-12-13T12:57:00.679+07:00, up=47520ms, age=92ms): mask=4, phase=1, base=1172, r/p/y=-7/-112/4
- row 73 (2026-12-13T12:57:02.179+07:00, up=49020ms, age=340ms): mask=4, phase=1, base=1200, r/p/y=-35/-107/8
- row 74 (2026-12-13T12:57:02.678+07:00, up=49519ms, age=61ms): mask=4, phase=1, base=1214, r/p/y=-58/-99/6
- row 78 (2026-12-13T12:57:04.676+07:00, up=51520ms, age=310ms): mask=4, phase=1, base=1210, r/p/y=-52/-99/10
- row 82 (2026-12-13T12:57:06.674+07:00, up=53520ms, age=178ms): mask=5, phase=1, base=1121, r/p/y=-8/-77/-5
- row 84 (2026-12-13T12:57:07.673+07:00, up=54520ms, age=356ms): mask=4, phase=1, base=1173, r/p/y=-3/-108/13
- row 92 (2026-12-13T12:57:11.673+07:00, up=58523ms, age=37ms): mask=4, phase=1, base=1197, r/p/y=-51/-93/3
- row 93 (2026-12-13T12:57:12.173+07:00, up=59024ms, age=418ms): mask=4, phase=1, base=1125, r/p/y=-3/-69/4

## 3.5 `RTOS-COM4-20261213-131345.csv`
- Kích thước file: `136583` bytes | Tổng số dòng dữ liệu: `131` | Số cột: `125`
- Phân bố `record_type`: `rtos`=131
- `received_at`: `2026-12-13T13:13:45.874000+07:00` -> `2026-12-13T13:14:50.779000+07:00` (elapsed=64.905s)
- Chu kỳ `received_at` (ms): min=497.0, med=499.0, p95=501.0, max=504.0
- `uptime_ms`: `24407` -> `89423` (delta=65016 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=499, med=500.0, p95=501, max=504
- `window_us`: n=131, min=500000, med=500119.0, max=502063, nz=131 | `dt_min_us`: min=1926 | `dt_max_us`: max=2074 | `work_max_us`: max=660
- Phân bố `armed`: `0`=131
- Chuyển trạng thái `armed` (0 lần): không có

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | n=0 |
| `motor_m2_pb7_us` | 1000/1000/0 | n=0 |
| `motor_m3_pb8_us` | 1000/1000/0 | n=0 |
| `motor_m4_pb6_us` | 1000/1000/0 | n=0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=131, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=131, min=0, med=0.0, max=0, nz=0 |
| `baro_read_fail_total` | n=131, min=0, med=0.0, max=0, nz=0 |
| `spi_timeouts_total` | n=131, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_block_mask` | n=131, min=0, med=0.0, max=12, nz=2 |
| `arm_switch_enabled` | n=131, min=0, med=0.0, max=0, nz=0 |
| `flight_phase` | n=131, min=0, med=0.0, max=0, nz=0 |
| `base_throttle_us` | n=131, min=1000, med=1000.0, max=1000, nz=131 |
| `roll_correction_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `pitch_correction_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `yaw_correction_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_min_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_min_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_min_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_min_us` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_stop_events` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_stop_events` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_stop_events` | n=131, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_stop_events` | n=131, min=0, med=0.0, max=0, nz=0 |
| `disarm_events` | n=131, min=0, med=0.0, max=0, nz=0 |
| `last_stop_mask` | n=131, min=0, med=0.0, max=0, nz=0 |
| `last_stop_age_ms` | n=131, min=0, med=0.0, max=0, nz=0 |
| `last_stop_phase` | n=131, min=0, med=0.0, max=0, nz=0 |
| `dshot_timer_enabled` | n=131, min=1, med=1.0, max=1, nz=131 |
| `dshot_dma_enabled` | n=131, min=1, med=1.0, max=1, nz=131 |
| `dshot_dma_active_buffer` | n=131, min=0, med=0.0, max=1, nz=48 |
| `dshot_dma_remaining_words` | n=131, min=3, med=84.0, max=281, nz=131 |
| `dshot_irq_percent` | n=131, min=0, med=5.0, max=5, nz=130 |
| `dshot_irq_hz` | n=131, min=0, med=8000.0, max=8001, nz=130 |
| `dshot_irq_max_us` | n=131, min=6, med=6.0, max=6, nz=131 |
| `cpu_rate_percent` | n=131, min=0, med=28.0, max=28, nz=130 |
| `cpu_eskf_percent` | n=131, min=0, med=32.0, max=33, nz=130 |
| `cpu_radio_percent` | n=131, min=0, med=6.0, max=7, nz=130 |
| `cpu_uart_percent` | n=131, min=0, med=2.0, max=2, nz=130 |
| `cpu_i2c_percent` | n=131, min=0, med=11.0, max=12, nz=130 |
| `cpu_idle_percent` | n=131, min=0, med=21.0, max=23, nz=130 |
| `observed_cycles_per_us` | n=131, min=0, med=168.0, max=168, nz=130 |
| `rf_rc_lost_total` | n=131, min=0, med=0.0, max=0, nz=0 |
| `rf_rc_gap_max_ms` | n=131, min=68, med=68.0, max=68, nz=131 |
| `predictor_rejected_reports` | n=131, min=0, med=2.0, max=2, nz=84 |
- `dshot_dma_error_flags_hex`: {'0': 131}

### Sự kiện `motorUs < 1050` khi `armed=1`: **0 dòng**

### Bất thường packet/motorUs/DMA khi `armed=0`: **0 dòng**

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **0 dòng**

## 3.6 `RTOS-COM4-20261218-184524.csv`
- Kích thước file: `92604` bytes | Tổng số dòng dữ liệu: `73` | Số cột: `137`
- Phân bố `record_type`: `rtos`=73
- `received_at`: `2026-12-18T18:45:24.482000+07:00` -> `2026-12-18T18:46:00.536000+07:00` (elapsed=36.054s)
- Chu kỳ `received_at` (ms): min=482.0, med=501.0, p95=512.0, max=517.0
- `uptime_ms`: `1323273` -> `1359389` (delta=36116 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=494, med=502.0, p95=506, max=508
- `window_us`: n=73, min=500000, med=500057.0, max=502067, nz=73 | `dt_min_us`: min=1926 | `dt_max_us`: max=2074 | `work_max_us`: max=649
- Phân bố `armed`: `0`=36, `1`=37
- Chuyển trạng thái `armed` (2 lần): row 24 (line 24, 2026-12-18T18:45:35.990+07:00, up=1334811ms): 0->1; row 61 (line 61, 2026-12-18T18:45:54.527+07:00, up=1353369ms): 1->0

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | 1120/1135/1261/0 |
| `motor_m2_pb7_us` | 1000/1000/0 | 1120/1121/1214/0 |
| `motor_m3_pb8_us` | 1000/1000/0 | 1120/1123/1269/0 |
| `motor_m4_pb6_us` | 1000/1000/0 | 1120/1120/1184/0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=73, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=73, min=0, med=0.0, max=0, nz=0 |
| `baro_read_fail_total` | n=73, min=0, med=0.0, max=0, nz=0 |
| `spi_timeouts_total` | n=73, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=73, min=0, med=0.0, max=0, nz=0 |
| `motor_block_mask` | n=73, min=0, med=0.0, max=0, nz=0 |
| `arm_switch_enabled` | n=73, min=0, med=1.0, max=1, nz=52 |
| `flight_phase` | n=73, min=0, med=1.0, max=1, nz=37 |
| `base_throttle_us` | n=73, min=1000, med=1100.0, max=1228, nz=73 |
| `roll_correction_us` | n=73, min=-10, med=0.0, max=3, nz=14 |
| `pitch_correction_us` | n=73, min=0, med=0.0, max=44, nz=18 |
| `yaw_correction_us` | n=73, min=-13, med=0.0, max=12, nz=19 |
| `motor_m1_min_us` | n=73, min=1120, med=1120.0, max=1120, nz=73 |
| `motor_m2_min_us` | n=73, min=1000, med=1000.0, max=1120, nz=73 |
| `motor_m3_min_us` | n=73, min=1120, med=1120.0, max=1120, nz=73 |
| `motor_m4_min_us` | n=73, min=1120, med=1120.0, max=1120, nz=73 |
| `motor_m1_stop_events` | n=73, min=1, med=1.0, max=1, nz=73 |
| `motor_m2_stop_events` | n=73, min=1, med=2.0, max=2, nz=73 |
| `motor_m3_stop_events` | n=73, min=1, med=1.0, max=1, nz=73 |
| `motor_m4_stop_events` | n=73, min=3, med=3.0, max=3, nz=73 |
| `disarm_events` | n=73, min=5, med=5.0, max=6, nz=73 |
| `last_stop_mask` | n=73, min=2, med=2.0, max=8, nz=73 |
| `last_stop_age_ms` | n=73, min=213, med=18275.0, max=937926, nz=73 |
| `last_stop_phase` | n=73, min=1, med=1.0, max=1, nz=73 |
| `dshot_timer_enabled` | n=73, min=1, med=1.0, max=1, nz=73 |
| `dshot_dma_enabled` | n=73, min=1, med=1.0, max=1, nz=73 |
| `dshot_dma_active_buffer` | n=73, min=0, med=1.0, max=1, nz=40 |
| `dshot_dma_remaining_words` | n=73, min=1, med=140.0, max=300, nz=73 |
| `dshot_irq_percent` | n=73, min=0, med=5.0, max=5, nz=72 |
| `dshot_irq_hz` | n=73, min=0, med=8000.0, max=8001, nz=72 |
| `dshot_irq_max_us` | n=73, min=6, med=6.0, max=6, nz=73 |
| `cpu_rate_percent` | n=73, min=0, med=28.0, max=29, nz=72 |
| `cpu_eskf_percent` | n=73, min=0, med=31.0, max=33, nz=72 |
| `cpu_radio_percent` | n=73, min=0, med=6.0, max=6, nz=72 |
| `cpu_uart_percent` | n=73, min=0, med=2.0, max=2, nz=72 |
| `cpu_i2c_percent` | n=73, min=0, med=11.0, max=12, nz=72 |
| `cpu_idle_percent` | n=73, min=0, med=18.0, max=19, nz=72 |
| `cpu_background_percent` | n=73, min=0, med=4.0, max=4, nz=72 |
| `observed_cycles_per_us` | n=73, min=0, med=168.0, max=168, nz=72 |
| `rf_rc_lost_total` | n=73, min=784, med=784.0, max=785, nz=73 |
| `rf_rc_gap_max_ms` | n=73, min=108332, med=108332.0, max=108332, nz=73 |
| `predictor_reject_reason` | n=73, min=0, med=0.0, max=0, nz=0 |
| `predictor_latched` | n=73, min=0, med=0.0, max=0, nz=0 |
| `predictor_rejected_reports` | n=73, min=0, med=0.0, max=0, nz=0 |
- `dshot_dma_error_flags_hex`: {'0': 73}
- Các trường số tách từ `raw_line` (không in raw): `pollMaxUs`: n=73, min=4156, med=4156.0, max=4156, nz=73; `rxFull`: n=73, min=0, med=0.0, max=0, nz=0; `staleDrain`: n=73, min=0, med=0.0, max=0, nz=0; `ackReject`: n=73, min=0, med=0.0, max=0, nz=0

### Sự kiện `motorUs < 1050` khi `armed=1`: **0 dòng**

### Bất thường packet/motorUs/DMA khi `armed=0`: **1 dòng**

| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | lý do |
|---|---|---|---|---|---|---|---|---|---|
| 61 | 61 | 2026-12-18T18:45:54.527+07:00 | 1353369 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/97/0 | `disarmEvt_chg=5->6(prevArmed=1)` |

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **0 dòng**

### Thay đổi `last_stop_*` khác 0: **2 lần**
- row 1 (2026-12-18T18:45:24.482+07:00, up=1323273ms, age=921371ms): mask=8, phase=1, base=1157, r/p/y=-57/54/2
- row 35 (2026-12-18T18:45:41.510+07:00, up=1340333ms, age=213ms): mask=2, phase=1, base=1120, r/p/y=-12/40/62

## 3.7 `RTOS-COM4-20261218-185232.csv`
- Kích thước file: `56718` bytes | Tổng số dòng dữ liệu: `47` | Số cột: `137`
- Phân bố `record_type`: `rtos`=47
- `received_at`: `2026-12-18T18:52:32.301000+07:00` -> `2026-12-18T18:52:55.328000+07:00` (elapsed=23.027s)
- Chu kỳ `received_at` (ms): min=480.0, med=500.5, p95=513.0, max=517.0
- `uptime_ms`: `25164` -> `48220` (delta=23056 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=486, med=501.5, p95=507, max=512
- `window_us`: n=47, min=500000, med=500017.0, max=502034, nz=47 | `dt_min_us`: min=1924 | `dt_max_us`: max=2077 | `work_max_us`: max=623
- Phân bố `armed`: `0`=25, `1`=22
- Chuyển trạng thái `armed` (4 lần): row 10 (line 10, 2026-12-18T18:52:36.805+07:00, up=29676ms): 0->1; row 22 (line 22, 2026-12-18T18:52:42.816+07:00, up=35692ms): 1->0; row 30 (line 30, 2026-12-18T18:52:46.816+07:00, up=39696ms): 0->1; row 40 (line 40, 2026-12-18T18:52:51.817+07:00, up=44705ms): 1->0

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | 1120/1120/1120/0 |
| `motor_m2_pb7_us` | 1000/1000/0 | 1120/1120/1120/0 |
| `motor_m3_pb8_us` | 1000/1000/0 | 1120/1120/1120/0 |
| `motor_m4_pb6_us` | 1000/1000/0 | 1120/1120/1120/0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=47, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=47, min=0, med=0.0, max=0, nz=0 |
| `baro_read_fail_total` | n=47, min=0, med=0.0, max=0, nz=0 |
| `spi_timeouts_total` | n=47, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=47, min=0, med=0.0, max=0, nz=0 |
| `motor_block_mask` | n=47, min=0, med=0.0, max=0, nz=0 |
| `arm_switch_enabled` | n=47, min=0, med=1.0, max=1, nz=41 |
| `flight_phase` | n=47, min=0, med=0.0, max=1, nz=22 |
| `base_throttle_us` | n=47, min=1000, med=1000.0, max=1100, nz=47 |
| `roll_correction_us` | n=47, min=0, med=0.0, max=0, nz=0 |
| `pitch_correction_us` | n=47, min=0, med=0.0, max=0, nz=0 |
| `yaw_correction_us` | n=47, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_min_us` | n=47, min=0, med=1120.0, max=1120, nz=38 |
| `motor_m2_min_us` | n=47, min=0, med=1120.0, max=1120, nz=38 |
| `motor_m3_min_us` | n=47, min=0, med=1120.0, max=1120, nz=38 |
| `motor_m4_min_us` | n=47, min=0, med=1120.0, max=1120, nz=38 |
| `motor_m1_stop_events` | n=47, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_stop_events` | n=47, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_stop_events` | n=47, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_stop_events` | n=47, min=0, med=0.0, max=0, nz=0 |
| `disarm_events` | n=47, min=0, med=1.0, max=2, nz=26 |
| `last_stop_mask` | n=47, min=0, med=0.0, max=0, nz=0 |
| `last_stop_age_ms` | n=47, min=0, med=0.0, max=0, nz=0 |
| `last_stop_phase` | n=47, min=0, med=0.0, max=0, nz=0 |
| `dshot_timer_enabled` | n=47, min=1, med=1.0, max=1, nz=47 |
| `dshot_dma_enabled` | n=47, min=1, med=1.0, max=1, nz=47 |
| `dshot_dma_active_buffer` | n=47, min=0, med=1.0, max=1, nz=25 |
| `dshot_dma_remaining_words` | n=47, min=4, med=123.0, max=282, nz=47 |
| `dshot_irq_percent` | n=47, min=0, med=5.0, max=5, nz=46 |
| `dshot_irq_hz` | n=47, min=0, med=8000.0, max=8001, nz=46 |
| `dshot_irq_max_us` | n=47, min=6, med=6.0, max=6, nz=47 |
| `cpu_rate_percent` | n=47, min=0, med=28.0, max=29, nz=46 |
| `cpu_eskf_percent` | n=47, min=0, med=32.0, max=33, nz=46 |
| `cpu_radio_percent` | n=47, min=0, med=6.0, max=6, nz=46 |
| `cpu_uart_percent` | n=47, min=0, med=2.0, max=2, nz=46 |
| `cpu_i2c_percent` | n=47, min=0, med=11.0, max=12, nz=46 |
| `cpu_idle_percent` | n=47, min=0, med=17.0, max=19, nz=46 |
| `cpu_background_percent` | n=47, min=0, med=4.0, max=4, nz=46 |
| `observed_cycles_per_us` | n=47, min=0, med=168.0, max=168, nz=46 |
| `rf_rc_lost_total` | n=47, min=0, med=0.0, max=1, nz=18 |
| `rf_rc_gap_max_ms` | n=47, min=12, med=12.0, max=12, nz=47 |
| `predictor_reject_reason` | n=47, min=0, med=0.0, max=0, nz=0 |
| `predictor_latched` | n=47, min=0, med=0.0, max=0, nz=0 |
| `predictor_rejected_reports` | n=47, min=0, med=0.0, max=0, nz=0 |
- `dshot_dma_error_flags_hex`: {'0': 47}
- Các trường số tách từ `raw_line` (không in raw): `pollMaxUs`: n=47, min=4064, med=4064.0, max=4067, nz=47; `rxFull`: n=47, min=0, med=0.0, max=0, nz=0; `staleDrain`: n=47, min=0, med=0.0, max=0, nz=0; `ackReject`: n=47, min=0, med=0.0, max=0, nz=0

### Sự kiện `motorUs < 1050` khi `armed=1`: **0 dòng**

### Bất thường packet/motorUs/DMA khi `armed=0`: **2 dòng**

| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | lý do |
|---|---|---|---|---|---|---|---|---|---|
| 22 | 22 | 2026-12-18T18:52:42.816+07:00 | 35692 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/0/20/0 | `disarmEvt_chg=0->1(prevArmed=1)` |
| 40 | 40 | 2026-12-18T18:52:51.817+07:00 | 44705 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/0/38/0 | `disarmEvt_chg=1->2(prevArmed=1)` |

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **0 dòng**

## 3.8 `RTOS-COM4-20261218-202617.csv`
- Kích thước file: `185536` bytes | Tổng số dòng dữ liệu: `154` | Số cột: `137`
- Phân bố `record_type`: `rtos`=154
- `received_at`: `2026-12-18T20:26:17.978000+07:00` -> `2026-12-18T20:27:34.605000+07:00` (elapsed=76.627s)
- Chu kỳ `received_at` (ms): min=473.0, med=501.0, p95=516.0, max=523.0
- `uptime_ms`: `305076` -> `381834` (delta=76758 ms, reset/negative_deltas=0)
- Chu kỳ `uptime_ms` (ms): min=484, med=502.0, p95=508, max=514
- `window_us`: n=154, min=500000, med=500068.0, max=502043, nz=154 | `dt_min_us`: min=1910 | `dt_max_us`: max=2090 | `work_max_us`: max=658
- Phân bố `armed`: `0`=132, `1`=22
- Chuyển trạng thái `armed` (12 lần): row 9 (line 9, 2026-12-18T20:26:21.980+07:00, up=309088ms): 0->1; row 11 (line 11, 2026-12-18T20:26:22.976+07:00, up=310086ms): 1->0; row 19 (line 19, 2026-12-18T20:26:26.990+07:00, up=314096ms): 0->1; row 23 (line 23, 2026-12-18T20:26:28.990+07:00, up=316102ms): 1->0; row 38 (line 38, 2026-12-18T20:26:36.490+07:00, up=323614ms): 0->1; row 41 (line 41, 2026-12-18T20:26:37.979+07:00, up=325116ms): 1->0; row 50 (line 50, 2026-12-18T20:26:42.490+07:00, up=329632ms): 0->1; row 55 (line 55, 2026-12-18T20:26:45.008+07:00, up=332150ms): 1->0; row 106 (line 106, 2026-12-18T20:27:10.565+07:00, up=357752ms): 0->1; row 110 (line 110, 2026-12-18T20:27:12.562+07:00, up=359756ms): 1->0; row 114 (line 114, 2026-12-18T20:27:14.582+07:00, up=361762ms): 0->1; row 118 (line 118, 2026-12-18T20:27:16.561+07:00, up=363761ms): 1->0

| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |
|---|---|---|
| `motor_m1_pb9_us` | 1000/1000/0 | 1120/1120/1120/0 |
| `motor_m2_pb7_us` | 1000/1000/0 | 1120/1120/1120/0 |
| `motor_m3_pb8_us` | 1000/1000/0 | 1120/1120/1120/0 |
| `motor_m4_pb6_us` | 1000/1000/0 | 1120/1120/1120/0 |

| Cột | Tóm tắt (min/med/max/nz) |
|---|---|
| `late_cycles` | n=154, min=0, med=0.0, max=0, nz=0 |
| `imu_dropped_total` | n=154, min=0, med=0.0, max=0, nz=0 |
| `baro_read_fail_total` | n=154, min=0, med=0.0, max=0, nz=0 |
| `spi_timeouts_total` | n=154, min=0, med=0.0, max=0, nz=0 |
| `est_fault_mask` | n=154, min=0, med=0.0, max=0, nz=0 |
| `motor_block_mask` | n=154, min=0, med=0.0, max=0, nz=0 |
| `arm_switch_enabled` | n=154, min=1, med=1.0, max=1, nz=154 |
| `flight_phase` | n=154, min=0, med=0.0, max=1, nz=22 |
| `base_throttle_us` | n=154, min=1000, med=1000.0, max=1100, nz=154 |
| `roll_correction_us` | n=154, min=0, med=0.0, max=0, nz=0 |
| `pitch_correction_us` | n=154, min=0, med=0.0, max=0, nz=0 |
| `yaw_correction_us` | n=154, min=0, med=0.0, max=0, nz=0 |
| `motor_m1_min_us` | n=154, min=1120, med=1120.0, max=1120, nz=154 |
| `motor_m2_min_us` | n=154, min=1120, med=1120.0, max=1120, nz=154 |
| `motor_m3_min_us` | n=154, min=1120, med=1120.0, max=1120, nz=154 |
| `motor_m4_min_us` | n=154, min=1120, med=1120.0, max=1120, nz=154 |
| `motor_m1_stop_events` | n=154, min=0, med=0.0, max=0, nz=0 |
| `motor_m2_stop_events` | n=154, min=0, med=0.0, max=0, nz=0 |
| `motor_m3_stop_events` | n=154, min=0, med=0.0, max=0, nz=0 |
| `motor_m4_stop_events` | n=154, min=0, med=0.0, max=0, nz=0 |
| `disarm_events` | n=154, min=4, med=8.0, max=10, nz=154 |
| `last_stop_mask` | n=154, min=0, med=0.0, max=0, nz=0 |
| `last_stop_age_ms` | n=154, min=0, med=0.0, max=0, nz=0 |
| `last_stop_phase` | n=154, min=0, med=0.0, max=0, nz=0 |
| `dshot_timer_enabled` | n=154, min=1, med=1.0, max=1, nz=154 |
| `dshot_dma_enabled` | n=154, min=1, med=1.0, max=1, nz=154 |
| `dshot_dma_active_buffer` | n=154, min=0, med=1.0, max=1, nz=79 |
| `dshot_dma_remaining_words` | n=154, min=1, med=125.0, max=300, nz=154 |
| `dshot_irq_percent` | n=154, min=5, med=5.0, max=5, nz=154 |
| `dshot_irq_hz` | n=154, min=7998, med=7999.5, max=8001, nz=154 |
| `dshot_irq_max_us` | n=154, min=6, med=6.0, max=6, nz=154 |
| `cpu_rate_percent` | n=154, min=28, med=29.0, max=30, nz=154 |
| `cpu_eskf_percent` | n=154, min=30, med=34.0, max=34, nz=154 |
| `cpu_radio_percent` | n=154, min=5, med=6.0, max=6, nz=154 |
| `cpu_uart_percent` | n=154, min=2, med=2.0, max=2, nz=154 |
| `cpu_i2c_percent` | n=154, min=10, med=11.0, max=12, nz=154 |
| `cpu_idle_percent` | n=154, min=14, med=15.0, max=18, nz=154 |
| `cpu_background_percent` | n=154, min=3, med=4.0, max=4, nz=154 |
| `observed_cycles_per_us` | n=154, min=17, med=168.0, max=168, nz=154 |
| `rf_rc_lost_total` | n=154, min=224, med=224.0, max=266, nz=154 |
| `rf_rc_gap_max_ms` | n=154, min=16, med=16.0, max=44, nz=154 |
| `predictor_reject_reason` | n=154, min=0, med=0.0, max=0, nz=0 |
| `predictor_latched` | n=154, min=0, med=0.0, max=0, nz=0 |
| `predictor_rejected_reports` | n=154, min=0, med=0.0, max=0, nz=0 |
- `dshot_dma_error_flags_hex`: {'0': 154}
- Các trường số tách từ `raw_line` (không in raw): `pollMaxUs`: n=154, min=4156, med=4172.0, max=4172, nz=154; `rxFull`: n=154, min=0, med=0.0, max=0, nz=0; `staleDrain`: n=154, min=0, med=0.0, max=0, nz=0; `ackReject`: n=154, min=0, med=0.0, max=0, nz=0

### Sự kiện `motorUs < 1050` khi `armed=1`: **0 dòng**

### Bất thường packet/motorUs/DMA khi `armed=0`: **6 dòng**

| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | lý do |
|---|---|---|---|---|---|---|---|---|---|
| 11 | 11 | 2026-12-18T20:26:22.976+07:00 | 310086 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/107/0 | `disarmEvt_chg=4->5(prevArmed=1)` |
| 23 | 23 | 2026-12-18T20:26:28.990+07:00 | 316102 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/142/0 | `disarmEvt_chg=5->6(prevArmed=1)` |
| 41 | 41 | 2026-12-18T20:26:37.979+07:00 | 325116 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/223/0 | `disarmEvt_chg=6->7(prevArmed=1)` |
| 55 | 55 | 2026-12-18T20:26:45.008+07:00 | 332150 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/0/22/0 | `disarmEvt_chg=7->8(prevArmed=1)` |
| 110 | 110 | 2026-12-18T20:27:12.562+07:00 | 359756 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/0/263/0 | `disarmEvt_chg=8->9(prevArmed=1)` |
| 118 | 118 | 2026-12-18T20:27:16.561+07:00 | 363761 | 0 | 1000/1000/1000/1000 | 0000/0000/0000/0000 | 0000/0000 | 1/1/1/148/0 | `disarmEvt_chg=9->10(prevArmed=1)` |

### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **0 dòng**

# 4. Danh sách `file:dòng` cấu hình phần cứng, IRQ, mapping us và CCMRAM

Phạm vi quét: `src/`, `include/`, `platformio.ini`, `ldscript_ccm.ld`.

## 4.1 Cấu hình TIM1

Tổng: **26 dòng**

```text
src/Dshot4F405.cpp:22: // TIM1 nằm trên APB2. Khi APB2 prescaler != 1, timer clock = 2 x PCLK2.
src/Dshot4F405.cpp:183: TIM1->CR1 = 0;
src/Dshot4F405.cpp:184: TIM1->CR2 = 0;
src/Dshot4F405.cpp:185: TIM1->SMCR = 0;
src/Dshot4F405.cpp:186: TIM1->DIER = 0;
src/Dshot4F405.cpp:187: TIM1->CCER = 0;
src/Dshot4F405.cpp:188: TIM1->CNT = 0;
src/Dshot4F405.cpp:209: TIM1->PSC = 0;
src/Dshot4F405.cpp:210: TIM1->ARR = timerDiv - 1UL;
src/Dshot4F405.cpp:211: TIM1->RCR = 0;
src/Dshot4F405.cpp:212: TIM1->CNT = 0;
src/Dshot4F405.cpp:215: TIM1->CR1 = TIM_CR1_ARPE;
src/Dshot4F405.cpp:216: TIM1->EGR = TIM_EGR_UG;
src/Dshot4F405.cpp:217: TIM1->SR = 0;
src/Dshot4F405.cpp:219: // ---------------- DMA2 Stream5 / Channel6 = TIM1_UP ----------------
src/Dshot4F405.cpp:220: // Theo RM0090 của STM32F405, TIM1_UP có DMA2 Stream5 Channel6.
src/Dshot4F405.cpp:236: (6UL << DMA_SxCR_CHSEL_Pos) | // Channel 6: TIM1_UP
src/Dshot4F405.cpp:249: // the first HIGH_MASK word immediately, finally run TIM1.
src/Dshot4F405.cpp:250: TIM1->DIER = TIM_DIER_UDE;
src/Dshot4F405.cpp:255: TIM1->CNT = 0;
src/Dshot4F405.cpp:256: TIM1->EGR = TIM_EGR_UG;
src/Dshot4F405.cpp:258: TIM1->CR1 |= TIM_CR1_CEN;
src/Dshot4F405.cpp:342: TIM1->CR1 &= ~TIM_CR1_CEN;
src/Dshot4F405.cpp:343: TIM1->DIER &= ~TIM_DIER_UDE;
src/Dshot4F405.cpp:408: result.timerEnabled=(TIM1->CR1&TIM_CR1_CEN)!=0;
src/EscDshot.cpp:17: // Dshot4F405 tự phát frame liên tục ở 8 kHz bằng TIM1 + DMA.
```

## 4.2 Cấu hình DMA2 Stream5 / Channel6

Tổng: **23 dòng**

```text
src/AppTasks.cpp:534: configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
src/AppTasks.cpp:535: configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);
src/Dshot4F405.cpp:122: // DMA2 Stream5 nằm ở HIFCR, các cờ của Stream5 là bit 6..11.
src/Dshot4F405.cpp:219: // ---------------- DMA2 Stream5 / Channel6 = TIM1_UP ----------------
src/Dshot4F405.cpp:220: // Theo RM0090 của STM32F405, TIM1_UP có DMA2 Stream5 Channel6.
src/Dshot4F405.cpp:221: DMA2_Stream5->CR &= ~DMA_SxCR_EN;
src/Dshot4F405.cpp:222: while (DMA2_Stream5->CR & DMA_SxCR_EN)
src/Dshot4F405.cpp:228: DMA2_Stream5->PAR  = (uint32_t)&GPIOB->BSRR;
src/Dshot4F405.cpp:229: DMA2_Stream5->M0AR = (uint32_t)_dmaBuffer0;
src/Dshot4F405.cpp:230: DMA2_Stream5->M1AR = (uint32_t)_dmaBuffer1;
src/Dshot4F405.cpp:231: DMA2_Stream5->NDTR = FRAME_SLOTS;
src/Dshot4F405.cpp:233: DMA2_Stream5->FCR = 0; // Direct mode
src/Dshot4F405.cpp:235: DMA2_Stream5->CR =
src/Dshot4F405.cpp:245: NVIC_SetPriority(DMA2_Stream5_IRQn, 1);
src/Dshot4F405.cpp:246: NVIC_EnableIRQ(DMA2_Stream5_IRQn);
src/Dshot4F405.cpp:252: DMA2_Stream5->CR |= DMA_SxCR_EN;
src/Dshot4F405.cpp:321: if (DMA2_Stream5->CR & DMA_SxCR_CT)
src/Dshot4F405.cpp:345: DMA2_Stream5->CR &= ~DMA_SxCR_EN;
src/Dshot4F405.cpp:346: while (DMA2_Stream5->CR & DMA_SxCR_EN)
src/Dshot4F405.cpp:404: const uint32_t control=DMA2_Stream5->CR;
src/Dshot4F405.cpp:406: result.remaining=uint16_t(DMA2_Stream5->NDTR);
src/Dshot4F405.cpp:420: extern "C" void DMA2_Stream5_IRQHandler(void)
include/Dshot4F405.h:46: // Gọi từ DMA2_Stream5_IRQHandler().
```

## 4.3 Cấu hình GPIOB (PB6-PB9)

Tổng: **28 dòng**

```text
src/Dshot4F405.cpp:98: // PB6, PB7, PB8, PB9 = output push-pull, very high speed, no pull.
src/Dshot4F405.cpp:106: GPIOB->MODER &= ~(3UL << shift);
src/Dshot4F405.cpp:107: GPIOB->MODER |=  (1UL << shift);       // 01 = output
src/Dshot4F405.cpp:109: GPIOB->OTYPER &= ~(1UL << pin);        // push-pull
src/Dshot4F405.cpp:111: GPIOB->OSPEEDR &= ~(3UL << shift);
src/Dshot4F405.cpp:112: GPIOB->OSPEEDR |=  (3UL << shift);     // very high speed
src/Dshot4F405.cpp:114: GPIOB->PUPDR &= ~(3UL << shift);       // no pull
src/Dshot4F405.cpp:117: GPIOB->BSRR = ALL_RESET_MASK;
src/Dshot4F405.cpp:228: DMA2_Stream5->PAR  = (uint32_t)&GPIOB->BSRR;
src/Dshot4F405.cpp:335: GPIOB->BSRR = ALL_RESET_MASK;
src/Dshot4F405.cpp:352: GPIOB->BSRR = ALL_RESET_MASK;
src/EscDshot.cpp:72: // M1 PB9, M2 PB7, M3 PB8, M4 PB6.
include/Dshot4F405.h:11: // M1 = PB9
include/Dshot4F405.h:12: // M2 = PB7
include/Dshot4F405.h:13: // M3 = PB8
include/Dshot4F405.h:14: // M4 = PB6
include/Dshot4F405.h:15: static constexpr uint8_t M1_PIN = PB9;
include/Dshot4F405.h:16: static constexpr uint8_t M2_PIN = PB7;
include/Dshot4F405.h:17: static constexpr uint8_t M3_PIN = PB8;
include/Dshot4F405.h:18: static constexpr uint8_t M4_PIN = PB6;
include/Dshot4F405.h:63: (1UL << 9) |   // PB9
include/Dshot4F405.h:64: (1UL << 7) |   // PB7
include/Dshot4F405.h:65: (1UL << 8) |   // PB8
include/Dshot4F405.h:66: (1UL << 6);     // PB6
include/Pins.h:38: constexpr uint32_t MOTOR_1 = PB9;
include/Pins.h:39: constexpr uint32_t MOTOR_2 = PB7;
include/Pins.h:40: constexpr uint32_t MOTOR_3 = PB8;
include/Pins.h:41: constexpr uint32_t MOTOR_4 = PB6;
```

## 4.4 DMA IRQ & ưu tiên ngắt (NVIC / FreeRTOS syscall priority)

Tổng: **12 dòng**

```text
src/AppTasks.cpp:33: static_assert(configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY == 5,
src/AppTasks.cpp:35: static_assert(USBD_IRQ_PRIO >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
src/AppTasks.cpp:366: NVIC_ClearPendingIRQ(TIM7_IRQn);
src/AppTasks.cpp:534: configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
src/AppTasks.cpp:535: configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);
src/AppTasks.cpp:550: HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
src/Dshot4F405.cpp:245: NVIC_SetPriority(DMA2_Stream5_IRQn, 1);
src/Dshot4F405.cpp:246: NVIC_EnableIRQ(DMA2_Stream5_IRQn);
src/Dshot4F405.cpp:420: extern "C" void DMA2_Stream5_IRQHandler(void)
include/Dshot4F405.h:46: // Gọi từ DMA2_Stream5_IRQHandler().
include/STM32FreeRTOSConfig.h:14: #undef configKERNEL_INTERRUPT_PRIORITY
include/STM32FreeRTOSConfig.h:15: #define configKERNEL_INTERRUPT_PRIORITY          (15 << (8 - configPRIO_BITS))
```

## 4.5 Mapping 1050 / 1100 / 1120 us

Tổng: **31 dòng**

```text
src/AltitudeController.cpp:256: RAW_THROTTLE_MIN_US,
src/AltitudeController.cpp:271: state.baseThrottleUs > RAW_THROTTLE_MIN_US + 20.0f &&
src/AttitudeController.cpp:223: // 1100...2000 us khi đã ARM, 1000 us khi DISARM.
src/AttitudeController.cpp:243: altitude.rawThrottleUs <= 1120.0f
src/Dshot4F405.cpp:81: if (throttle < 1050)
src/Dshot4F405.cpp:86: throttle = constrain(throttle, 1120, 2000);
src/EscDshot.cpp:12: constexpr float MOTOR_STOP_THRESHOLD_US = 1050.0f;
src/EscDshot.cpp:13: constexpr float MOTOR_MIN_RUNNING_US = 1120.0f;
src/EscDshot.cpp:27: motorUs < MOTOR_STOP_THRESHOLD_US
src/EscDshot.cpp:37: MOTOR_MIN_RUNNING_US,
src/EscDshot.cpp:53: if (!isfinite(motorUs) || motorUs < MOTOR_STOP_THRESHOLD_US)
src/EscDshot.cpp:61: MOTOR_MIN_RUNNING_US,
src/EscDshot.cpp:147: // <1050 -> 0, 1120..2000 -> 48..2047.
src/FlightManager.cpp:111: state.degradedThrottleUs = constrain(lastOutput, RAW_THROTTLE_MIN_US, RAW_THROTTLE_MAX_US);
src/FlightManager.cpp:162: RAW_THROTTLE_MIN_US,RAW_THROTTLE_MAX_US);
src/FlightManager.cpp:186: state.hoverThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:187: state.rawThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:188: state.baseThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:197: state.degradedThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:232: state.rawThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:233: state.hoverThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:242: state.degradedThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:366: state.baseThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:367: state.rawThrottleUs = RAW_THROTTLE_MIN_US;
src/FlightManager.cpp:415: if (state.rawThrottleUs <= 1120.0f && state.relativeAltitudeCm < TAKEOFF_HEIGHT_CM)
src/FlightManager.cpp:521: RAW_THROTTLE_MIN_US, RAW_THROTTLE_MAX_US);
include/AltitudeControlConfig.h:4: constexpr float RAW_THROTTLE_MIN_US = 1100.0f;
include/DroneState.h:218: float degradedThrottleUs = 1100.0f;
include/DroneState.h:254: float hoverThrottleUs = 1100.0f;
include/DroneState.h:255: float rawThrottleUs = 1100.0f;
include/Dshot4F405.h:38: // 0 -> STOP, <1050 -> STOP, 1120..2000 -> 48..2047.
```

## 4.6 Đặt biến / stack vào CCMRAM

Tổng: **42 dòng**

```text
src/AppExchange.cpp:1: #include "CcmRam.h"
src/AppExchange.cpp:28: CCM_ZERO Channel<AppMessages::RadioRequest,AppMessages::RadioResponse> radio;
src/AppExchange.cpp:29: CCM_ZERO Channel<AppMessages::UartRequest,AppMessages::UartResponse> uart;
src/AppExchange.cpp:30: CCM_ZERO Channel<AppMessages::SensorRequest,AppMessages::SensorResponse> sensor;
src/AppExchange.cpp:43: CCM_ZERO Topic<AppMessages::FlightState> flightTopic;
src/AppExchange.cpp:44: CCM_ZERO Topic<AppMessages::FlightStatus> flightStatusTopic;
src/AppExchange.cpp:45: CCM_ZERO Topic<AppMessages::TelemetryState> telemetryTopic;
src/AppExchange.cpp:46: CCM_ZERO Topic<AppMessages::RadioInput> radioTopic;
src/AppExchange.cpp:47: CCM_ZERO Topic<AppMessages::UartResponse> uartTopic;
src/AppExchange.cpp:48: CCM_ZERO Topic<AppMessages::SensorResponse> sensorTopic;
src/AppExchange.cpp:49: CCM_ZERO Topic<AppMessages::BarometerStatus> barometerTopic;
src/AppExchange.cpp:50: CCM_ZERO Topic<AppMessages::NavigationReport> navigationTopic;
src/AppExchange.cpp:51: CCM_ZERO Topic<AppMessages::TuningRequest,12> tuningQueue;
src/AppExchange.cpp:52: CCM_ZERO Topic<AppMessages::TuningAck,12> ackQueue;
src/AppExchange.cpp:53: CCM_ZERO Topic<AppMessages::BarometerCommand,4> barometerQueue;
src/AppExchange.cpp:54: CCM_ZERO Topic<AppMessages::EstimatorInput,16> imuQueue;
src/AppExchange.cpp:55: CCM_ZERO Topic<AppMessages::EstimatorCommand,24> estimatorQueue;
src/AppTasks.cpp:1: #include "CcmRam.h"
src/AppTasks.cpp:49: CCM_ZERO StaticTask_t rateTaskStorage;
src/AppTasks.cpp:51: CCM_ZERO StaticTask_t idleTaskStorage;
src/AppTasks.cpp:52: CCM_ZERO StackType_t idleStack[configMINIMAL_STACK_SIZE];
src/AppTasks.cpp:53: CCM_ZERO StaticTask_t radioTaskStorage;
src/AppTasks.cpp:55: CCM_ZERO StaticTask_t uartTaskStorage;
src/AppTasks.cpp:57: CCM_ZERO StaticTask_t sensorTaskStorage;
src/AppTasks.cpp:60: CCM_ZERO StaticTask_t estimatorTaskStorage;
src/AppTasks.cpp:61: CCM_ZERO StackType_t estimatorStack[1536];
src/AppTasks.cpp:65: CCM_ZERO StaticTask_t backgroundTaskStorage;
src/NavigationEstimator.cpp:1: #include "CcmRam.h"
src/NavigationEstimator.cpp:17: CCM_ZERO CcmInitialized<Filter> ekfStorage;
src/NavigationEstimator.cpp:85: CCM_ZERO CcmInitialized<Imu[IMUS]> historyStorage;
src/NavigationEstimator.cpp:86: CCM_ZERO CcmInitialized<Event[EVENTS]> eventStorage;
src/NavigationEstimator.cpp:126: CCM_ZERO CcmInitialized<WindImuOutput[8]> windStorage;
include/CcmRam.h:6: #define CCM_ZERO __attribute__((section(".bss.ccmram"),aligned(8)))
include/CcmRam.h:9: #define CCM_ZERO
platformio.ini:4: board_build.ldscript = ldscript_ccm.ld
ldscript_ccm.ld:7: *                      64Kbytes CCMRAM
ldscript_ccm.ld:40: CCMRAM    (rw)    : ORIGIN = 0x10000000,   LENGTH = 64K
ldscript_ccm.ld:147: .ccmram ORIGIN(CCMRAM) (NOLOAD) :
ldscript_ccm.ld:150: *(.bss.ccmram .bss.ccmram.*)
ldscript_ccm.ld:153: } >CCMRAM
ldscript_ccm.ld:154: ASSERT(SIZEOF(.ccmram) > 0 && SIZEOF(.ccmram) <= LENGTH(CCMRAM), "Invalid CCM allocation")
ldscript_ccm.ld:155: ASSERT(__ccm_start__ == 0x10000000 && __ccm_end__ <= 0x10010000, "Invalid F405 CCM bounds")
```

