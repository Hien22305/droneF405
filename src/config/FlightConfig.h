#pragma once
#include <Arduino.h>
#include <stdint.h>

// --- Pins.h ---


namespace Pins
{
    // LED
    constexpr uint32_t LED_BLUE = PB2;

    // nRF24L01
    constexpr uint32_t NRF_CE   = PC4;
    constexpr uint32_t NRF_CSN  = PA4;
    constexpr uint32_t NRF_SCK  = PA5;
    constexpr uint32_t NRF_MISO = PA6;
    constexpr uint32_t NRF_MOSI = PA7;

    // ICM20602
    constexpr uint32_t ICM_CS   = PB12;
    constexpr uint32_t ICM_SCK  = PB13;
    constexpr uint32_t ICM_MISO = PB14;
    constexpr uint32_t ICM_MOSI = PB15;

    // BMP388
    constexpr uint32_t BMP_SDA = PB11;
    constexpr uint32_t BMP_SCL = PB10;

    // BZ251: UART directions from MCU side; compass shares I2C2 with BMP388.
    constexpr uint32_t GPS_RX = PA3;
    constexpr uint32_t GPS_TX = PA2;
    constexpr uint32_t MAG_SDA = BMP_SDA;
    constexpr uint32_t MAG_SCL = BMP_SCL;

    // MTF-02P
    constexpr uint32_t MTF_RX = PC11;
    constexpr uint32_t MTF_TX = PC10;

    // MicroSD (SDIO 1-bit: chỉ dùng D0/CK/CMD để không chạm MTF-02P trên PC10/PC11)
    constexpr uint32_t SD_D0     = PC8;
    constexpr uint32_t SD_CK     = PC12;
    constexpr uint32_t SD_CMD    = PD2;
    constexpr uint32_t SD_DETECT = PA8;

    // DShot300
    constexpr uint32_t MOTOR_1 = PB9;
    constexpr uint32_t MOTOR_2 = PB7;
    constexpr uint32_t MOTOR_3 = PB8;
    constexpr uint32_t MOTOR_4 = PB6;

    // Đo pin và dòng từ ESC
    constexpr uint32_t BATTERY_VOLTAGE =
        PC0;

    constexpr uint32_t BATTERY_CURRENT =
        PC1;
}

// --- AppConfig.h ---


namespace AppConfig
{
    // nRF24: channel 76 (2476 MHz) stays inside the 2.400-2.4835 GHz PA+LNA &
    // antenna passband while clearing 20 MHz Wi-Fi channel 11 (2451-2473 MHz).
    constexpr uint8_t RADIO_CHANNEL = 76;
    // Pipe addresses are shared in RadioProtocol.h.
    constexpr uint32_t LINK_TIMEOUT_MS = 300;

    // Chu kỳ module
    constexpr uint32_t IMU_INTERVAL_US = 2000;   // 500 Hz
    constexpr uint32_t BMP_INTERVAL_MS = 20;     // 50 Hz
    constexpr uint32_t DEBUG_INTERVAL_MS = 100;  // 10 Hz

    constexpr uint32_t GPS_BAUD = 115200;
    constexpr uint32_t GPS_FRESH_MS = 2000;
    constexpr uint8_t MAG_ADDRESS = 0x2C;
    constexpr uint32_t MAG_POLL_MS = 10;
    constexpr uint32_t MAG_FRESH_MS = 200;

    // DShot
    constexpr uint32_t DSHOT_UPDATE_HZ = 1000;
    constexpr uint32_t DSHOT_PERIOD_US =
        1000000UL / DSHOT_UPDATE_HZ;
}

// --- ControlConfig.h ---
namespace ControlConfig {
constexpr float CONTROL_SPEED_LIMIT_CMS=350,CONTROL_ANGLE_LIMIT_DEG=40,CONTROL_I_LIMIT_DEG=10;
constexpr uint32_t AUTO_HOLD_RECOVERY_STABLE_MS=0;
}

// --- AltitudeControlConfig.h ---
namespace AltitudeControlConfig {
    constexpr float RAW_THROTTLE_MIN_US = 1100.0f;
    constexpr float RAW_THROTTLE_MAX_US = 2000.0f;
    // Takeoff stick selects throttle slew rate, never an absolute throttle.
    constexpr float TAKEOFF_HEIGHT_CM = 5.0f;
    constexpr float TAKEOFF_THROTTLE_RISE_US_PER_S = 800.0f;
    constexpr float TAKEOFF_THROTTLE_RETURN_US_PER_S = 600.0f;
    constexpr float VERTICAL_STICK_DEADBAND_CMS = 5.0f;
    constexpr float LAND_SLOW_HEIGHT_CM = 100.0f;
    constexpr float LAND_AUTO_HEIGHT_CM = 30.0f;
    constexpr float LAND_HEIGHT_CM = 5.0f;
    constexpr float LAND_APPROACH_SPEED_CMS = 40.0f;
    constexpr float LAND_TOUCHDOWN_SPEED_CMS = 40.0f;
    constexpr uint32_t LAND_DISARM_MS = 500;
    constexpr uint32_t FAILSAFE_DESCENT_DELAY_MS = 500;
    constexpr float MAX_PILOT_VEL_UP_CMS = 200.0f;
    constexpr float MAX_PILOT_VEL_DOWN_CMS = 100.0f;
    constexpr float MAX_AUTO_VELOCITY_CMS = 100.0f;
    constexpr float TARGET_ACCEL_CMS2 = 200.0f;
    constexpr float KP_POS_Z = 0.3f;
    constexpr float KP_VEL_Z = 3.0f;
    constexpr float KI_VEL_Z = 5.0f;
    constexpr float KD_VEL_Z = 0.5f;
    constexpr float Z_I_LIMIT_US = 200.0f;
    constexpr float Z_THRUST_CORR_LIMIT_US = 400.0f;
    constexpr float POS_HEIGHT_FADE_START_CM = 120.0f;
    constexpr float POS_HEIGHT_FADE_END_CM = 150.0f;
    constexpr float ALT_HEIGHT_FADE_START_CM = 80.0f;
    constexpr float ALT_HEIGHT_FADE_END_CM = 120.0f;
}

// --- CalibrationConfig.h ---
namespace CalibrationConfig {
    constexpr float FLOW_SCALE_X = 21.5f;
    constexpr float FLOW_SCALE_Y = 21.7f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 0.057f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 0.054f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_YAW_X = -0.00030f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_YAW_Y = -0.00032f;
    constexpr float MTF_OFFSET_X_CM = 0.0f;
    constexpr float MTF_OFFSET_Y_CM = 0.0f;
    // MTF timing assumption: FC receipt is 24ms after the END of a 21ms
    // measurement window. Not a module-provided timestamp/integration time.
    // Gyro compensation uses that whole window; fusion uses its midpoint.
    constexpr uint32_t FLOW_END_DELAY_US = 24000U;
    constexpr uint32_t FLOW_INTEGRATION_WINDOW_US = 21000U;
    static_assert(FLOW_INTEGRATION_WINDOW_US>0,"Flow measurement window must be positive");
    constexpr uint32_t GYRO_HISTORY_SIZE = 64U; // 128ms at500Hz; covers receipt-45ms through receipt-24ms
constexpr float ROLL_MOUNT_OFFSET_DEG=-1.0f,PITCH_MOUNT_OFFSET_DEG=.3f;
constexpr float GYRO_LPF_HZ=85,ACC_LPF_HZ=25;
constexpr float GYRO_CAL_STD_FLOOR_RAD_S=.001f;
}

// --- HomeReferenceConfig.h ---
namespace HomeReferenceConfig {
constexpr uint8_t MIN_ORIGIN_SATS=6;
constexpr int32_t MAX_STATIONARY_SPEED_MMS=500;
}

// --- NavigationMonitorConfig.h ---
namespace NavigationMonitorConfig {
// WMM2025 official NOAA coefficients, 2026-10-10, central Hanoi
// 21.0285 N, 105.8542 E, altitude 20 m: -1.7403137 degrees (east positive).
// Fixed regional approximation; update when moving region/date materially.
constexpr float DECLINATION_DEG = -1.740314f;
// Provisional calibration fitted from 2026_Oct_09 19_46_35.csv.
// Sensor axes, BEFORE mounting rotation. Same hardware/wiring/mount required.
constexpr float BIAS[3] = {-364.97933f, 274.41792f, 225.18634f};
constexpr float SOFT_IRON[3][3] = {
    {0.99304963f,-0.01313641f,0.00409028f},
    {-0.01313641f,1.00171437f,-0.00463247f},
    {0.00409028f,-0.00463247f,1.00548780f}
};
constexpr float FIELD_COUNTS = 1470.0f;
constexpr float MIN_FIELD_RATIO = 0.75f, MAX_FIELD_RATIO = 1.25f;
// CompassMot linear compensation in raw sensor counts per Amp (fitted from F018, 0..40 A).
// Set all zeros to disable. Re-fit if XT60 tail wire routing changes materially.
constexpr float MAG_CURRENT_COMP[3] = {9.77f, -8.72f, -4.66f};
// INAV QMC5883P driver first maps raw -> (-Y,-X,-Z).
// Connector-towards-nose CW90FLIP maps that -> (-X,-Y,+Z).
// Our driver returns raw register axes, so both transforms are composed here.
// This is provisional until the physical turn/tilt validation is passed.
// Body frame for heading: Forward, Right, Down (FRD).
constexpr int8_t BODY_AXIS[3] = {0, 1, 2};
constexpr float BODY_SIGN[3] = {-1.0f, -1.0f, 1.0f};
constexpr float MAX_HEADING_TILT_DEG = 70.0f;
constexpr uint32_t HEADING_FRESH_MS=200, GPS_FRESH_MS=2000;
constexpr uint32_t ORIGIN_WINDOW_MS=120000;
constexpr uint16_t MIN_ORIGIN_SAMPLES=60;
constexpr uint16_t MAX_ORIGIN_HDOP100=200;
constexpr uint8_t MIN_ORIGIN_SATS=6;
constexpr int32_t MAX_STATIONARY_SPEED_MMS=500;
constexpr float MAX_STATIONARY_GYRO_DPS=3.0f;
constexpr float MAX_ORIGIN_RADIUS_M=5.0f;
// This mode does NOT detect all slow translation: the operator must keep
// the drone on a stationary support until progress reaches 100 percent.
}
