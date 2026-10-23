#pragma once
#include <stdint.h>
namespace CalibrationConfig {
    constexpr float FLOW_SCALE_X = 21.5f;
    constexpr float FLOW_SCALE_Y = 21.7f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 0.057f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 0.054f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_YAW_X = -0.00030f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_YAW_Y = -0.00035f;
    constexpr float MTF_OFFSET_X_CM = 0.0f;
    constexpr float MTF_OFFSET_Y_CM = 0.0f;
    constexpr uint32_t GYRO_COMPENSATION_DELAY_US = 24000U;
    constexpr uint32_t GYRO_COMPENSATION_WINDOW_US = 21000U;
    constexpr uint32_t GYRO_HISTORY_SIZE = 64U; // 128ms at500Hz; covers the calibrated 45ms gyro window
constexpr float ROLL_MOUNT_OFFSET_DEG=-1.9f,PITCH_MOUNT_OFFSET_DEG=.95f;
constexpr float GYRO_LPF_HZ=90,ACC_LPF_HZ=20;
constexpr float GYRO_CAL_STD_FLOOR_RAD_S=.001f;
}
