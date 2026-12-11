#pragma once
#include <stdint.h>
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
constexpr float ROLL_MOUNT_OFFSET_DEG=-1.9f,PITCH_MOUNT_OFFSET_DEG=.95f;
constexpr float GYRO_LPF_HZ=90,ACC_LPF_HZ=20;
constexpr float GYRO_CAL_STD_FLOOR_RAD_S=.001f;
}
