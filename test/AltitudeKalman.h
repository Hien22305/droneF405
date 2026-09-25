#pragma once

namespace AltitudeKalman
{
    struct Filter
    {
        bool initialized = false;

        // Đầu ra dữ liệu đã lọc: [Độ cao (cm), Vận tốc Z (cm/s), Bias gia tốc]
        float zCm = 0.0f;
        float vzCms = 0.0f;
        float accelBiasCms2 = 0.0f;

        float p[3][3] = {{0.0f}};
    };

    void reset(
        Filter& filter,
        float altitudeCm,
        float velocityCms = 0.0f,
        float accelBiasCms2 = 0.0f
    );

    // Bước dự đoán bằng IMU AccelZ (Chạy 500Hz)
    void predict(
        Filter& filter,
        float measuredAccCms2,
        float dt
    );

    // Cập nhật từ Laser (Chạy khi Laser ngon, có lọc hố địa hình)
    bool updateLaser(
        Filter& filter,
        float laserAltitudeCm,
        float varianceCm2 = 4.0f,
        float maxInnovationCm = 35.0f
    );

    // Cập nhật từ Barometer (Chạy 50Hz, làm mỏ neo tuyệt đối chống trôi khi mất Laser/gặp hố)
    bool updateBaro(
        Filter& filter,
        float baroAltitudeCm,
        float varianceCm2 = 300.0f
    );
}