#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <math.h>

// =====================================================
// PIN
// =====================================================
#define BMP_SDA    PB11
#define BMP_SCL    PB10
#define LED_BLUE   PB2

// SDA, SCL
TwoWire WireBMP(BMP_SDA, BMP_SCL);
Adafruit_BMP3XX bmp;

// =====================================================
// CẤU HÌNH FILTER
// =====================================================
static constexpr float BMP_SAMPLE_HZ = 50.0f;

// Hampel nhỏ: cửa sổ 5 mẫu, ngưỡng 3 sigma.
// Ngưỡng sàn 0.03 hPa giúp tránh reject quá nhạy khi MAD gần 0.
static constexpr uint8_t HAMPEL_WINDOW = 5;
static constexpr float HAMPEL_K = 3.0f;
static constexpr float HAMPEL_MIN_THRESHOLD_HPA = 0.03f;

// Butterworth low-pass bậc 2:
// Fs = 50 Hz, Fc = 3 Hz, Q = 1/sqrt(2)
static constexpr float BW_B0 = 0.0278597661f;
static constexpr float BW_B1 = 0.0557195322f;
static constexpr float BW_B2 = 0.0278597661f;
static constexpr float BW_A1 = -1.4754804436f;
static constexpr float BW_A2 = 0.5869195081f;

// =====================================================
// BIẾN BMP388
// =====================================================
uint8_t bmpAddress = 0;

float pressureGround_hPa = 0.0f;
float pressureRaw_hPa = 0.0f;
float pressureHampel_hPa = 0.0f;
float pressureFiltered_hPa = 0.0f;

float altitudeRaw_cm = 0.0f;
float altitudeFiltered_cm = 0.0f;
float temperature_C = 0.0f;

// =====================================================
// TRẠNG THÁI HAMPEL
// =====================================================
float hampelBuffer[HAMPEL_WINDOW] = {0};
uint8_t hampelIndex = 0;
uint8_t hampelCount = 0;

// =====================================================
// TRẠNG THÁI BUTTERWORTH BIQUAD
// =====================================================
float bwX1 = 0.0f;
float bwX2 = 0.0f;
float bwY1 = 0.0f;
float bwY2 = 0.0f;
bool bwInitialized = false;

// =====================================================
// MEDIAN 5
// =====================================================
float median5(const float *src) {
    float v[HAMPEL_WINDOW];

    for (uint8_t i = 0; i < HAMPEL_WINDOW; i++) {
        v[i] = src[i];
    }

    for (uint8_t i = 1; i < HAMPEL_WINDOW; i++) {
        float key = v[i];
        int8_t j = i - 1;

        while (j >= 0 && v[j] > key) {
            v[j + 1] = v[j];
            j--;
        }

        v[j + 1] = key;
    }

    return v[HAMPEL_WINDOW / 2];
}

// =====================================================
// RESET HAMPEL
// =====================================================
void resetHampel(float initialValue) {
    for (uint8_t i = 0; i < HAMPEL_WINDOW; i++) {
        hampelBuffer[i] = initialValue;
    }

    hampelIndex = 0;
    hampelCount = HAMPEL_WINDOW;
}

// =====================================================
// HAMPEL FILTER
// - Chặn spike/outlier
// - Không dùng để làm mượt chính
// =====================================================
float applyHampel(float x) {
    // Đưa mẫu mới vào cửa sổ trước.
    // Nếu là step thật kéo dài, median sẽ tự dịch theo sau vài mẫu.
    hampelBuffer[hampelIndex] = x;
    hampelIndex = (hampelIndex + 1) % HAMPEL_WINDOW;

    if (hampelCount < HAMPEL_WINDOW) {
        hampelCount++;
        return x;
    }

    float med = median5(hampelBuffer);

    float deviations[HAMPEL_WINDOW];
    for (uint8_t i = 0; i < HAMPEL_WINDOW; i++) {
        deviations[i] = fabsf(hampelBuffer[i] - med);
    }

    float mad = median5(deviations);

    // 1.4826 * MAD xấp xỉ sigma với nhiễu Gaussian.
    float sigma = 1.4826f * mad;
    float threshold = HAMPEL_K * sigma;

    if (threshold < HAMPEL_MIN_THRESHOLD_HPA) {
        threshold = HAMPEL_MIN_THRESHOLD_HPA;
    }

    if (fabsf(x - med) > threshold) {
        return med;
    }

    return x;
}

// =====================================================
// RESET BUTTERWORTH
// =====================================================
void resetButterworth(float initialValue) {
    bwX1 = initialValue;
    bwX2 = initialValue;
    bwY1 = initialValue;
    bwY2 = initialValue;
    bwInitialized = true;
}

// =====================================================
// BIQUAD BUTTERWORTH BẬC 2
// Fs = 50 Hz, Fc = 3 Hz
// =====================================================
float applyButterworth(float x) {
    if (!bwInitialized) {
        resetButterworth(x);
        return x;
    }

    float y =
        BW_B0 * x +
        BW_B1 * bwX1 +
        BW_B2 * bwX2 -
        BW_A1 * bwY1 -
        BW_A2 * bwY2;

    bwX2 = bwX1;
    bwX1 = x;

    bwY2 = bwY1;
    bwY1 = y;

    return y;
}

// =====================================================
// PRESSURE -> RELATIVE ALTITUDE CM
// =====================================================
float pressureToAltitudeCm(float pressure_hPa) {
    if (pressureGround_hPa <= 0.0f) {
        return 0.0f;
    }

    float altitude_m =
        44330.0f *
        (
            1.0f -
            powf(
                pressure_hPa / pressureGround_hPa,
                0.1903f
            )
        );

    return altitude_m * 100.0f;
}

// =====================================================
// KHỞI TẠO BMP388
// Giữ nguyên cách thử cả 0x77 và 0x76 như code hiện tại
// =====================================================
bool initBMP388() {
    if (bmp.begin_I2C(0x77, &WireBMP)) {
        bmpAddress = 0x77;
    }
    else {
        return false;
    }

    // Pressure oversampling x8
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);

    // Temperature oversampling x2
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);

    // IIR nội bộ BMP388
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);

    // Output data rate 50 Hz
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);

    return true;
}

// =====================================================
// CALIB ÁP SUẤT BAN ĐẦU
// =====================================================
void calibrateBMP388() {
    const int warmupSamples = 100;
    const int calibSamples = 200;

    double sumPressure = 0.0;
    int validSamples = 0;

    Serial.println("BMP388 WARMUP...");

    // Bỏ các mẫu đầu.
    for (int i = 0; i < warmupSamples; i++) {
        bmp.performReading();

        digitalWrite(
            LED_BLUE,
            (i / 10) % 2
        );

        delay(20);
    }

    Serial.println("BAT DAU CALIB...");

    for (int i = 0; i < calibSamples; i++) {
        if (bmp.performReading()) {
            float p = bmp.pressure / 100.0f;

            sumPressure += p;
            validSamples++;

            if (i % 20 == 0) {
                Serial.print("CAL P = ");
                Serial.println(p, 3);
            }
        }

        delay(20);
    }

    if (validSamples > 0) {
        pressureGround_hPa = sumPressure / validSamples;
    }

    // Khởi tạo trạng thái filter ngay tại mức áp suất mặt đất
    // để tránh transient lúc vừa bắt đầu loop.
    resetHampel(pressureGround_hPa);
    resetButterworth(pressureGround_hPa);

    digitalWrite(LED_BLUE, HIGH);

    Serial.println("CALIB XONG");
    Serial.print("P0 = ");
    Serial.print(pressureGround_hPa, 3);
    Serial.println(" hPa");
}

// =====================================================
// SETUP
// =====================================================
void setup() {
    pinMode(LED_BLUE, OUTPUT);
    digitalWrite(LED_BLUE, LOW);

    Serial.begin(115200);
    delay(1500);

    WireBMP.begin();
    WireBMP.setClock(100000);

    Serial.println("STM32F405 + BMP388 FILTER TEST");

    if (!initBMP388()) {
        Serial.println("KHONG TIM THAY BMP388!");

        while (1) {
            digitalWrite(
                LED_BLUE,
                !digitalRead(LED_BLUE)
            );

            delay(100);
        }
    }

    Serial.print("BMP388 OK - Address: 0x");
    Serial.println(bmpAddress, HEX);

    calibrateBMP388();
}

// =====================================================
// LOOP
// =====================================================
void loop() {
    static uint32_t lastRead = 0;

    // 50 Hz
    if (millis() - lastRead < 20) {
        return;
    }

    lastRead = millis();

    if (!bmp.performReading()) {
        return;
    }

    // 1) RAW pressure
    pressureRaw_hPa = bmp.pressure / 100.0f;
    temperature_C = bmp.temperature;

    // 2) Hampel: chặn spike/outlier
    pressureHampel_hPa = applyHampel(pressureRaw_hPa);

    // 3) Butterworth bậc 2: làm mượt chính
    pressureFiltered_hPa = applyButterworth(pressureHampel_hPa);

    // 4) So sánh altitude raw và filtered
    altitudeRaw_cm = pressureToAltitudeCm(pressureRaw_hPa);
    altitudeFiltered_cm = pressureToAltitudeCm(pressureFiltered_hPa);

    // =================================================
    // TELEPLOT
    // =================================================
    Serial.print(">PressureRaw_hPa:");
    Serial.println(pressureRaw_hPa, 3);

    Serial.print(">PressureHampel_hPa:");
    Serial.println(pressureHampel_hPa, 3);

    Serial.print(">PressureFiltered_hPa:");
    Serial.println(pressureFiltered_hPa, 3);

    Serial.print(">AltitudeRaw_cm:");
    Serial.println(altitudeRaw_cm, 1);

    Serial.print(">AltitudeFiltered_cm:");
    Serial.println(altitudeFiltered_cm, 1);

    Serial.print(">Temperature_C:");
    Serial.println(temperature_C, 2);
}
