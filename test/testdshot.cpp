#include <Arduino.h>

// Gọi thẳng Timer 4 (quản lý PB6, PB7, PB8, PB9)
HardwareTimer *tim4 = new HardwareTimer(TIM4);

void setup() {
    Serial.begin(115200);

    // Cấu hình PWM 400Hz (Chu kỳ 2500 micro-giây) - Chuẩn cực mượt cho ESC
    tim4->setOverflow(2500, MICROSEC_FORMAT);

    // Gắn 4 chân motor vào 4 kênh của Timer 4
    tim4->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PB6); // M4
    tim4->setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PB7); // M2
    tim4->setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PB8); // M3
    tim4->setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB9); // M1

    // Xuất ngay tín hiệu 1000us (0% ga) để Arm ESC lúc vừa khởi động
    tim4->setCaptureCompare(1, 1000, MICROSEC_COMPARE_FORMAT);
    tim4->setCaptureCompare(2, 1000, MICROSEC_COMPARE_FORMAT);
    tim4->setCaptureCompare(3, 1000, MICROSEC_COMPARE_FORMAT);
    tim4->setCaptureCompare(4, 1000, MICROSEC_COMPARE_FORMAT);

    // Bắt đầu phát xung PWM ra các chân
    tim4->resume(); 

    delay(2000);
    Serial.println("\n--- PWM STANDARD MOTOR TESTER ---");
    Serial.println("Dang phat PWM 1000us (0% ga). Hay cam pin LiPo vao ngay!");
    Serial.println("Doi ESC keu 5 tieng: Tit tit tit... Tít tít (Da Arm xong).");
    Serial.println("Nhap ga (1050 - 2000) de quay. Nhap 1000 de STOP.");
}

void loop() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() > 0) {
            int val = input.toInt();
            
            // Chỉ chấp nhận tín hiệu PWM từ 1000us đến 2000us
            if (val >= 1000 && val <= 2000) {
                // Đẩy độ rộng xung (micro-giây) ra thẳng 4 motor
                tim4->setCaptureCompare(1, val, MICROSEC_COMPARE_FORMAT);
                tim4->setCaptureCompare(2, val, MICROSEC_COMPARE_FORMAT);
                tim4->setCaptureCompare(3, val, MICROSEC_COMPARE_FORMAT);
                tim4->setCaptureCompare(4, val, MICROSEC_COMPARE_FORMAT);

                Serial.print("Da gui PWM = ");
                Serial.print(val);
                Serial.println(" us");
            } else {
                Serial.println("Loi: Chi nhap tu 1000 den 2000!");
            }
        }
    }
}