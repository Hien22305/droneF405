#include <Arduino.h>

constexpr uint32_t MTF_RX = PC11;
constexpr uint32_t MTF_TX = PC10;

// Khai báo HardwareSerial theo kiểu STM32duino
HardwareSerial serialMtf(MTF_RX, MTF_TX);

void setup() {
    Serial.begin(115200); // Cổng cắm cáp USB vào máy tính để xem log
    
    // Tốc độ mặc định của MicoAir thường là 115200
    serialMtf.begin(115200); 
    
    delay(2000); // Đợi Serial máy tính mở xong
    Serial.println("\n--- STM32 DUMP RAW DATA MTF-02P ---");
}

void loop() {
    // Nếu có luồng dữ liệu từ chân PC11 bay vào
    if (serialMtf.available()) {
        uint8_t data = serialMtf.read();
        
        // Ép in ra hệ HEX cho dễ nhìn
        if (data < 0x10) {
            Serial.print("0"); 
        }
        Serial.print(data, HEX);
        Serial.print(" ");
    }
}