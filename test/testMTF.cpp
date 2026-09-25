#include <Arduino.h>

// =====================================================
// MTF-02P
// PC11 = RX
// PC10 = TX
// =====================================================
HardwareSerial SerialMTF(PC11, PC10);

// =====================================================
// MSP V2
// =====================================================
static constexpr uint16_t MSP2_SENSOR_RANGEFINDER = 0x1F01;
static constexpr uint16_t MSP2_SENSOR_OPTIC_FLOW  = 0x1F02;

static constexpr uint16_t MAX_PAYLOAD = 32;

uint8_t rxBuffer[64];
uint8_t rxIndex = 0;
// =====================================================
// DỮ LIỆU ĐẦU RA
// =====================================================
uint8_t rangeQuality = 0;
uint32_t distance_mm = 0;
float height_cm = 0.0f;

uint8_t flowQuality = 0;
int32_t flowX = 0;
int32_t flowY = 0;


// =====================================================
// LITTLE ENDIAN
// =====================================================
uint16_t readU16LE(const uint8_t* p)
{
    return
        (uint16_t)p[0] |
        ((uint16_t)p[1] << 8);
}


uint32_t readU32LE(const uint8_t* p)
{
    return
        (uint32_t)p[0] |
        ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) |
        ((uint32_t)p[3] << 24);
}


int32_t readI32LE(const uint8_t* p)
{
    return (int32_t)readU32LE(p);
}


// =====================================================
// CRC8 DVB-S2
// MSP V2
// =====================================================
uint8_t crc8DvbS2(uint8_t crc, uint8_t data)
{
    crc ^= data;

    for (uint8_t i = 0; i < 8; i++)
    {
        if (crc & 0x80) {
            crc = (crc << 1) ^ 0xD5;
        } else {
            crc <<= 1;
        }
    }

    return crc;
}


// =====================================================
// DECODE FRAME
// =====================================================
void decodeMSP2(
    uint16_t function,
    const uint8_t* payload,
    uint16_t payloadLength
)
{
    // =============================================
    // RANGEFINDER
    // quality  : uint8
    // distance : uint32 mm
    // =============================================
    if (
        function == MSP2_SENSOR_RANGEFINDER &&
        payloadLength == 5
    )
    {
        rangeQuality = payload[0];
        distance_mm = readU32LE(&payload[1]);

        height_cm = distance_mm * 0.1f;

        Serial.print(">Distance_mm:");
        Serial.println(distance_mm);

        Serial.print(">Height_cm:");
        Serial.println(height_cm, 1);

        Serial.print(">RangeQuality:");
        Serial.println(rangeQuality);
    }


    // =============================================
    // OPTICAL FLOW
    // quality : uint8
    // X       : int32
    // Y       : int32
    // =============================================
    else if (
        function == MSP2_SENSOR_OPTIC_FLOW &&
        payloadLength == 9
    )
    {
        flowQuality = payload[0];

        flowX = readI32LE(&payload[1]);
        flowY = readI32LE(&payload[5]);

        Serial.print(">FlowX:");
        Serial.println(flowX);

        Serial.print(">FlowY:");
        Serial.println(flowY);

        Serial.print(">FlowQuality:");
        Serial.println(flowQuality);
    }
}


// =====================================================
// MSP V2 PARSER
//
// Frame:
// '$' 'X' '<'
// flags       1 byte
// function    2 byte LE
// size        2 byte LE
// payload
// CRC8
// =====================================================
void parseMSP2Byte(uint8_t b)
{
    // =============================================
    // TÌM HEADER $X<
// =============================================
    if (rxIndex == 0)
    {
        if (b == '$') {
            rxBuffer[rxIndex++] = b;
        }

        return;
    }


    if (rxIndex == 1)
    {
        if (b == 'X')
        {
            rxBuffer[rxIndex++] = b;
        }
        else
        {
            rxIndex = 0;
        }

        return;
    }


    if (rxIndex == 2)
    {
        if (b == '<')
        {
            rxBuffer[rxIndex++] = b;
        }
        else
        {
            rxIndex = 0;
        }

        return;
    }


    // =============================================
    // NHẬN PHẦN CÒN LẠI
    // =============================================
    if (rxIndex >= sizeof(rxBuffer))
    {
        rxIndex = 0;
        return;
    }

    rxBuffer[rxIndex++] = b;


    // Header + flags + function + size = 8 byte
    if (rxIndex < 8) {
        return;
    }


    uint16_t payloadLength =
        readU16LE(&rxBuffer[6]);


    if (payloadLength > MAX_PAYLOAD)
    {
        rxIndex = 0;
        return;
    }


    // 8 header bytes + payload + CRC
    uint16_t totalLength =
        8 + payloadLength + 1;


    if (rxIndex < totalLength) {
        return;
    }


    // =============================================
    // CRC
    //
    // MSPv2 CRC tính từ:
    // flags → hết payload
    //
    // tức byte index 3 đến totalLength - 2
    // =============================================
    uint8_t crc = 0;

    for (uint16_t i = 3; i < totalLength - 1; i++)
    {
        crc = crc8DvbS2(crc, rxBuffer[i]);
    }


    uint8_t receivedCRC =
        rxBuffer[totalLength - 1];


    if (crc == receivedCRC)
    {
        uint16_t function =
            readU16LE(&rxBuffer[4]);

        decodeMSP2(
            function,
            &rxBuffer[8],
            payloadLength
        );
    }


    rxIndex = 0;
}


// =====================================================
// SETUP
// =====================================================
void setup()
{
    Serial.begin(115200);

    delay(1500);

    SerialMTF.begin(115200);

    Serial.println();
    Serial.println("========================");
    Serial.println("STM32F405 + MTF-02P");
    Serial.println("Protocol = MSP V2");
    Serial.println("RX = PC11");
    Serial.println("TX = PC10");
    Serial.println("========================");
}


// =====================================================
// LOOP
// =====================================================
void loop()
{
    while (SerialMTF.available())
    {
        uint8_t b =
            (uint8_t)SerialMTF.read();

        parseMSP2Byte(b);
    }
}