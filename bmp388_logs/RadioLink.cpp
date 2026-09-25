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
    uint32_t lastRequestSequence = 0;
    bool haveRequestSequence = false;

    int16_t toInt16Scaled(float value, float scale)
    {
        if (!isfinite(value)) return 0;

        return static_cast<int16_t>(
            constrain(
                lroundf(value * scale),
                -32768L,
                32767L
            )
        );
    }

    int32_t toInt32Scaled(float value, float scale)
    {
        if (!isfinite(value)) return 0;

        const double scaled =
            static_cast<double>(value) * static_cast<double>(scale);

        if (scaled > 2147483647.0) return INT32_MAX;
        if (scaled < -2147483648.0) return INT32_MIN;

        return static_cast<int32_t>(lround(scaled));
    }

    void queueTelemetry(const RadioLink::SensorData& data)
    {
        if (!radioReady || !data.valid)
        {
            return;
        }

        RadioProtocol::SensorTelemetryPacket packet {};
        packet.magic = RadioProtocol::SENSOR_TELEMETRY_MAGIC;
        packet.timestampUs = data.timestampUs;
        packet.sequence = data.sequence;
        packet.baroHeightCm10 = toInt16Scaled(data.baroHeightCm, 10.0f);

        packet.mtfDistanceMm = static_cast<uint16_t>(
            constrain(
                static_cast<long>(data.mtfDistanceMm),
                0L,
                65535L
            )
        );

        packet.pressureHpa100 = toInt32Scaled(data.pressureHpa, 100.0f);
        packet.groundPressureHpa100 =
            toInt32Scaled(data.groundPressureHpa, 100.0f);
        packet.temperatureC100 =
            toInt16Scaled(data.temperatureC, 100.0f);
        packet.mtfQuality = data.mtfQuality;
        packet.flags = 0;
        if (data.mtfFresh) packet.flags |= 0x01U;
        packet.flags |= 0x02U; // BMP sample in this packet is fresh.
        packet.mtfAgeMs = data.mtfAgeMs;
        packet.reserved = 0;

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
    radio.openReadingPipe(1, AppConfig::RADIO_ADDRESS);
    radio.startListening();

    radioReady = true;
    haveRequestSequence = false;
    lastRequestSequence = 0;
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
        const uint8_t payloadSize = radio.getDynamicPayloadSize();

        if (payloadSize == sizeof(RadioProtocol::TestRequestPacket))
        {
            RadioProtocol::TestRequestPacket request {};
            radio.read(&request, sizeof(request));

            if (request.magic != RadioProtocol::TEST_REQUEST_MAGIC)
            {
                continue;
            }

            haveRequestSequence = true;
            lastRequestSequence = request.sequence;

            // ACK payload này sẽ được trả về ở lần request kế tiếp.
            queueTelemetry(data);
            continue;
        }

        uint8_t dump[32] {};
        const uint8_t dumpSize =
            min(payloadSize, static_cast<uint8_t>(sizeof(dump)));
        radio.read(dump, dumpSize);
    }
}
