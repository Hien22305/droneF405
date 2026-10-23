*#include <Arduino.h>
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

        packet.mtfDistanceMm = data.mtfDistanceMm;

        packet.flowXAt1m = data.flowXAt1m;
        packet.flowYAt1m = data.flowYAt1m;

        packet.rangeQuality = data.rangeQuality;
        packet.flowQuality = data.flowQuality;

        packet.rangeAgeMs = data.rangeAgeMs;
        packet.flowAge100us = data.flowAge100us;

        packet.flags = 0U;

        if (data.rangeFresh)
        {
            packet.flags |= 0x01U;
        }

        if (data.flowFresh)
        {
            packet.flags |= 0x02U;
        }

        const uint32_t flowSequence =
            data.flowSequence & 0x00FFFFFFUL;

        packet.flowSequence[0] =
            static_cast<uint8_t>(flowSequence & 0xFFU);
        packet.flowSequence[1] =
            static_cast<uint8_t>((flowSequence >> 8) & 0xFFU);
        packet.flowSequence[2] =
            static_cast<uint8_t>((flowSequence >> 16) & 0xFFU);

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

    radio.openReadingPipe(
        1,
        AppConfig::RADIO_ADDRESS
    );

    radio.startListening();

    radioReady = true;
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
        const uint8_t payloadSize =
            radio.getDynamicPayloadSize();

        if (
            payloadSize ==
            sizeof(RadioProtocol::TestRequestPacket)
        )
        {
            RadioProtocol::TestRequestPacket request {};

            radio.read(
                &request,
                sizeof(request)
            );

            if (
                request.magic !=
                RadioProtocol::TEST_REQUEST_MAGIC
            )
            {
                continue;
            }

            // ACK payload dùng snapshot mới nhất.
            // Payload này được trả về trong ACK của request kế tiếp.
            queueTelemetry(data);
            continue;
        }

        uint8_t dump[32] {};

        const uint8_t dumpSize =
            min(
                payloadSize,
                static_cast<uint8_t>(sizeof(dump))
            );

        radio.read(
            dump,
            dumpSize
        );
    }
}
