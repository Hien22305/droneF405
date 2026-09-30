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

    int16_t encodeDeciDps(float value)
    {
        if (!isfinite(value))
        {
            return 0;
        }

        const long scaled =
            lroundf(value * 10.0f);

        if (scaled < -32768L)
        {
            return -32768;
        }

        if (scaled > 32767L)
        {
            return 32767;
        }

        return static_cast<int16_t>(scaled);
    }

    void queueTelemetry(const RadioLink::SensorData& data)
    {
        if (!radioReady || !data.valid)
        {
            return;
        }

        RadioProtocol::RotationTelemetryPacket packet {};

        packet.magic =
            RadioProtocol::ROTATION_TELEMETRY_MAGIC;

        packet.timestampUs =
            data.timestampUs;

        packet.sequence =
            data.sequence;

        packet.flowXAt1m =
            data.flowXAt1m;

        packet.flowYAt1m =
            data.flowYAt1m;

        packet.mtfDistanceMm =
            data.mtfDistanceMm;

        packet.flowAge100us =
            data.flowAge100us;

        packet.imuAge100us =
            data.imuAge100us;

        packet.gyroRollDpsX10 =
            encodeDeciDps(data.gyroRollDps);

        packet.gyroPitchDpsX10 =
            encodeDeciDps(data.gyroPitchDps);

        packet.flowQuality =
            data.flowQuality;

        packet.flags = 0U;

        if (data.rangeFresh)
        {
            packet.flags |= 0x01U;
        }

        if (data.flowFresh)
        {
            packet.flags |= 0x02U;
        }

        if (data.imuHealthy)
        {
            packet.flags |= 0x04U;
        }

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

            // ACK payload uses the latest 50 Hz snapshot.
            // It is returned in the ACK of the next request.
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
