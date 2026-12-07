#include <Arduino.h>

#include "Pins.h"
#include "OpticalFlowMTF.h"

namespace
{
    // STM32 core 3.x renamed HardwareSerial to Uart; protocol is unchanged.
#if defined(STM32_CORE_VERSION_MAJOR) && STM32_CORE_VERSION_MAJOR >= 3
    Uart serialMtf(
#else
    HardwareSerial serialMtf(
#endif
        Pins::MTF_RX,
        Pins::MTF_TX
    );

    constexpr uint16_t MSP2_SENSOR_RANGEFINDER = 0x1F01;
    constexpr uint16_t MSP2_SENSOR_OPTIC_FLOW  = 0x1F02;
    constexpr uint16_t MSP2_MAX_PAYLOAD_SIZE   = 64;

    MtfState* targetState = nullptr;
    OpticalFlowMTF::RawSink rawSink = nullptr;

    enum class ParserState : uint8_t
    {
        WaitDollar,
        WaitX,
        WaitDirection,
        ReadFlags,
        ReadFunctionLow,
        ReadFunctionHigh,
        ReadLengthLow,
        ReadLengthHigh,
        ReadPayload,
        ReadChecksum
    };

    ParserState parserState = ParserState::WaitDollar;
    uint16_t functionId = 0;
    uint16_t payloadLength = 0;
    uint16_t payloadPosition = 0;
    uint8_t payload[MSP2_MAX_PAYLOAD_SIZE] {};
    uint8_t calculatedCrc = 0;

    uint16_t readU16LE(const uint8_t* data)
    {
        return
            static_cast<uint16_t>(data[0]) |
            (static_cast<uint16_t>(data[1]) << 8);
    }

    uint32_t readU32LE(const uint8_t* data)
    {
        return
            static_cast<uint32_t>(data[0]) |
            (static_cast<uint32_t>(data[1]) << 8) |
            (static_cast<uint32_t>(data[2]) << 16) |
            (static_cast<uint32_t>(data[3]) << 24);
    }

    int32_t readI32LE(const uint8_t* data)
    {
        return static_cast<int32_t>(readU32LE(data));
    }

    uint8_t crc8DvbS2(uint8_t crc, uint8_t data)
    {
        crc ^= data;

        for (uint8_t i = 0; i < 8; i++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = static_cast<uint8_t>((crc << 1) ^ 0xD5U);
            }
            else
            {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }

        return crc;
    }

    void resetParser()
    {
        parserState = ParserState::WaitDollar;
        functionId = 0;
        payloadLength = 0;
        payloadPosition = 0;
        calculatedCrc = 0;
    }

    void decodePacket()
    {
        if (targetState == nullptr)
        {
            return;
        }

        if (
            functionId == MSP2_SENSOR_RANGEFINDER &&
            payloadLength == 5U
        )
        {
            targetState->rangeQuality = payload[0];
            targetState->distanceMm = readU32LE(&payload[1]);
            targetState->heightCm =
                static_cast<float>(targetState->distanceMm) * 0.1f;

            targetState->lastRangeUpdateMs = millis();
            targetState->lastRangeUpdateUs = micros();
            ++targetState->rangeSequence;
            targetState->rangeHealthy =
                targetState->distanceMm >= 10U;

            if (rawSink) {
                EstimatorInput::MtfRaw sample;
                sample.kind = EstimatorInput::MtfKind::Range;
                sample.sequence = targetState->rangeSequence;
                sample.receivedUs = targetState->lastRangeUpdateUs;
                sample.distanceMm = targetState->distanceMm;
                sample.quality = targetState->rangeQuality;
                rawSink(sample);
            }

            return;
        }

        if (
            functionId == MSP2_SENSOR_OPTIC_FLOW &&
            payloadLength == 9U
        )
        {
            targetState->flowQuality = payload[0];

            // MSP motion_x/y của MTF dùng cùng đại lượng với
            // flow_vel_x/y: vận tốc optical flow chuẩn hóa tại 1 m,
            // đơn vị cm/s@1m. Đây không phải pixel hay delta/frame.
            targetState->flowVelXAt1m = readI32LE(&payload[1]);
            targetState->flowVelYAt1m = readI32LE(&payload[5]);

            // Alias để Debug/code cũ vẫn compile.
            targetState->flowX = targetState->flowVelXAt1m;
            targetState->flowY = targetState->flowVelYAt1m;

            const uint32_t nowMs = millis();
            targetState->lastFlowUpdateMs = nowMs;
            targetState->lastFlowUpdateUs = micros();
            targetState->flowSequence++;
            targetState->flowHealthy = true;

            if (rawSink) {
                EstimatorInput::MtfRaw sample;
                sample.kind = EstimatorInput::MtfKind::Flow;
                sample.sequence = targetState->flowSequence;
                sample.receivedUs = targetState->lastFlowUpdateUs;
                sample.motionX = targetState->flowVelXAt1m;
                sample.motionY = targetState->flowVelYAt1m;
                sample.quality = targetState->flowQuality;
                rawSink(sample);
            }
        }
    }

    void parseMsp2Byte(uint8_t data)
    {
        switch (parserState)
        {
            case ParserState::WaitDollar:
                if (data == '$')
                {
                    parserState = ParserState::WaitX;
                }
                break;

            case ParserState::WaitX:
                if (data == 'X')
                {
                    parserState = ParserState::WaitDirection;
                }
                else if (data != '$')
                {
                    resetParser();
                }
                break;

            case ParserState::WaitDirection:
                if (data == '<')
                {
                    parserState = ParserState::ReadFlags;
                }
                else
                {
                    resetParser();
                }
                break;

            case ParserState::ReadFlags:
                calculatedCrc = crc8DvbS2(0, data);
                parserState = ParserState::ReadFunctionLow;
                break;

            case ParserState::ReadFunctionLow:
                functionId = data;
                calculatedCrc = crc8DvbS2(calculatedCrc, data);
                parserState = ParserState::ReadFunctionHigh;
                break;

            case ParserState::ReadFunctionHigh:
                functionId |= static_cast<uint16_t>(data) << 8;
                calculatedCrc = crc8DvbS2(calculatedCrc, data);
                parserState = ParserState::ReadLengthLow;
                break;

            case ParserState::ReadLengthLow:
                payloadLength = data;
                calculatedCrc = crc8DvbS2(calculatedCrc, data);
                parserState = ParserState::ReadLengthHigh;
                break;

            case ParserState::ReadLengthHigh:
                payloadLength |= static_cast<uint16_t>(data) << 8;
                calculatedCrc = crc8DvbS2(calculatedCrc, data);
                payloadPosition = 0;

                if (payloadLength > MSP2_MAX_PAYLOAD_SIZE)
                {
                    resetParser();
                }
                else if (payloadLength == 0U)
                {
                    parserState = ParserState::ReadChecksum;
                }
                else
                {
                    parserState = ParserState::ReadPayload;
                }
                break;

            case ParserState::ReadPayload:
                payload[payloadPosition++] = data;
                calculatedCrc = crc8DvbS2(calculatedCrc, data);

                if (payloadPosition >= payloadLength)
                {
                    parserState = ParserState::ReadChecksum;
                }
                break;

            case ParserState::ReadChecksum:
                if (data == calculatedCrc)
                {
                    decodePacket();
                }
                resetParser();
                break;

            default:
                resetParser();
                break;
        }
    }
}

void OpticalFlowMTF::setRawSink(RawSink sink) { rawSink = sink; }

void OpticalFlowMTF::begin(MtfState& state)
{
    targetState = &state;
    resetParser();

    serialMtf.begin(115200);

    state.initialized = true;
    state.rangeHealthy = false;
    state.flowHealthy = false;
}

void OpticalFlowMTF::update(MtfState& state)
{
    if (!state.initialized)
    {
        return;
    }

    unsigned byteBudget = 96;
    while (byteBudget-- && serialMtf.available())
    {
        parseMsp2Byte(
            static_cast<uint8_t>(serialMtf.read())
        );
    }
}
