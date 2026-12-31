#pragma once

#include <Arduino.h>
#include <math.h>

// Second-order Butterworth low-pass filter (Q = 1/sqrt(2), Direct Form II Transposed).
// Provides -40 dB/decade high-frequency rolloff with minimal passband phase lag.
struct BiquadLpf
{
    float b0 = 1.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;
    float s1 = 0.0f;
    float s2 = 0.0f;
    bool initialized = false;

    void configure(float cutoffHz, float sampleRateHz)
    {
        if (!isfinite(cutoffHz) || !isfinite(sampleRateHz) ||
            cutoffHz <= 0.0f || sampleRateHz <= 0.0f)
        {
            b0 = 1.0f;
            b1 = b2 = a1 = a2 = 0.0f;
            return;
        }
        const float maxCutoff = 0.42f * sampleRateHz;
        const float fc = (cutoffHz > maxCutoff) ? maxCutoff : cutoffHz;
        const float k = tanf(PI * fc / sampleRateHz);
        const float k2 = k * k;
        const float norm = 1.0f / (1.0f + 1.41421356f * k + k2);

        b0 = k2 * norm;
        b1 = 2.0f * b0;
        b2 = b0;
        a1 = 2.0f * (k2 - 1.0f) * norm;
        a2 = (1.0f - 1.41421356f * k + k2) * norm;
    }

    void clear()
    {
        s1 = 0.0f;
        s2 = 0.0f;
        initialized = false;
    }

    void reset(float initialValue)
    {
        const float x0 = isfinite(initialValue) ? initialValue : 0.0f;
        s2 = (b2 - a2) * x0;
        s1 = (1.0f - b0) * x0;
        initialized = true;
    }

    float apply(float input)
    {
        if (!isfinite(input))
        {
            return 0.0f;
        }
        if (!initialized)
        {
            reset(input);
            return input;
        }
        const float y = b0 * input + s1;
        s1 = b1 * input - a1 * y + s2;
        s2 = b2 * input - a2 * y;
        return y;
    }
};
