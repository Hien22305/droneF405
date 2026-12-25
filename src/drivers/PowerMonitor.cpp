#include <Arduino.h>
#include <math.h>

#include "FlightConfig.h"
#include "PowerMonitor.h"

namespace
{
    constexpr uint32_t UPDATE_INTERVAL_US = 20000; // 50 Hz danh định
    constexpr uint32_t DMA_TIMEOUT_US = 15000;     // Timeout 1 đợt DMA (16 mẫu thực tế ~100 us)
    constexpr uint8_t SAMPLE_COUNT = 8;
    constexpr uint8_t TOTAL_SAMPLES = SAMPLE_COUNT * 2;

    constexpr float ADC_REFERENCE_V = 3.300f;
    constexpr float ADC_MAX_COUNT = 4095.0f;

    // Đo thực tế:
    // Vpin ADC ≈ 1.405 V
    // Vbattery ≈ 10.875 V
    // Scale thực tế = 10.875 / 1.405 ≈ 7.7402
    constexpr float BATTERY_SCALE = 7.7402f;

    constexpr float VOLTAGE_FILTER_ALPHA = 0.12f;
    constexpr float CURRENT_FILTER_ALPHA = 0.18f;

    // Giá trị khởi đầu:
    // Rshunt = 0.0005 ohm, giả sử gain khoảng 20
    // I = V / (Rshunt * gain) = V * 100
    //
    // Hiệu chỉnh bằng wattmeter:
    // CURRENT_AMPS_PER_VOLT =
    //     I_thuc_te / (Vcur_khi_tai - Vcur_zero)
    constexpr float CURRENT_AMPS_PER_VOLT = 40.0f;

    constexpr uint16_t ZERO_CALIBRATION_SAMPLES = 300;

    // Buffer DMA phải nằm ở SRAM chính (0x20000000), không đặt vào CCMRAM.
    alignas(4) uint16_t dmaBuffer[TOTAL_SAMPLES] = {};

    ADC_HandleTypeDef hadcPower = {};
    DMA_HandleTypeDef hdmaAdc = {};
    bool dmaInitialized = false;
    bool transferActive = false;
    uint32_t transferStartUs = 0;

    uint32_t lastUpdateUs = 0;
    bool filterInitialized = false;

    float rawToVoltage(uint16_t raw)
    {
        return
            static_cast<float>(raw) *
            ADC_REFERENCE_V /
            ADC_MAX_COUNT;
    }

    float calibrateCurrentZero()
    {
        uint32_t sum = 0;

        for (
            uint16_t i = 0;
            i < ZERO_CALIBRATION_SAMPLES;
            i++
        )
        {
            sum += analogRead(
                Pins::BATTERY_CURRENT
            );

            delayMicroseconds(500);
        }

        const float averageRaw =
            static_cast<float>(sum) /
            ZERO_CALIBRATION_SAMPLES;

        return
            averageRaw *
            ADC_REFERENCE_V /
            ADC_MAX_COUNT;
    }

    void clearAdcDmaFlags()
    {
        ADC1->SR &= ~(ADC_SR_OVR | ADC_SR_EOC | ADC_SR_STRT);
        DMA2->LIFCR =
            DMA_LIFCR_CTCIF0 |
            DMA_LIFCR_CHTIF0 |
            DMA_LIFCR_CTEIF0 |
            DMA_LIFCR_CDMEIF0 |
            DMA_LIFCR_CFEIF0;
    }

    void stopDmaTransfer()
    {
        ADC1->CR2 &= ~ADC_CR2_DMA;
        DMA2_Stream0->CR &= ~DMA_SxCR_EN;
        uint32_t guard = 0;
        while ((DMA2_Stream0->CR & DMA_SxCR_EN) != 0U && guard < 1000U)
        {
            ++guard;
        }
        clearAdcDmaFlags();
        transferActive = false;
    }

    bool initAdcDma()
    {
        __HAL_RCC_DMA2_CLK_ENABLE();
        __HAL_RCC_ADC1_CLK_ENABLE();

        // Đảm bảo PC0/PC1 ở chế độ analog sau khi kết thúc hiệu chuẩn bằng analogRead().
        pinMode(Pins::BATTERY_VOLTAGE, INPUT_ANALOG);
        pinMode(Pins::BATTERY_CURRENT, INPUT_ANALOG);

        hdmaAdc = {};
        hdmaAdc.Instance = DMA2_Stream0;
        hdmaAdc.Init.Channel = DMA_CHANNEL_0;
        hdmaAdc.Init.Direction = DMA_PERIPH_TO_MEMORY;
        hdmaAdc.Init.PeriphInc = DMA_PINC_DISABLE;
        hdmaAdc.Init.MemInc = DMA_MINC_ENABLE;
        hdmaAdc.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        hdmaAdc.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
        hdmaAdc.Init.Mode = DMA_NORMAL;
        hdmaAdc.Init.Priority = DMA_PRIORITY_LOW;
        hdmaAdc.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

        // Không reset cả DMA2 để tránh ảnh hưởng SDIO (Stream 3/6).
        if (HAL_DMA_DeInit(&hdmaAdc) != HAL_OK || HAL_DMA_Init(&hdmaAdc) != HAL_OK)
        {
            return false;
        }

        hadcPower = {};
        hadcPower.Instance = ADC1;
        hadcPower.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4; // 84 MHz / 4 = 21 MHz
        hadcPower.Init.Resolution = ADC_RESOLUTION_12B;
        hadcPower.Init.ScanConvMode = ENABLE;
        hadcPower.Init.ContinuousConvMode = DISABLE;
        hadcPower.Init.DiscontinuousConvMode = DISABLE;
        hadcPower.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
        hadcPower.Init.ExternalTrigConv = ADC_SOFTWARE_START;
        hadcPower.Init.DataAlign = ADC_DATAALIGN_RIGHT;
        hadcPower.Init.NbrOfConversion = TOTAL_SAMPLES;
        hadcPower.Init.DMAContinuousRequests = DISABLE;
        hadcPower.Init.EOCSelection = ADC_EOC_SEQ_CONV;

        __HAL_LINKDMA(&hadcPower, DMA_Handle, hdmaAdc);

        if (HAL_ADC_Init(&hadcPower) != HAL_OK)
        {
            return false;
        }

        ADC_ChannelConfTypeDef sConfig = {};
        sConfig.SamplingTime = ADC_SAMPLETIME_112CYCLES; // ~94 us cho cả 16 mẫu ở 21 MHz

        // Rank 1..8: PC0 (ADC1_IN10 - áp pin), Rank 9..16: PC1 (ADC1_IN11 - dòng)
        for (uint8_t i = 0; i < TOTAL_SAMPLES; ++i)
        {
            sConfig.Channel = (i < SAMPLE_COUNT) ? ADC_CHANNEL_10 : ADC_CHANNEL_11;
            sConfig.Rank = i + 1U;
            if (HAL_ADC_ConfigChannel(&hadcPower, &sConfig) != HAL_OK)
            {
                return false;
            }
        }

        clearAdcDmaFlags();
        ADC1->CR2 |= ADC_CR2_ADON;
        return true;
    }

    bool startDmaBurst(uint32_t nowUs)
    {
        if (!dmaInitialized)
        {
            return false;
        }

        stopDmaTransfer();

        DMA2_Stream0->PAR = reinterpret_cast<uint32_t>(&ADC1->DR);
        DMA2_Stream0->M0AR = reinterpret_cast<uint32_t>(dmaBuffer);
        DMA2_Stream0->NDTR = TOTAL_SAMPLES;
        DMA2_Stream0->CR |= DMA_SxCR_EN;

        // Tắt rồi bật lại bit DMA trên ADC1 để kích hoạt request mới ở chế độ DMA_NORMAL.
        ADC1->CR2 |= ADC_CR2_DMA;
        ADC1->CR2 |= ADC_CR2_SWSTART;

        transferActive = true;
        transferStartUs = nowUs;
        return true;
    }

    void processSamples(PowerState& state)
    {
        uint32_t voltageSum = 0;
        uint32_t currentSum = 0;

        for (uint8_t i = 0; i < SAMPLE_COUNT; ++i)
        {
            voltageSum += dmaBuffer[i];
            currentSum += dmaBuffer[SAMPLE_COUNT + i];
        }

        const uint16_t voltageRaw =
            static_cast<uint16_t>(voltageSum / SAMPLE_COUNT);
        const uint16_t currentRaw =
            static_cast<uint16_t>(currentSum / SAMPLE_COUNT);

        const float voltageAdc = rawToVoltage(voltageRaw);
        const float currentAdc = rawToVoltage(currentRaw);

        const float measuredBatteryVoltage =
            voltageAdc * BATTERY_SCALE;

        float measuredCurrent =
            (currentAdc - state.currentZeroVoltage) *
            CURRENT_AMPS_PER_VOLT;

        if (measuredCurrent < 0.0f)
        {
            measuredCurrent = 0.0f;
        }

        state.voltageRaw = voltageRaw;
        state.currentRaw = currentRaw;
        state.voltageAdc = voltageAdc;
        state.currentAdc = currentAdc;

        if (!filterInitialized)
        {
            state.batteryVoltage = measuredBatteryVoltage;
            state.currentAmp = measuredCurrent;
            filterInitialized = true;
        }
        else
        {
            state.batteryVoltage +=
                VOLTAGE_FILTER_ALPHA *
                (measuredBatteryVoltage - state.batteryVoltage);

            state.currentAmp +=
                CURRENT_FILTER_ALPHA *
                (measuredCurrent - state.currentAmp);
        }

        state.lastUpdateMs = millis();
        state.healthy = true;
    }
}

void PowerMonitor::begin(PowerState& state)
{
    pinMode(
        Pins::BATTERY_VOLTAGE,
        INPUT_ANALOG
    );

    pinMode(
        Pins::BATTERY_CURRENT,
        INPUT_ANALOG
    );

    analogReadResolution(12);

    delay(20);

    state.currentZeroVoltage =
        calibrateCurrentZero();

    dmaInitialized = initAdcDma();
    transferActive = false;
    transferStartUs = 0;

    state.voltageRaw = 0;
    state.currentRaw = 0;
    state.voltageAdc = 0.0f;
    state.currentAdc = 0.0f;
    state.batteryVoltage = 0.0f;
    state.currentAmp = 0.0f;
    state.lastUpdateMs = dmaInitialized ? millis() : 0;
    state.healthy = dmaInitialized;

    filterInitialized = false;
    lastUpdateUs = micros();
}

void PowerMonitor::update(PowerState& state)
{
    const uint32_t nowUs = micros();

    if (!dmaInitialized)
    {
        state.healthy = false;
        return;
    }

    if (transferActive)
    {
        const uint32_t dmaStatus = DMA2->LISR;
        const bool dmaError =
            (dmaStatus & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0)) != 0U;
        const bool adcOverrun =
            (ADC1->SR & ADC_SR_OVR) != 0U;

        if (dmaError || adcOverrun)
        {
            stopDmaTransfer();
            state.healthy = false;
            return;
        }

        const bool dmaDone =
            (dmaStatus & DMA_LISR_TCIF0) != 0U &&
            DMA2_Stream0->NDTR == 0U;

        if (dmaDone)
        {
            stopDmaTransfer();
            processSamples(state);
            return;
        }

        if (static_cast<uint32_t>(nowUs - transferStartUs) >= DMA_TIMEOUT_US)
        {
            stopDmaTransfer();
            state.healthy = false;
        }
        return;
    }

    if (
        static_cast<uint32_t>(
            nowUs - lastUpdateUs
        ) <
        UPDATE_INTERVAL_US
    )
    {
        return;
    }

    lastUpdateUs = nowUs;

    if (!startDmaBurst(nowUs))
    {
        state.healthy = false;
    }
}
