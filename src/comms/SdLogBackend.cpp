#include "CcmRam.h"
#include "SdLogBackend.h"
#include "FlightConfig.h"
#include "RadioProtocol.h"
#include "bsp_sd.h"
#include "ff_gen_drv.h"
#include <semphr.h>
#include <atomic>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace
{
    constexpr size_t RING_CAPACITY = 4U * 4096U;
    constexpr size_t WRITE_CHUNK_BYTES = 4096U;
    constexpr uint32_t SYNC_INTERVAL_MS = 2500U;
    constexpr uint32_t REMOUNT_COOLDOWN_MS = 2000U;
    constexpr uint32_t SD_DMA_TIMEOUT_MS = 500U;
    constexpr uint32_t SD_READY_TIMEOUT_MS = 500U;

    // Only main SRAM is DMA accessible. Keep each in-flight chunk reserved
    // until FatFs returns, so producers cannot overwrite it during DMA.
    alignas(4) uint8_t ringBuffer[RING_CAPACITY];
    alignas(4) uint32_t bounceSector[128];
    FATFS sdFatFs;
    FIL logFile;
    char sdPath[4] = {};
    bool driverLinked = false;
    SD_HandleTypeDef hsd = {};
    DMA_HandleTypeDef hdmaSdRx = {}, hdmaSdTx = {};
    CCM_ZERO StaticSemaphore_t dmaSemStorage;
    SemaphoreHandle_t dmaSem = nullptr;
    volatile uint8_t dmaResult = 0;

    enum Stage : uint8_t { Idle, Capturing, Draining };
    std::atomic<Stage> stage{Idle};
    std::atomic<bool> initialized{false}, allowMount{false};
    std::atomic<uint32_t> statBytesWritten{0}, statRecordsQueued{0}, statDroppedRecords{0};
    std::atomic<uint32_t> statWriteMaxUs{0}, statRecordStartMs{0}, statLastElapsedMs{0};
    std::atomic<uint16_t> statFileIndex{0}, ringHighWater{0};
    std::atomic<uint8_t> statState{RadioProtocol::SD_LOG_NO_CARD}, statError{0};
    std::atomic<bool> autoSession{false};
    size_t ringRead = 0, ringWrite = 0, ringUsed = 0;
    bool fileOpen = false, writeFailed = false;
    uint16_t nextFileIndex = 0;
    uint32_t lastSyncMs = 0, lastMountAttemptMs = 0;

    constexpr int64_t LOCAL_UTC_OFFSET_SEC = 7LL * 3600LL; // Vietnam UTC+7
    int64_t clockBaseUnixSec = 0;
    uint32_t clockAnchorMs = 0;
    bool clockValid = false;

    struct LocalDateTime {
        uint16_t year;
        uint8_t month, day, hour, minute, second;
    };

    int64_t unixFromUtc(uint16_t y, uint8_t m, uint8_t d, uint8_t hh, uint8_t mm, uint8_t ss)
    {
        const int32_t yr = int32_t(y) - (m <= 2U ? 1 : 0);
        const int32_t era = (yr >= 0 ? yr : yr - 399) / 400;
        const uint32_t yoe = uint32_t(yr - era * 400);
        const uint32_t doy = (153U * uint32_t(int32_t(m) + (m > 2U ? -3 : 9)) + 2U) / 5U + d - 1U;
        const uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
        const int64_t days = int64_t(era) * 146097LL + int64_t(doe) - 719468LL;
        return days * 86400LL + int64_t(hh) * 3600LL + int64_t(mm) * 60LL + int64_t(ss);
    }

    LocalDateTime civilFromUnix(int64_t sec)
    {
        int64_t days = sec / 86400LL;
        int64_t rem = sec % 86400LL;
        if (rem < 0) { rem += 86400LL; --days; }
        days += 719468LL;
        const int64_t era = (days >= 0 ? days : days - 146096LL) / 146097LL;
        const uint32_t doe = uint32_t(days - era * 146097LL);
        const uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
        int32_t y = int32_t(yoe) + int32_t(era) * 400;
        const uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
        const uint32_t mp = (5U * doy + 2U) / 153U;
        const uint8_t d = uint8_t(doy - (153U * mp + 2U) / 5U + 1U);
        const uint8_t m = uint8_t(int32_t(mp) + (mp < 10U ? 3 : -9));
        y += (m <= 2U ? 1 : 0);
        return LocalDateTime{
            uint16_t(y), m, d,
            uint8_t(rem / 3600LL),
            uint8_t((rem % 3600LL) / 60LL),
            uint8_t(rem % 60LL)
        };
    }

    bool currentLocalTime(LocalDateTime& out)
    {
        int64_t baseSec = 0;
        uint32_t anchorMs = 0;
        bool valid = false;
        taskENTER_CRITICAL();
        valid = clockValid;
        baseSec = clockBaseUnixSec;
        anchorMs = clockAnchorMs;
        taskEXIT_CRITICAL();
        if (!valid) return false;
        const uint32_t elapsedSec = uint32_t(millis() - anchorMs) / 1000U;
        out = civilFromUnix(baseSec + int64_t(elapsedSec));
        return out.year >= 2025U && out.year <= 2099U;
    }

    bool cardPresent() { return digitalRead(Pins::SD_DETECT) == SD_DETECT_LEVEL; }

    // Configure ONLY 1-bit SDIO pins: PC8 (D0), PC12 (CK), PD2 (CMD).
    // NEVER touch PC9, PC10 (MTF_TX) or PC11 (MTF_RX)!
    void configureSdio1BitGpio()
    {
        __HAL_RCC_GPIOC_CLK_ENABLE();
        __HAL_RCC_GPIOD_CLK_ENABLE();

        GPIO_InitTypeDef gpio = {};
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;
        gpio.Alternate = GPIO_AF12_SDIO;

        gpio.Pin = GPIO_PIN_8;
        HAL_GPIO_Init(GPIOC, &gpio);

        gpio.Pin = GPIO_PIN_2;
        HAL_GPIO_Init(GPIOD, &gpio);

        gpio.Pin = GPIO_PIN_12;
        HAL_GPIO_Init(GPIOC, &gpio);
    }

    bool configureSdioDmaStream(DMA_HandleTypeDef& hdma, DMA_Stream_TypeDef* instance, uint32_t direction)
    {
        hdma.Instance = instance;
        hdma.Init.Channel = DMA_CHANNEL_4;
        hdma.Init.Direction = direction;
        hdma.Init.PeriphInc = DMA_PINC_DISABLE;
        hdma.Init.MemInc = DMA_MINC_ENABLE;
        hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
        hdma.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
        hdma.Init.Mode = DMA_PFCTRL;
        hdma.Init.Priority = DMA_PRIORITY_HIGH;
        hdma.Init.FIFOMode = DMA_FIFOMODE_ENABLE;
        hdma.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
        hdma.Init.MemBurst = DMA_MBURST_INC4;
        hdma.Init.PeriphBurst = DMA_PBURST_INC4;
        HAL_DMA_DeInit(&hdma);
        return HAL_DMA_Init(&hdma) == HAL_OK;
    }

    bool waitCardTransferReady(uint32_t timeoutMs)
    {
        const uint32_t startMs = millis();
        while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER) {
            if (uint32_t(millis() - startMs) >= timeoutMs) return false;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        return true;
    }

    bool sdReadBlocksDma(uint32_t* alignedSramBuf, uint32_t sector, uint32_t count)
    {
        if (!cardPresent() || !waitCardTransferReady(SD_READY_TIMEOUT_MS)) return false;
        if (!configureSdioDmaStream(hdmaSdRx, DMA2_Stream3, DMA_PERIPH_TO_MEMORY)) return false;
        __HAL_LINKDMA(&hsd, hdmarx, hdmaSdRx);

        xSemaphoreTake(dmaSem, 0);
        dmaResult = 0;
        if (HAL_SD_ReadBlocks_DMA(&hsd, reinterpret_cast<uint8_t*>(alignedSramBuf), sector, count) != HAL_OK) {
            HAL_SD_Abort(&hsd);
            return false;
        }
        if (xSemaphoreTake(dmaSem, pdMS_TO_TICKS(SD_DMA_TIMEOUT_MS)) != pdTRUE || dmaResult != 1U) {
            HAL_SD_Abort(&hsd);
            return false;
        }
        return waitCardTransferReady(SD_READY_TIMEOUT_MS);
    }

    bool sdWriteBlocksDma(const uint32_t* alignedSramBuf, uint32_t sector, uint32_t count)
    {
        if (!cardPresent() || !waitCardTransferReady(SD_READY_TIMEOUT_MS)) return false;
        if (!configureSdioDmaStream(hdmaSdTx, DMA2_Stream6, DMA_MEMORY_TO_PERIPH)) return false;
        __HAL_LINKDMA(&hsd, hdmatx, hdmaSdTx);

        xSemaphoreTake(dmaSem, 0);
        dmaResult = 0;
        if (HAL_SD_WriteBlocks_DMA(&hsd, const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(alignedSramBuf)),
                                   sector, count) != HAL_OK) {
            HAL_SD_Abort(&hsd);
            return false;
        }
        if (xSemaphoreTake(dmaSem, pdMS_TO_TICKS(SD_DMA_TIMEOUT_MS)) != pdTRUE || dmaResult != 1U) {
            HAL_SD_Abort(&hsd);
            return false;
        }
        return waitCardTransferReady(SD_READY_TIMEOUT_MS);
    }

    bool initSdio1BitHardware()
    {
        __HAL_RCC_DMA2_CLK_ENABLE();
        __HAL_RCC_SDIO_CLK_ENABLE();
        configureSdio1BitGpio();

        HAL_NVIC_SetPriority(SDIO_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(SDIO_IRQn);
        HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 7, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
        HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 7, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

        if (!configureSdioDmaStream(hdmaSdRx, DMA2_Stream3, DMA_PERIPH_TO_MEMORY)) return false;
        if (!configureSdioDmaStream(hdmaSdTx, DMA2_Stream6, DMA_MEMORY_TO_PERIPH)) return false;

        hsd = {};
        hsd.Instance = SDIO;
        hsd.Init.ClockEdge = SDIO_CLOCK_EDGE_RISING;
        hsd.Init.ClockBypass = SDIO_CLOCK_BYPASS_DISABLE;
        hsd.Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_ENABLE;
        hsd.Init.BusWide = SDIO_BUS_WIDE_1B;
        hsd.Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE;
        // 48 MHz / (5 + 2) = 6.857 MHz in 1-bit mode (avoids GPS L1 / BeiDou B1I harmonics).
        hsd.Init.ClockDiv = 5U;

        __HAL_LINKDMA(&hsd, hdmarx, hdmaSdRx);
        __HAL_LINKDMA(&hsd, hdmatx, hdmaSdTx);

        if (HAL_SD_Init(&hsd) != HAL_OK) return false;
        if (HAL_SD_ConfigWideBusOperation(&hsd, SDIO_BUS_WIDE_1B) != HAL_OK) {
            HAL_SD_DeInit(&hsd);
            return false;
        }
        return true;
    }

    DSTATUS sdDiskInitialize(BYTE)
    {
        if (hsd.State == HAL_SD_STATE_READY && HAL_SD_GetCardState(&hsd) == HAL_SD_CARD_TRANSFER)
            return 0;
        return initSdio1BitHardware() ? 0 : STA_NOINIT;
    }

    DSTATUS sdDiskStatus(BYTE)
    {
        return (hsd.State != HAL_SD_STATE_RESET) ? 0 : STA_NOINIT;
    }

    DRESULT sdDiskRead(BYTE, BYTE* buff, DWORD sector, UINT count)
    {
        const uintptr_t addr = reinterpret_cast<uintptr_t>(buff);
        const bool directDmaOk = ((addr & 3U) == 0U) && addr >= 0x20000000UL && addr < 0x20020000UL;
        if (directDmaOk)
            return sdReadBlocksDma(reinterpret_cast<uint32_t*>(buff), sector, count) ? RES_OK : RES_ERROR;
        for (UINT i = 0; i < count; ++i) {
            if (!sdReadBlocksDma(bounceSector, sector + i, 1U)) return RES_ERROR;
            memcpy(buff + (i * 512U), bounceSector, 512U);
        }
        return RES_OK;
    }

    DRESULT sdDiskWrite(BYTE, const BYTE* buff, DWORD sector, UINT count)
    {
        const uintptr_t addr = reinterpret_cast<uintptr_t>(buff);
        const bool directDmaOk = ((addr & 3U) == 0U) && addr >= 0x20000000UL && addr < 0x20020000UL;
        if (directDmaOk)
            return sdWriteBlocksDma(reinterpret_cast<const uint32_t*>(buff), sector, count) ? RES_OK : RES_ERROR;
        for (UINT i = 0; i < count; ++i) {
            memcpy(bounceSector, buff + (i * 512U), 512U);
            if (!sdWriteBlocksDma(bounceSector, sector + i, 1U)) return RES_ERROR;
        }
        return RES_OK;
    }

    DRESULT sdDiskIoctl(BYTE, BYTE cmd, void* buff)
    {
        if (hsd.State == HAL_SD_STATE_RESET) return RES_NOTRDY;
        HAL_SD_CardInfoTypeDef info = {};
        switch (cmd) {
        case CTRL_SYNC:
            return waitCardTransferReady(SD_READY_TIMEOUT_MS) ? RES_OK : RES_ERROR;
        case GET_SECTOR_COUNT:
            if (HAL_SD_GetCardInfo(&hsd, &info) != HAL_OK) return RES_ERROR;
            *static_cast<DWORD*>(buff) = info.LogBlockNbr;
            return RES_OK;
        case GET_SECTOR_SIZE:
            *static_cast<WORD*>(buff) = 512U;
            return RES_OK;
        case GET_BLOCK_SIZE:
            if (HAL_SD_GetCardInfo(&hsd, &info) != HAL_OK) return RES_ERROR;
            *static_cast<DWORD*>(buff) = info.LogBlockSize / 512U;
            return RES_OK;
        default:
            return RES_PARERR;
        }
    }

    const Diskio_drvTypeDef kSdDmaDriver = {
        sdDiskInitialize,
        sdDiskStatus,
        sdDiskRead,
        sdDiskWrite,
        sdDiskIoctl
    };

    void mountCard(uint8_t attempts)
    {
        lastMountAttemptMs = millis();
        if (!driverLinked) {
            driverLinked = FATFS_LinkDriver(&kSdDmaDriver, sdPath) == 0;
            if (!driverLinked) {
                statError = 0xF1;
                statState = RadioProtocol::SD_LOG_ERROR;
                return;
            }
        }
        FRESULT fr = FR_NOT_READY;
        for (uint8_t i = 0; i < attempts && cardPresent(); ++i) {
            f_mount(nullptr, sdPath, 0);
            if (hsd.State != HAL_SD_STATE_RESET) HAL_SD_DeInit(&hsd);
            if (i) vTaskDelay(pdMS_TO_TICKS(3U + 2U * i));
            if (!initSdio1BitHardware()) continue;
            fr = f_mount(&sdFatFs, sdPath, 1);
            if (fr == FR_OK) {
                DIR dir{};
                FILINFO info{};
                nextFileIndex = 0;
                fr = f_opendir(&dir, sdPath);
                if (fr != FR_OK) break;
                while ((fr = f_readdir(&dir, &info)) == FR_OK && info.fname[0]) {
                    const char* name = info.fname;
                    if (name[0] != 'F' && name[0] != 'f') continue;
                    char* end;
                    const long index = strtol(name + 1, &end, 10);
                    const size_t nameLen = strlen(name);
                    if (index >= nextFileIndex && index < 10000 && end > name + 1 &&
                        (*end == '.' || *end == '_') && nameLen >= 4 &&
                        strcasecmp(name + nameLen - 4, ".BIN") == 0)
                        nextFileIndex = uint16_t(index + 1);
                }
                f_closedir(&dir);
                if (fr != FR_OK) break;
                statError = 0;
                statFileIndex = nextFileIndex;
                statState = RadioProtocol::SD_LOG_READY;
                return;
            }
        }
        statError = uint8_t(fr);
        statState = RadioProtocol::SD_LOG_ERROR;
    }

    void fail(uint8_t code)
    {
        stage = Draining;
        writeFailed = true;
        statLastElapsedMs = millis() - statRecordStartMs.load();
        statError = code;
        statState = RadioProtocol::SD_LOG_ERROR;
        if (fileOpen && cardPresent()) f_close(&logFile);
        fileOpen = false;
        stage = Idle;
    }

    void serviceFile()
    {
        if (!fileOpen) {
            if (nextFileIndex >= 10000) return fail(0xF3);
            char name[32];
            LocalDateTime dt{};
            if (currentLocalTime(dt)) {
                snprintf(name, sizeof(name), "F%03u_%04u%02u%02u_%02u%02u%02u.BIN",
                         unsigned(nextFileIndex),
                         unsigned(dt.year), unsigned(dt.month), unsigned(dt.day),
                         unsigned(dt.hour), unsigned(dt.minute), unsigned(dt.second));
            } else {
                snprintf(name, sizeof(name), "F%03u.BIN", unsigned(nextFileIndex));
            }
            const FRESULT fr = f_open(&logFile, name, FA_CREATE_NEW | FA_WRITE);
            if (fr != FR_OK) return fail(uint8_t(fr));
            statFileIndex = nextFileIndex++;
            fileOpen = true;
            lastSyncMs = millis();
            statState = RadioProtocol::SD_LOG_RECORDING;
        }

        for (;;) {
            taskENTER_CRITICAL();
            const bool closing = stage.load() == Draining;
            const size_t available = ringUsed;
            taskEXIT_CRITICAL();
            if (!available || (!closing && available < WRITE_CHUNK_BYTES)) break;
            const size_t n = min(available, WRITE_CHUNK_BYTES);
            UINT written = 0;
            const uint32_t start = micros();
            const FRESULT fr = f_write(&logFile, ringBuffer + ringRead, n, &written);
            statWriteMaxUs = max(statWriteMaxUs.load(), uint32_t(micros() - start));
            if (fr != FR_OK || written != n) return fail(fr == FR_OK ? 0xF2 : uint8_t(fr));
            statBytesWritten += written;
            taskENTER_CRITICAL();
            ringRead = (ringRead + n) % RING_CAPACITY;
            ringUsed -= n;
            taskEXIT_CRITICAL();
        }

        if (stage.load() == Draining) {
            if (ringUsed) return;
            const FRESULT fr = f_close(&logFile);
            fileOpen = false;
            if (fr != FR_OK) return fail(uint8_t(fr));
            statState = RadioProtocol::SD_LOG_READY;
            stage = Idle;
        } else if (uint32_t(millis() - lastSyncMs) >= SYNC_INTERVAL_MS) {
            const uint32_t start = micros();
            const FRESULT fr = f_sync(&logFile);
            statWriteMaxUs = max(statWriteMaxUs.load(), uint32_t(micros() - start));
            if (fr != FR_OK) return fail(uint8_t(fr));
            lastSyncMs = millis();
        }
    }
}

extern "C" DWORD get_fattime(void)
{
    LocalDateTime dt{};
    if (!currentLocalTime(dt))
        return (DWORD(2026U - 1980U) << 25) | (DWORD(1U) << 21) | (DWORD(1U) << 16);
    const uint16_t yr = dt.year < 1980U ? 1980U : (dt.year > 2107U ? 2107U : dt.year);
    return (DWORD(yr - 1980U) << 25) |
           (DWORD(dt.month & 0x0FU) << 21) |
           (DWORD(dt.day & 0x1FU) << 16) |
           (DWORD(dt.hour & 0x1FU) << 11) |
           (DWORD(dt.minute & 0x3FU) << 5) |
           (DWORD((dt.second / 2U) & 0x1FU));
}

// Protect PC9, PC10 (MTF_TX), PC11 (MTF_RX) even if STM32SD weak hooks are ever referenced.
extern "C" void BSP_SD_MspInit(SD_HandleTypeDef*, void*)
{
    __HAL_RCC_SDIO_CLK_ENABLE();
    configureSdio1BitGpio();
}

extern "C" void BSP_SD_MspDeInit(SD_HandleTypeDef*, void*)
{
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_8 | GPIO_PIN_12);
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_2);
    __HAL_RCC_SDIO_CLK_DISABLE();
}

extern "C" void SDIO_IRQHandler(void) { HAL_SD_IRQHandler(&hsd); }
extern "C" void DMA2_Stream3_IRQHandler(void) { HAL_DMA_IRQHandler(&hdmaSdRx); }
extern "C" void DMA2_Stream6_IRQHandler(void) { HAL_DMA_IRQHandler(&hdmaSdTx); }

extern "C" void HAL_SD_TxCpltCallback(SD_HandleTypeDef* h)
{
    if (h != &hsd || !dmaSem) return;
    dmaResult = 1U;
    BaseType_t higher = pdFALSE;
    xSemaphoreGiveFromISR(dmaSem, &higher);
    portYIELD_FROM_ISR(higher);
}

extern "C" void HAL_SD_RxCpltCallback(SD_HandleTypeDef* h)
{
    if (h != &hsd || !dmaSem) return;
    dmaResult = 1U;
    BaseType_t higher = pdFALSE;
    xSemaphoreGiveFromISR(dmaSem, &higher);
    portYIELD_FROM_ISR(higher);
}

extern "C" void HAL_SD_ErrorCallback(SD_HandleTypeDef* h)
{
    if (h != &hsd || !dmaSem) return;
    dmaResult = 2U;
    BaseType_t higher = pdFALSE;
    xSemaphoreGiveFromISR(dmaSem, &higher);
    portYIELD_FROM_ISR(higher);
}

namespace SdLogBackend
{
    bool begin()
    {
        pinMode(Pins::SD_DETECT, INPUT_PULLUP);
        dmaSem = xSemaphoreCreateBinaryStatic(&dmaSemStorage);
        configASSERT(dmaSem);
        if (cardPresent()) mountCard(3);
        initialized = true;
        return statState.load() == RadioProtocol::SD_LOG_READY;
    }

    void taskLoop()
    {
        using namespace RadioProtocol;
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(10));
            if (!initialized.load()) continue;
            if (!cardPresent()) {
                if (statState.load() != SD_LOG_NO_CARD) {
                    statState = SD_LOG_NO_CARD;
                    stage = Idle;
                    fileOpen = writeFailed = false;
                    if (driverLinked) f_mount(nullptr, sdPath, 0);
                    statError = 0;
                    lastMountAttemptMs = millis();
                }
                continue;
            }
            if (stage.load() != Idle) serviceFile();
            else if (!writeFailed && allowMount.load() && statState.load() != SD_LOG_READY &&
                     uint32_t(millis() - lastMountAttemptMs) >= REMOUNT_COOLDOWN_MS)
                mountCard(3);
        }
    }

    FlightLogger::Status status()
    {
        using namespace RadioProtocol;
        FlightLogger::Status st{};
        st.bytesWritten = statBytesWritten.load();
        st.recordsQueued = statRecordsQueued.load();
        st.droppedRecords = statDroppedRecords.load();
        st.writeMaxUs = statWriteMaxUs.load();
        st.fileIndex = statFileIndex.load();
        st.ringHighWater = ringHighWater.load();
        st.state = statState.load();
        st.errorCode = statError.load();
        st.recordElapsedMs = stage.load() == Capturing
            ? uint32_t(millis() - statRecordStartMs.load())
            : statLastElapsedMs.load();
        if (st.state == SD_LOG_READY || st.state == SD_LOG_RECORDING) st.flags |= SD_FLAG_MOUNTED;
        if (st.state == SD_LOG_RECORDING) {
            st.flags |= SD_FLAG_RECORDING;
            st.flags |= autoSession.load() ? SD_FLAG_AUTO_ARM : SD_FLAG_MANUAL_REQ;
        }
        if (st.state == SD_LOG_ERROR) st.flags |= SD_FLAG_WRITE_ERR;
        if (st.droppedRecords) st.flags |= SD_FLAG_DROP_WARN;
        return st;
    }

    bool isCapturing() { return stage.load() == Capturing; }
    bool isAutoSession() { return autoSession.load(); }
    void promoteToAutoSession() { autoSession = true; }
    bool canStartSession()
    {
        return stage.load() == Idle && statState.load() == RadioProtocol::SD_LOG_READY;
    }

    void startSession(const void* headerBytes, size_t headerLen, bool autoArm)
    {
        memcpy(ringBuffer, headerBytes, headerLen);
        ringUsed = ringWrite = headerLen;
        ringRead = 0;
        ringHighWater = uint16_t(headerLen);
        statRecordsQueued = 0;
        statDroppedRecords = 0;
        statBytesWritten = 0;
        statWriteMaxUs = 0;
        statRecordStartMs = millis();
        statLastElapsedMs = 0;
        autoSession = autoArm;
        stage = Capturing;
    }

    void stopSession()
    {
        statLastElapsedMs = millis() - statRecordStartMs.load();
        stage = Draining;
    }

    void setAllowMount(bool allow) { allowMount = allow; }

    void setUtcClock(uint16_t year, uint8_t month, uint8_t day,
                     uint8_t hour, uint8_t minute, uint8_t second, uint32_t anchorMs)
    {
        const int64_t localSec = unixFromUtc(year, month, day, hour, minute, second) + LOCAL_UTC_OFFSET_SEC;
        taskENTER_CRITICAL();
        clockBaseUnixSec = localSec;
        clockAnchorMs = anchorMs;
        clockValid = true;
        taskEXIT_CRITICAL();
    }

    bool enqueueBytes(const void* data, size_t len, size_t reserveBytes)
    {
        bool queued = false;
        const auto* src = static_cast<const uint8_t*>(data);
        taskENTER_CRITICAL();
        if (stage.load() == Capturing) {
            if (RING_CAPACITY - ringUsed >= len + reserveBytes) {
                const size_t first = min(len, RING_CAPACITY - ringWrite);
                memcpy(ringBuffer + ringWrite, src, first);
                if (first < len) memcpy(ringBuffer, src + first, len - first);
                ringWrite = (ringWrite + len) % RING_CAPACITY;
                ringUsed += len;
                if (ringUsed > ringHighWater.load()) ringHighWater = uint16_t(ringUsed);
                ++statRecordsQueued;
                queued = true;
            } else {
                ++statDroppedRecords;
            }
        }
        taskEXIT_CRITICAL();
        return queued;
    }

    void recordFastQueueDrop() { ++statDroppedRecords; }

    void perfCounters(uint32_t& dropped, uint16_t& ringPeak, uint32_t& writeMaxUs)
    {
        dropped = statDroppedRecords.load();
        ringPeak = ringHighWater.load();
        writeMaxUs = statWriteMaxUs.load();
    }
}
