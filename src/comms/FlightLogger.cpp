#include "CcmRam.h"
#include "FlightLogger.h"
#include "FlightConfig.h"
#include "GpsReader.h"
#include "NavigationEstimatorConfig.h"
#include "FusionStatus.h"
#include "bsp_sd.h"
#include "ff_gen_drv.h"
#include <semphr.h>
#include <atomic>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace
{
    using namespace FlightLogger;
    constexpr size_t RING_CAPACITY = 4U * 4096U;
    constexpr size_t WRITE_CHUNK_BYTES = 4096U;
    constexpr uint32_t SYNC_INTERVAL_MS = 2500U;
    constexpr uint32_t REMOUNT_COOLDOWN_MS = 2000U;
    constexpr uint32_t SD_DMA_TIMEOUT_MS = 500U;
    constexpr uint32_t SD_READY_TIMEOUT_MS = 500U;

    enum Packet : uint8_t { FMT = 128, FAST, NAV, NFUS, SLOW, PERF, EVT, WAIT, FLOW, FDRP,
                            ALT, ZCTL, GTIM, ZPID, BARO, WIND, DRAG, WVAR, MAG, POS, ZSIG, GVZ, GQL };

    // Append packets to the existing groups in a single enqueue. Never
    // interleave another producer between the two parts of one sample.
#pragma pack(push, 1)
    struct PosRecord {
        Header header; uint32_t timeUs;
        int16_t rollCd, pitchCd, integralXCd, integralYCd;
    };
    struct SigmaRecord {
        Header header; uint32_t timeUs; uint16_t zCm, vzCms;
    };
    struct GpsVzRecord {
        Header header; uint32_t sampleUs, sequence;
        float innovation, ratio; uint8_t result;
    };
    struct ControlRecord {
        Header header; uint32_t timeUs, baroUs, rangeRxUs, rangeUs;
        uint16_t hoverUs; int16_t integralUs10, tiltUs10, correctionUs10;
        uint16_t blend1000; uint8_t sources, clip;
    };
    struct GpsTimeRecord {
        Header header; uint32_t timeUs, receivedUs, sampleUs, sequence;
    };
    struct GpsQualRecord {
        Header header; uint32_t timeUs, vAccMm;
        uint16_t pdop100, qFail, qStrict, homeFlags;
        uint8_t homeProg;
    };
    struct PidRecord {
        Header header; uint32_t timeUs, revision;
        float kpPos, kpVel, kiVel, kdVel, piScale, dScale;
    };
    struct BaroRecord {
        Header header; uint32_t sampleUs, coreUs;
        float measurement, correction, bias, innovation, variance, noise, ratio, gainZ, gainVz;
        uint8_t status;
    };
    struct WindRecord {
        Header header; uint32_t sampleUs; float baroM;
        uint16_t sequence, flags;
        int16_t velocity[3], force[2], bias[2];
        uint16_t rangeMm, baroAge, rangeAge, velocityAge;
        Header drag; uint32_t dragUs;
        int16_t wind[2], angles[3], innovation[2];
        uint16_t ratio[2], gyro, density, sAcc, windowUs, session;
    };
    struct VarianceRecord {
        Header header; uint32_t sampleUs; float x, y;
    };
    struct MagRecord {
        Header header; uint32_t timeUs;
        int16_t mx, my, mz;
        uint16_t errors, norm;
        int16_t errCd;
        uint16_t yawSigCd;
        uint8_t status, flags, reject;
    };
    struct NavBundle { NavRecord base; ControlRecord control; MagRecord mag; PosRecord pos; };
    struct SlowBundle { SlowRecord base; GpsTimeRecord gps; GpsQualRecord qual; };
#pragma pack(pop)
    // Owned by the estimator task. Include clipping between NAV samples.
    uint8_t clipSinceNav = 0, sigmaTick = 0;

    template<size_t N, size_t F, size_t L>
    constexpr Format describe(Packet type, uint8_t length, const char (&name)[N],
                              const char (&format)[F], const char (&labels)[L])
    {
        static_assert(N <= 5 && F <= 17 && L <= 65, "DataFlash FMT field overflow");
        Format r{};
        r.header.type = FMT;
        r.type = type;
        r.length = length;
        for (size_t i=0; i+1<N; ++i) r.name[i] = name[i];
        for (size_t i=0; i+1<F; ++i) r.format[i] = format[i];
        for (size_t i=0; i+1<L; ++i) r.labels[i] = labels[i];
        return r;
    }
    constexpr Format formats[] = {
        describe(FMT, sizeof(Format), "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"),
        describe(FAST, sizeof(FastRecord), "FAST", "IhhhhhhhhhQ",
                 "TimeUS,R,P,Y,Gx,Gy,Gz,Ax,Ay,Az,Out"),
        describe(ALT, sizeof(AltRecord), "ALT", "IiihhhQ", "TimeUS,Alt,TAlt,Vz,TVz,AZ,Cmd"),
        describe(NAV, offsetof(NavRecord, nfus), "NAV", "IiiiihhhhhhhhHBB",
                 "TimeUS,X,Y,TX,TY,VX,VY,TVX,TVY,FX,FY,CX,CY,Range,FQ,RQ"),
        describe(NFUS, sizeof(NavRecord)-offsetof(NavRecord, nfus), "NFUS", "IfihhhhHHHHHHHBB",
                 "TimeUS,HPa,BAlt,Temp,BX,BY,BZ,PS,VS,FR,GR,GV,Fus,Why,AP,PP"),
        describe(SLOW, sizeof(SlowRecord), "SLOW", "IiiiiiiIIBBHHHI",
                 "TimeUS,Lat,Lon,GAlt,VN,VE,VD,HAcc,SAcc,Fix,Sat,GFlg,mV,mA,Lost"),
        describe(PERF, sizeof(PerfRecord), "PERF", "IHHHHBBIIHH",
                 "TimeUS,PPS,Gap,Work,Dt,Idle,SDcpu,Late,Drop,Peak,Wr10"),
        describe(EVT, sizeof(StateRecord), "EVT", "IBBBBIHHhhh",
                 "TimeUS,Code,Arm,AP,PP,StopUS,Mask,Base,CR,CP,CY"),
        describe(WAIT, sizeof(WaitRecord), "WAIT", "IIIHHHBBBB",
                 "TimeUS,WaitMS,Word,Age,Drop,Range,FQ,RQ,Phase,Ctrl"),
        describe(FDRP, sizeof(InputDropRecord), "FDRP", "IIIHHHhBBBB",
                 "TimeUS,Input,RecvUS,Mask,Mm,Age,Skew,FQ,RQ,Phase,Ctrl"),
        describe(FLOW, sizeof(FlowRecord), "FLOW", "IIIIffffffffHhBB",
                 "TimeUS,Seq,Sample,Core,MX,MY,PX,PY,VX,VY,RX,RY,Mm,Skew,Q,St"),
        describe(POS, sizeof(PosRecord), "POS", "Ihhhh", "TimeUS,Roll,Pitch,IX,IY"),
        describe(ZSIG, sizeof(SigmaRecord), "ZSIG", "IHH", "TimeUS,Z,VZ"),
        describe(GVZ, sizeof(GpsVzRecord), "GVZ", "IIffB", "TimeUS,Seq,Inn,Ratio,Result"),
        describe(ZCTL, sizeof(ControlRecord), "ZCTL", "IIIIHhhhHBB",
                 "TimeUS,BarUS,RxUS,RngUS,Hov,Int,Tilt,Corr,Mix,Src,Clip"),
        describe(GTIM, sizeof(GpsTimeRecord), "GTIM", "IIII", "TimeUS,RxUS,GpsUS,Seq"),
        describe(GQL, sizeof(GpsQualRecord), "GQL", "IIHHHHB", "TimeUS,VAcc,PDOP,QFail,QStr,HFlg,HPrg"),
        describe(ZPID, sizeof(PidRecord), "ZPID", "IIffffff", "TimeUS,Rev,KP,VP,VI,VD,PI,D"),
        describe(BARO, sizeof(BaroRecord), "BARO", "IIfffffffffB",
                 "TimeUS,Core,Z,Comp,Bias,Inn,S,R,Ratio,KZ,KV,Status"),
        describe(WIND, offsetof(WindRecord, drag), "WIND", "IfHHhhhhhhhHHHH",
                 "TimeUS,Bar,Seq,Flg,VX,VY,VZ,FX,FY,BX,BY,Rng,BA,RA,VA"),
        describe(DRAG, sizeof(WindRecord)-offsetof(WindRecord, drag), "DRAG", "IhhhhhhhHHHHHHH",
                 "TimeUS,WX,WY,R,P,Y,IX,IY,TX,TY,Gyr,Rho,SA,Win,Sess"),
        describe(WVAR, sizeof(VarianceRecord), "WVAR", "Iff", "TimeUS,VarX,VarY"),
        describe(MAG, sizeof(MagRecord), "MAG", "IhhhHHhHBBB",
                 "TimeUS,MX,MY,MZ,Err,Norm,ErrCd,YSig,St,Flg,Rej"),
    };

    // Only main SRAM is DMA accessible. Keep each in-flight chunk reserved
    // until FatFs returns, so the producers cannot overwrite it during DMA.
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

    // Background starts a session, then SD owns it until the final close.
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

    inline int16_t clampI16(float v, float scale = 1.0f)
    {
        if (!isfinite(v)) return INT16_MIN;
        const float s = v * scale;
        if (s <= -32767.0f) return -32767;
        if (s >= 32767.0f) return 32767;
        return static_cast<int16_t>(lroundf(s));
    }

    inline int32_t clampI32(float v, float scale = 1.0f)
    {
        if (!isfinite(v)) return INT32_MIN;
        const float s = v * scale;
        if (s <= -2147483000.0f) return -2147483000L;
        if (s >= 2147483000.0f) return 2147483000L;
        return static_cast<int32_t>(lroundf(s));
    }

    inline uint16_t clampU16(float v, float scale = 1.0f)
    {
        if (!isfinite(v) || v < 0.0f) return UINT16_MAX;
        const float s = v * scale;
        if (s >= 65534.0f) return 65534U;
        return static_cast<uint16_t>(lroundf(s));
    }

    // Configure ONLY 1-bit SDIO pins: PC8 (D0), PC12 (CK), PD2 (CMD).
    // NEVER touch PC9, PC10 (MTF_TX) or PC11 (MTF_RX)!
    void configureSdio1BitGpio()
    {
        __HAL_RCC_GPIOC_CLK_ENABLE();
        __HAL_RCC_GPIOD_CLK_ENABLE();

        GPIO_InitTypeDef gpio = {};
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_PULLUP;
        // Medium edges are ample for 6.9 MHz and cut GHz harmonics near GNSS L1.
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

        // All IRQs must stay >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)
        // and SDIO_IRQn must preempt DMA2 stream IRQs so HAL state transitions cleanly.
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
        // Stop SDIO_CK while the bus is idle (between 4 KB writes).
        hsd.Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_ENABLE;
        hsd.Init.BusWide = SDIO_BUS_WIDE_1B;
        // DMA2 services the FIFO even when the rate loop preempts the writer.
        hsd.Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE;
        // 48 MHz / (5 + 2) = 6.857 MHz in 1-bit mode. 8 MHz had harmonics
        // inside GPS L1 (197x = 1576.00 MHz) and BeiDou B1I (195x = 1560 MHz).
        hsd.Init.ClockDiv = 5U;

        __HAL_LINKDMA(&hsd, hdmarx, hdmaSdRx);
        __HAL_LINKDMA(&hsd, hdmatx, hdmaSdTx);

        if (HAL_SD_Init(&hsd) != HAL_OK) {
            return false;
        }
        if (HAL_SD_ConfigWideBusOperation(&hsd, SDIO_BUS_WIDE_1B) != HAL_OK) {
            HAL_SD_DeInit(&hsd);
            return false;
        }
        return true;
    }

    DSTATUS sdDiskInitialize(BYTE)
    {
        if (hsd.State == HAL_SD_STATE_READY && HAL_SD_GetCardState(&hsd) == HAL_SD_CARD_TRANSFER) {
            return 0;
        }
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
        if (directDmaOk) {
            return sdReadBlocksDma(reinterpret_cast<uint32_t*>(buff), sector, count) ? RES_OK : RES_ERROR;
        }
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
        if (directDmaOk) {
            return sdWriteBlocksDma(reinterpret_cast<const uint32_t*>(buff), sector, count) ? RES_OK : RES_ERROR;
        }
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
        // Use HAL directly, never the default four-pin BSP init.
        for (uint8_t i=0; i<attempts && cardPresent(); ++i) {
            f_mount(nullptr, sdPath, 0);
            if (hsd.State != HAL_SD_STATE_RESET) HAL_SD_DeInit(&hsd);
            if (i) vTaskDelay(pdMS_TO_TICKS(3U + 2U*i));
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
                    const long index = strtol(name+1, &end, 10);
                    const size_t nameLen = strlen(name);
                    if (index >= nextFileIndex && index < 10000 && end > name+1 &&
                        (*end == '.' || *end == '_') && nameLen >= 4 &&
                        strcasecmp(name + nameLen - 4, ".BIN") == 0)
                        nextFileIndex = uint16_t(index+1);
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

    template<class Record>
    bool enqueue(const Record& record)
    {
        bool queued = false;
        const size_t len = sizeof(record);
        const auto* src = reinterpret_cast<const uint8_t*>(&record);
        // Background and estimator are the only writers. No file I/O,
        // checksums or large block copies inside this critical section.
        taskENTER_CRITICAL();
        // Leave room for the final DISARM/STOP even during a card stall.
        const size_t reserve = std::is_same<Record, StateRecord>::value ? 0 : 2*sizeof(StateRecord);
        if (stage.load() == Capturing) {
            if (RING_CAPACITY-ringUsed >= len+reserve) {
                const size_t first = min(len, RING_CAPACITY-ringWrite);
                memcpy(ringBuffer+ringWrite, src, first);
                if (first < len) memcpy(ringBuffer, src+first, len-first);
                ringWrite = (ringWrite+len) % RING_CAPACITY;
                ringUsed += len;
                if (ringUsed > ringHighWater.load()) ringHighWater = uint16_t(ringUsed);
                ++statRecordsQueued;
                queued = true;
            } else ++statDroppedRecords;
        }
        taskEXIT_CRITICAL();
        return queued;
    }

    void fail(uint8_t code)
    {
        stage = Draining;
        // Keep the error visible. A full card must not create another empty
        // file on every retry while the manual REC request is held.
        writeFailed = true;
        statLastElapsedMs = millis()-statRecordStartMs.load();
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
            // The only short write is the last one. All others are aligned.
            const size_t n = min(available, WRITE_CHUNK_BYTES);
            UINT written = 0;
            const uint32_t start = micros();
            const FRESULT fr = f_write(&logFile, ringBuffer+ringRead, n, &written);
            statWriteMaxUs = max(statWriteMaxUs.load(), uint32_t(micros()-start));
            if (fr != FR_OK || written != n) return fail(fr == FR_OK ? 0xF2 : uint8_t(fr));
            statBytesWritten += written;
            taskENTER_CRITICAL();
            ringRead = (ringRead+n) % RING_CAPACITY;
            ringUsed -= n;
            taskEXIT_CRITICAL();
        }

        if (stage.load() == Draining) {
            // A stop may have arrived after the last available-count read.
            if (ringUsed) return;
            const FRESULT fr = f_close(&logFile); // FatFs syncs before closing.
            fileOpen = false;
            if (fr != FR_OK) return fail(uint8_t(fr));
            statState = RadioProtocol::SD_LOG_READY;
            stage = Idle;
        } else if (uint32_t(millis()-lastSyncMs) >= SYNC_INTERVAL_MS) {
            const uint32_t start = micros();
            const FRESULT fr = f_sync(&logFile);
            statWriteMaxUs = max(statWriteMaxUs.load(), uint32_t(micros()-start));
            if (fr != FR_OK) return fail(uint8_t(fr));
            lastSyncMs = millis();
        }
    }
}

extern "C" DWORD get_fattime(void)
{
    LocalDateTime dt{};
    if (!currentLocalTime(dt)) {
        return (DWORD(2026U - 1980U) << 25) | (DWORD(1U) << 21) | (DWORD(1U) << 16);
    }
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

extern "C" void SDIO_IRQHandler(void)
{
    HAL_SD_IRQHandler(&hsd);
}

extern "C" void DMA2_Stream3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdmaSdRx);
}

extern "C" void DMA2_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdmaSdTx);
}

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

namespace
{
    // RateTask is the sole producer. Pack/scaling work runs in background.
    struct Sample {
        uint32_t timeUs;
        float angles[3], gyro[3], acc[3], alt, targetAlt, vz, targetVz, throttle, motors[4], az;
        int16_t rc[4];
        uint16_t flags;
        bool fast, logAlt;
    };
    constexpr uint8_t SAMPLE_COUNT = 16;
    Sample samples[SAMPLE_COUNT];
    std::atomic<uint8_t> head{0}, tail{0};

    void drainFast()
    {
        while (tail.load() != head.load()) {
            const auto& s = samples[tail.load() % SAMPLE_COUNT];
            if (s.fast) {
                FastRecord r{};
                r.fast.type = FAST;
                r.timeUs = s.timeUs;
                r.rollCd = clampI16(s.angles[0], 100);
                r.pitchCd = clampI16(s.angles[1], 100);
                r.yawCd = clampI16(s.angles[2], 100);
                r.outputs = clampU16(s.throttle) & 0xFFFU;
                for (unsigned i=0; i<3; ++i) {
                    r.gyroDps10[i] = clampI16(s.gyro[i], 10);
                    r.accMg[i] = clampI16(s.acc[i], 1000);
                }
                for (unsigned i=0; i<4; ++i)
                    r.outputs |= uint64_t(clampU16(s.motors[i]) & 0xFFFU) << (12*(i+1));
                enqueue(r);
            }
            if (s.logAlt) {
                AltRecord r{};
                r.header.type = ALT;
                r.timeUs = s.timeUs;
                r.altMm = clampI32(s.alt, 10);
                r.targetAltMm = clampI32(s.targetAlt, 10);
                r.vzMmS = clampI16(s.vz, 10);
                r.targetVzMmS = clampI16(s.targetVz, 10);
                r.verticalAccelCms2 = clampI16(s.az);
                r.commands = uint64_t(s.flags) << 48;
                for (unsigned i=0; i<4; ++i)
                    r.commands |= uint64_t(s.rc[i] & 0xFFFU) << (12*i);
                enqueue(r);
            }
            ++tail;
        }
    }

    void logState(EventCode code, const AppMessages::FlightState& f)
    {
        StateRecord r{};
        r.evt.type = EVT;
        r.timeUs = f.publishedUs;
        r.code = code;
        r.armed = f.drone.altitude.armed;
        r.altPhase = uint8_t(f.drone.altitude.phase);
        r.posPhase = uint8_t(f.drone.position.phase);
        if (code == MOTOR_STOP) {
            r.stopUs = f.motors.lastStopUs;
            r.stopMask = f.motors.lastStopMask;
            r.baseUs = clampU16(f.motors.lastStopBaseUs);
            for (unsigned i=0; i<3; ++i)
                r.correctionUs[i] = clampI16(f.motors.lastStopCorrectionUs[i]);
        }
        enqueue(r);
    }

    void logPerf(const AppMessages::FlightState& f, uint8_t idlePct, uint8_t sdPct, uint16_t gapMs)
    {
        PerfRecord r{};
        r.perf.type = PERF;
        r.perfTimeUs = f.publishedUs;
        r.rcPps = min<uint32_t>(65535, f.drone.radio.packetsPerSecond);
        r.maxGapMs = gapMs;
        r.workMaxUs = min<uint32_t>(65535, f.timing.workMax);
        r.dtMaxUs = min<uint32_t>(65535, f.timing.dtMax);
        r.idlePct = idlePct;
        r.sdPct = sdPct;
        r.late = f.timing.late;
        r.dropped = statDroppedRecords.load();
        r.ringPeak = ringHighWater.load();
        r.writeMaxUs10 = min<uint32_t>(65535, statWriteMaxUs.load()/10U);
        enqueue(r);
    }

    void logSlow(const AppMessages::FlightState& f, const Telemetry::Snapshot& t)
    {
        const auto& s = f.drone;
        const auto& g = s.gps;
        SlowBundle packet{};
        auto& r = packet.base;
        r.slow.type = SLOW;
        r.timeUs = f.publishedUs;
        r.latE7 = g.latE7;
        r.lonE7 = g.lonE7;
        r.altMm = g.altitudeMm;
        r.velMmS[0] = g.velN;
        r.velMmS[1] = g.velE;
        r.velMmS[2] = g.velD;
        r.hAccMm = g.hAccMm;
        r.sAccMmS = g.sAccMmS;
        r.fix = g.fixType;
        r.sats = g.satellites;
        r.gpsFlags = GpsReader::flags(g, millis());
        r.vbatMv = clampU16(s.power.batteryVoltage, 1000);
        r.currMa = clampU16(s.power.currentAmp, 1000);
        r.rcLost = s.radio.lostPacketsTotal;
        auto& timing = packet.gps;
        timing.header.type = GTIM;
        timing.timeUs = f.publishedUs;
        timing.sequence = g.sequence;
        if (g.protocol == 2 && g.epochComplete) {
            timing.receivedUs = g.receivedUs;
            timing.sampleUs = g.receivedUs - NavigationEstimatorConfig::GPS_DELAY_US;
        }
        auto& q = packet.qual;
        q.header.type = GQL;
        q.timeUs = f.publishedUs;
        q.vAccMm = g.vAccMm;
        q.pdop100 = g.pdop100;
        q.qFail = t.gpsQuality.failures;
        q.qStrict = t.gpsQuality.strictFailures;
        q.homeFlags = t.home.flags;
        q.homeProg = t.home.originProgress;
        enqueue(packet);
    }
}

namespace FlightLogger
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
                     uint32_t(millis()-lastMountAttemptMs) >= REMOUNT_COOLDOWN_MS)
                mountCard(3);
        }
    }

    Status status()
    {
        using namespace RadioProtocol;
        Status st{};
        st.bytesWritten = statBytesWritten.load();
        st.recordsQueued = statRecordsQueued.load();
        st.droppedRecords = statDroppedRecords.load();
        st.writeMaxUs = statWriteMaxUs.load();
        st.fileIndex = statFileIndex.load();
        st.ringHighWater = ringHighWater.load();
        st.state = statState.load();
        st.errorCode = statError.load();
        st.recordElapsedMs = stage.load() == Capturing ?
            uint32_t(millis()-statRecordStartMs.load()) : statLastElapsedMs.load();
        if (st.state == SD_LOG_READY || st.state == SD_LOG_RECORDING) st.flags |= SD_FLAG_MOUNTED;
        if (st.state == SD_LOG_RECORDING) {
            st.flags |= SD_FLAG_RECORDING;
            st.flags |= autoSession.load() ? SD_FLAG_AUTO_ARM : SD_FLAG_MANUAL_REQ;
        }
        if (st.state == SD_LOG_ERROR) st.flags |= SD_FLAG_WRITE_ERR;
        if (st.droppedRecords) st.flags |= SD_FLAG_DROP_WARN;
        return st;
    }

    void captureFast(const DroneState& s, uint32_t timeUs, uint8_t eskfMask, bool fast, bool alt)
    {
        if (stage.load() != Capturing) return;
        const uint8_t next = head.load();
        if (uint8_t(next-tail.load()) >= SAMPLE_COUNT) {
            ++statDroppedRecords;
            return;
        }
        const auto& i = s.imu;
        const auto& a = s.altitude;
        const auto& c = s.control;
        Sample& v = samples[next % SAMPLE_COUNT];
        v.timeUs = timeUs;
        v.fast = fast;
        v.logAlt = alt;
        if (fast) {
            v.angles[0] = i.rollDeg; v.angles[1] = i.pitchDeg; v.angles[2] = i.yawDeg;
            v.gyro[0] = i.gyroRollDps; v.gyro[1] = i.gyroPitchDps; v.gyro[2] = i.gyroYawDps;
            v.acc[0] = i.accXg; v.acc[1] = i.accYg; v.acc[2] = i.accZg;
            v.throttle = a.baseThrottleUs;
            memcpy(v.motors, s.esc.motorMicroseconds, sizeof(v.motors));
        }
        if (alt) {
            v.alt = a.altitudeEstimateCm;
            v.targetAlt = a.targetAltitudeCm;
            v.vz = a.verticalVelocityCms;
            v.az = a.verticalAccelerationCms2;
            v.targetVz = a.targetVelocitySmoothedCms;
            v.rc[0] = c.throttleCommand; v.rc[1] = c.rollAngleCd;
            v.rc[2] = c.pitchAngleCd; v.rc[3] = c.yawRateDps10;
            v.flags = a.armed | (c.armSwitchEnabled<<1) | (s.position.requested<<2) |
                (s.position.active<<3) | (a.altitudeHoldActive<<4) | (a.altitudeBraking<<5) |
                (a.autoLandingActive<<6) | (a.altitudeDegraded<<7) | (a.laserHealthy<<8) |
                (a.laserAltitudeAidHealthy<<9) | (i.rawHealthy<<10) | (i.attitudeHealthy<<11) |
                (eskfMask<<12);
        }
        head.store(uint8_t(next+1));
    }

    void update(const AppMessages::FlightState& f, const Telemetry::Snapshot& t, uint8_t idlePct, uint8_t sdPct)
    {
        static uint32_t lastStop = 0, nextSlow = 0, lastGpsUtcMs = 0;
        static uint32_t lastWindow = 0, lastRevision = 0;
        static uint16_t peakGapMs = 0;
        static bool firstPid = true;
        const auto& s = f.drone;
        if (s.gps.utcDateTimeValid && s.gps.utcTimeMs != lastGpsUtcMs) {
            lastGpsUtcMs = s.gps.utcTimeMs;
            const int64_t localSec = unixFromUtc(s.gps.utcYear, s.gps.utcMonth, s.gps.utcDay,
                                                 s.gps.utcHour, s.gps.utcMinute, s.gps.utcSecond) +
                                     LOCAL_UTC_OFFSET_SEC;
            taskENTER_CRITICAL();
            clockBaseUnixSec = localSec;
            clockAnchorMs = s.gps.utcTimeMs;
            clockValid = true;
            taskEXIT_CRITICAL();
        }
        const bool armed = s.altitude.armed;
        const bool ground = !armed && !s.control.armSwitchEnabled;
        const bool manual = ground && s.radio.linkActive && s.radio.sdLogRequested;
        allowMount = ground;
        const bool newStop = f.motors.lastStopUs != lastStop;
        lastStop = f.motors.lastStopUs;
        if (stage.load() == Idle && (armed || manual) &&
            statState.load() == RadioProtocol::SD_LOG_READY) {
            memcpy(ringBuffer, formats, sizeof(formats));
            ringUsed = ringWrite = sizeof(formats);
            ringRead = 0;
            ringHighWater = sizeof(formats);
            statRecordsQueued = 0;
            statDroppedRecords = 0;
            statBytesWritten = 0;
            statWriteMaxUs = 0;
            statRecordStartMs = millis();
            statLastElapsedMs = 0;
            nextSlow = f.publishedUs;
            firstPid = true;
            lastWindow = f.timing.windowEndUs;
            peakGapMs = 0;
            tail = head.load();
            autoSession = armed;
            stage = Capturing;
            logState(armed ? ARM : MANUAL_START, f);
        }
        if (stage.load() != Capturing) return;
        drainFast();
        peakGapMs = max(peakGapMs, s.radio.rcMaxGapMs);
        const bool closing = !armed && (autoSession.load() || !manual);
        if (lastWindow != f.timing.windowEndUs || closing) {
            logPerf(f, idlePct, sdPct, peakGapMs);
            peakGapMs = 0;
            lastWindow = f.timing.windowEndUs;
        }
        if (armed && !autoSession.load()) {
            autoSession = true;
            logState(ARM, f);
        }
        if (newStop) logState(MOTOR_STOP, f);
        if (closing) {
            logState(autoSession.load() ? DISARM : MANUAL_STOP, f);
            statLastElapsedMs = millis()-statRecordStartMs.load();
            stage = Draining;
            return;
        }
        if (int32_t(f.publishedUs-nextSlow) >= 0) {
            nextSlow += 100000U;
            if (int32_t(f.publishedUs-nextSlow) >= 0) nextSlow = f.publishedUs+100000U;
            logSlow(f, t);
        }
        const auto& tune = f.altitudeTuning;
        if (firstPid || tune.revision!=lastRevision) {
            PidRecord pid{};
            pid.header.type = ZPID;
            pid.timeUs = f.publishedUs;
            pid.revision = tune.revision;
            pid.kpPos = tune.kpPos; pid.kpVel = tune.kpVel;
            pid.kiVel = tune.kiVel; pid.kdVel = tune.kdVel;
            pid.piScale = tune.piScale; pid.dScale = tune.dScale;
            if (enqueue(pid)) {
                firstPid = false;
                lastRevision = tune.revision;
            }
        }
    }

    void logNav(const DroneState& s, const NavigationEstimator::Output& est, uint32_t timeUs)
    {
        if (stage.load() != Capturing) return;
        const auto& p = s.position;
        NavBundle packet{};
        auto& r = packet.base;
        r.nav.type = NAV;
        r.nfus.type = NFUS;
        r.timeUs = r.fusionTimeUs = timeUs;
        r.posCm[0] = clampI32(p.positionXCm);
        r.posCm[1] = clampI32(p.positionYCm);
        r.targetCm[0] = p.holdTargetValid ? clampI32(p.targetPositionXCm) : INT32_MIN;
        r.targetCm[1] = p.holdTargetValid ? clampI32(p.targetPositionYCm) : INT32_MIN;
        r.velMmS[0] = clampI16(p.velocityXCms, 10);
        r.velMmS[1] = clampI16(p.velocityYCms, 10);
        r.targetMmS[0] = p.active ? clampI16(p.targetVelocityXSmoothedCms, 10) : INT16_MIN;
        r.targetMmS[1] = p.active ? clampI16(p.targetVelocityYSmoothedCms, 10) : INT16_MIN;
        r.raw[0] = clampI16(p.rawFlowX);
        r.raw[1] = clampI16(p.rawFlowY);
        r.corrected[0] = clampI16(p.correctedFlowX);
        r.corrected[1] = clampI16(p.correctedFlowY);
        r.rangeMm = min<uint32_t>(65535, s.mtf.distanceMm);
        r.flowQ = s.mtf.flowQuality;
        r.rangeQ = s.mtf.rangeQuality;
        r.pressureHpa = s.barometer.pressureFilteredHpa;
        r.baroAltMm = clampI32(s.barometer.altitudeFilteredCm, 10);
        r.tempCd = clampI16(s.barometer.temperatureC, 100);
        for (unsigned i=0; i<3; ++i) r.biasCms2[i] = clampI16(est.nominal.ba[i], 100);
        r.posSigmaCm = clampU16(est.positionSigma, 100);
        r.velSigmaCms = clampU16(est.velocitySigma, 100);
        r.flow100 = clampU16(est.flowRatio, 100);
        r.gpsPos100 = clampU16(est.gpsPosRatio, 100);
        r.gpsVel100 = clampU16(est.gpsVelRatio, 100);
        r.fusionFlags = p.fusionFlags;
        r.reasons = p.fusionReasons;
        r.altPhase = uint8_t(s.altitude.phase);
        r.posPhase = uint8_t(p.phase);
        auto& z = packet.control;
        z.header.type = ZCTL;
        z.timeUs = timeUs;
        z.baroUs = s.barometer.sampleUs;
        z.rangeRxUs = s.mtf.rangeReceivedUs;
        if (s.mtf.lastRangeUpdateMs)
            z.rangeUs = z.rangeRxUs - NavigationEstimatorConfig::RANGE_DELAY_US;
        const auto& a = s.altitude;
        z.hoverUs = clampU16(a.hoverThrottleUs);
        z.integralUs10 = clampI16(a.velocityIntegralUs, 10);
        z.tiltUs10 = clampI16(a.tiltBoostUs, 10);
        z.correctionUs10 = clampI16(a.altitudeCorrectionUs, 10);
        z.blend1000 = clampU16(a.altitudeGainBlend, 1000);
        z.sources = est.altitudeSourceFlags;
        z.clip = clipSinceNav;
        auto& mg = packet.mag;
        const auto hd = NavigationEstimator::headingDiagnostics();
        mg.header.type = MAG;
        mg.timeUs = timeUs;
        mg.mx = s.mag.x; mg.my = s.mag.y; mg.mz = s.mag.z;
        mg.errors = s.mag.errors;
        mg.norm = hd.norm;
        mg.errCd = hd.errCd;
        mg.yawSigCd = hd.yawSigmaCd;
        mg.status = s.mag.status;
        mg.flags = (s.mag.configured ? 1U : 0U) | (s.mag.healthy ? 2U : 0U) |
                   (s.mag.overflow ? 4U : 0U) | (est.headingValid ? 8U : 0U) |
                   ((p.fusionFlags & FusionStatus::HEADING_VALID) ? 16U : 0U);
        mg.reject = hd.reject;
        auto& pos = packet.pos;
        pos.header.type = POS;
        pos.timeUs = timeUs;
        pos.rollCd = clampI16(p.commandedRollDeg, 100);
        pos.pitchCd = clampI16(p.commandedPitchDeg, 100);
        pos.integralXCd = clampI16(p.velocityIntegralXDeg, 100);
        pos.integralYCd = clampI16(p.velocityIntegralYDeg, 100);
        if (enqueue(packet)) clipSinceNav = 0;
        if (sigmaTick == 0) {
            SigmaRecord sig{};
            sig.header.type = ZSIG;
            sig.timeUs = timeUs;
            sig.zCm = clampU16(est.heightSigma, 100);
            sig.vzCms = clampU16(est.verticalVelocitySigma, 100);
            enqueue(sig);
        }
        if (++sigmaTick == 5) sigmaTick = 0;
    }

    static void logWind(const WindTune::Fast& w, const WindTune::Diag& d)
    {
        WindRecord r{};
        r.header.type = WIND; r.drag.type = DRAG;
        r.sampleUs = r.dragUs = w.sampleUs;
        r.baroM = w.baroHeightM;
        r.sequence = w.sequence; r.flags = w.flags;
        memcpy(r.velocity, w.groundVelocityBodyMmS, sizeof(r.velocity));
        memcpy(r.force, w.specificForceMmSS, sizeof(r.force));
        memcpy(r.bias, w.accelBiasMmSS, sizeof(r.bias));
        r.rangeMm = w.rangeVerticalMm;
        r.baroAge = w.baroAge100Us; r.rangeAge = w.rangeAge100Us;
        r.velocityAge = w.velocityAge100Us;
        memcpy(r.wind, w.windWorldMmS, sizeof(r.wind));
        memcpy(r.angles, w.eulerCd, sizeof(r.angles));
        memcpy(r.innovation, d.innovationMmSS, sizeof(r.innovation));
        memcpy(r.ratio, d.testRatioMilli, sizeof(r.ratio));
        r.gyro = w.gyroNormMilliRadS; r.density = w.airDensityMilliKgM3;
        r.sAcc = d.sAccMmS; r.windowUs = d.imuWindowUs; r.session = d.session;
        enqueue(r);
        if (w.sequence & 1U) {
            VarianceRecord v{};
            v.header.type = WVAR;
            v.sampleUs = w.sampleUs;
            v.x = d.windVariance[0]; v.y = d.windVariance[1];
            enqueue(v);
        }
    }

    // Called by the estimator owner, before the next input can replace an event.
    void checkEvents(uint8_t accelClippingMask)
    {
        static bool logging = false;
        static uint32_t baroSequence = 0;
        static uint16_t windSequence = 0;
        const bool capturing = stage.load() == Capturing;
        const auto& b = NavigationEstimator::altitudeFusionDiagnostics();
        const auto& gps = NavigationEstimator::gpsVzDiagnostics();
        static uint32_t prevGpsSequence = 0;
        if (capturing != logging) {
            logging = capturing;
            // Wind logging stays off: it queues extra DRAG events only while SD records.
            windSequence = 0;
            baroSequence = b.sequence;
            sigmaTick = 0;
            clipSinceNav = 0;
        }
        static uint32_t prevWait = 0, prevFlow = 0, prevInput = 0;
        static uint16_t prevDrop = 0;
        const auto d = NavigationEstimator::positionWaitDebug();
        if (capturing) {
            clipSinceNav |= accelClippingMask;
            if (gps.sequence != prevGpsSequence && (gps.sequence || gps.sampleUs)) {
                GpsVzRecord r{};
                r.header.type = GVZ;
                r.sampleUs = gps.sampleUs;
                r.sequence = gps.sequence;
                r.innovation = gps.innovationMps;
                r.ratio = gps.testRatio;
                r.result = gps.result;
                enqueue(r);
            }
            if (b.sequence && b.sequence != baroSequence) {
                baroSequence = b.sequence;
                BaroRecord r{};
                r.header.type = BARO;
                r.sampleUs = b.sampleUs; r.coreUs = b.coreUs;
                r.measurement = b.measurementM; r.correction = b.pressureCorrectionM;
                r.bias = b.after[2]; r.innovation = b.innovationM;
                r.variance = b.variance[2]; r.noise = b.variance[1];
                r.ratio = b.testRatio; r.status = b.status;
                r.gainZ = b.gain[0]; r.gainVz = b.gain[1];
                enqueue(r);
            }
            const auto& w = NavigationEstimator::windTuneSnapshot();
            if (w.sequence != windSequence) {
                windSequence = w.sequence;
                logWind(w, NavigationEstimator::windTuneDiagnostics());
            }
            if (d.waitWord != prevWait && d.waitWord) {
                WaitRecord r{};
                r.wait.type = WAIT;
                r.timeUs = micros();
                r.waitMs = d.waitMs;
                r.word = d.waitWord;
                r.flowAgeMs = d.waitFlowAgeMs;
                r.inputDropMask = d.inputDropMask;
                r.rangeMm = d.rangeMm;
                r.flowQ = d.quality;
                r.rangeQ = d.rangeQuality;
                r.phase = d.waitPhase;
                r.controlFlags = d.waitControlFlags;
                enqueue(r);
            }
            // Rejects before estimator submission have no fusion event.
            // A persistent stale sample is one event, not 500 events/s.
            if (d.inputReceiptUs && d.inputDropMask &&
                (d.inputSequence != prevInput || d.inputDropMask != prevDrop)) {
                InputDropRecord r{};
                r.drop.type = FDRP;
                r.timeUs = micros();
                r.sequence = d.inputSequence;
                r.receiptUs = d.inputReceiptUs;
                r.mask = d.inputDropMask;
                r.rangeMm = d.rangeMm;
                r.ageMs = d.rangeAgeMs;
                r.skewMs = d.rangeSkewMs;
                r.flowQ = d.quality;
                r.rangeQ = d.rangeQuality;
                r.phase = d.phase;
                r.flags = d.controlFlags;
                enqueue(r);
            }
            if (d.eventSequence != prevFlow && d.eventStatus > PosWaitDebug::Accepted) {
                FlowRecord r{};
                r.flow.type = FLOW;
                r.timeUs = micros();
                r.sequence = d.eventSequence;
                r.sampleUs = d.eventSampleUs;
                r.coreUs = d.eventCoreUs;
                memcpy(r.measurement, d.measurement, sizeof(r.measurement));
                memcpy(r.prediction, d.prediction, sizeof(r.prediction));
                memcpy(r.variance, d.variance, sizeof(r.variance));
                memcpy(r.ratio, d.ratio, sizeof(r.ratio));
                r.rangeMm = d.eventRangeMm;
                r.skewMs = d.eventRangeSkewMs;
                r.quality = d.eventQuality;
                r.status = d.eventStatus;
                enqueue(r);
            }
        }
        prevGpsSequence = gps.sequence;
        prevInput = d.inputSequence;
        prevDrop = d.inputDropMask;
        prevWait = d.waitWord;
        prevFlow = d.eventSequence;
        NavigationEstimator::positionWaitDebugQueued(d.eventSequence);
    }
}
