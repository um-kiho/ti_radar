/**
 * @file    main.c
 * @brief   AWR6843AOP 60GHz 레이더 존재 감지 시스템 - 메인 엔트리
 *
 * 실행 흐름:
 *   1) 시스템 초기화 (클럭, GPIO, UART, DMA)
 *   2) 레이더 설정 및 시작
 *   3) 메인 루프: ADC 인터럽트 → DSP 처리 → 존재 판정 → UART 출력
 *
 * 빌드 환경: TI Code Composer Studio + mmWave SDK
 * 타겟: AWR6843AOP (ARM Cortex-R4F @ 200MHz + C674x DSP)
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "radar_config.h"
#include "data_processing.h"
#include "presence_detection.h"
#include "vital_signs.h"
#include "fall_detection.h"
#include "snore_detection.h"
#include "sleep_staging.h"
#include "uart_comm.h"

/* TI mmWave SDK 헤더 */
#include <ti/common/sys_common.h>
#include <ti/drivers/soc/soc.h>
#include <ti/drivers/esm/esm.h>
#include <ti/drivers/pinmux/pinmux.h>
#include <ti/control/mmwave/mmwave.h>
#include <ti/control/mmwavelink/mmwavelink.h>
#include <ti/drivers/osal/SemaphoreP.h>
#include <ti/drivers/osal/HwiP.h>
#include <ti/drivers/gpio/gpio.h>

/* board_config.c 에서 정의 */
extern void Pinmux_config(void);

/* ──────────────── 전역 상태 ──────────────── */
static RadarChirpConfig_t  g_chirpConfig;
static RadarFrameConfig_t  g_frameConfig;
static PresenceConfig_t    g_presenceConfig;
static PresenceContext_t   g_presenceCtx;
static ProcessingResult_t  g_procResult;
static PresenceResult_t    g_presenceResult;
static VitalSignsContext_t g_vitalCtx;
static VitalSignsResult_t  g_vitalResult;
static ApneaResult_t       g_apneaResult;
static FallContext_t       g_fallCtx;
static FallResult_t        g_fallResult;
static SnoreContext_t      g_snoreCtx;
static SnoreResult_t       g_snoreResult;
static SleepStageContext_t g_sleepCtx;
static SleepStageResult_t  g_sleepResult;

/* 주기적 거리 전송 */
static uint32_t g_rangeReportIntervalMs = RANGE_REPORT_INTERVAL_MS;
static uint32_t g_lastRangeReportMs     = 0;

/* DSP 버퍼: L3 메모리에 배치 */
#pragma DATA_SECTION(g_dspBuffers, ".l3ram")
static DspBuffers_t g_dspBuffers;

static volatile bool g_frameReady   = false;
static volatile bool g_sensorActive = false;

/* ──────────────── 드라이버 핸들 ──────────────── */
static SOC_Handle        g_socHandle = NULL;
static SemaphoreP_Handle g_frameSem  = NULL;

/* GPIO 핀 인덱스 (AWR6843AOP EVM 보드에 맞게 수정 필요) */
#define CONFIG_GPIO_LED_GREEN   SOC_XWR68XX_GPIO_2
#define CONFIG_GPIO_LED_RED     SOC_XWR68XX_GPIO_3

/* ──────────────── GPIO (LED 상태 표시) ──────────────── */

typedef enum {
    LED_OFF = 0,
    LED_PRESENT,     /* 존재: Green LED */
    LED_ABSENT,      /* 부재: Red LED */
    LED_DETECTING    /* 감지중: Amber/Blink */
} LedState_t;

static void GPIO_Init(void)
{
    GPIO_init();
    GPIO_setConfig(CONFIG_GPIO_LED_GREEN, GPIO_CFG_OUTPUT);
    GPIO_setConfig(CONFIG_GPIO_LED_RED,   GPIO_CFG_OUTPUT);
    GPIO_write(CONFIG_GPIO_LED_GREEN, 0U);
    GPIO_write(CONFIG_GPIO_LED_RED,   0U);
}

static void GPIO_SetLED(LedState_t state)
{
    switch (state) {
    case LED_PRESENT:
        GPIO_write(CONFIG_GPIO_LED_GREEN, 1U);
        GPIO_write(CONFIG_GPIO_LED_RED,   0U);
        break;
    case LED_ABSENT:
        GPIO_write(CONFIG_GPIO_LED_GREEN, 0U);
        GPIO_write(CONFIG_GPIO_LED_RED,   1U);
        break;
    case LED_DETECTING:
        GPIO_write(CONFIG_GPIO_LED_GREEN, 1U);
        GPIO_write(CONFIG_GPIO_LED_RED,   1U);
        break;
    default:
        GPIO_write(CONFIG_GPIO_LED_GREEN, 0U);
        GPIO_write(CONFIG_GPIO_LED_RED,   0U);
        break;
    }
}

/* ──────────────── 프레임 인터럽트 핸들러 ──────────────── */

/**
 * ADC 데이터 수집 완료 인터럽트 (DMA 전송 완료)
 * mmWave SDK에서 등록되는 콜백
 */
void FrameComplete_ISR(void)
{
    g_frameReady = true;
    SemaphoreP_post(g_frameSem);
}

/* ──────────────── CLI 명령 처리 ──────────────── */

static void ProcessCommands(void)
{
    uint8_t  payload[64];
    uint16_t payloadLen = 0;

    uint8_t cmd = UART_ProcessRxCommand(payload, &payloadLen);
    if (cmd == 0) return;

    switch (cmd) {
    case MSG_TYPE_CMD_SET_THRESH:
        if (payloadLen >= 8) {
            float macroTh, microTh;
            memcpy(&macroTh, &payload[0], sizeof(float));
            memcpy(&microTh, &payload[4], sizeof(float));
            Presence_SetThresholds(&g_presenceCtx, macroTh, microTh);
        }
        break;

    case MSG_TYPE_CMD_START:
        g_sensorActive = true;
        rlSensorStart(RL_DEVICE_MAP_CASCADED_1);
        break;

    case MSG_TYPE_CMD_STOP:
        g_sensorActive = false;
        rlSensorStop(RL_DEVICE_MAP_CASCADED_1);
        break;

    case MSG_TYPE_CMD_RESET:
        Presence_Reset(&g_presenceCtx);
        VitalSigns_ResetApneaStats(&g_vitalCtx);
        break;

    case MSG_TYPE_CMD_SET_APNEA:
        if (payloadLen >= 4) {
            uint32_t timeoutSec;
            memcpy(&timeoutSec, &payload[0], sizeof(uint32_t));
            VitalSigns_SetApneaTimeout(&g_vitalCtx, timeoutSec);
        }
        break;

    case MSG_TYPE_CMD_SET_RANGE_INTERVAL:
        if (payloadLen >= 4) {
            uint32_t intervalMs;
            memcpy(&intervalMs, &payload[0], sizeof(uint32_t));
            if (intervalMs >= 50U && intervalMs <= 60000U) {
                g_rangeReportIntervalMs = intervalMs;
            }
        }
        break;

    case MSG_TYPE_CMD_FALL_ACK:
        Fall_AcknowledgeAlert(&g_fallCtx);
        break;

    default:
        break;
    }
}

/* ──────────────── 시스템 초기화 ──────────────── */

static void System_Init(void)
{
    int32_t errCode;

    /* 1) SOC 초기화 */
    SOC_Cfg socCfg;
    memset(&socCfg, 0, sizeof(SOC_Cfg));
    socCfg.clockCfg = SOC_SysClock_INIT;
    g_socHandle = SOC_init(&socCfg, &errCode);
    if (g_socHandle == NULL) {
        while (1);  /* SOC 초기화 실패 */
    }

    /* 2) ESM(Error Signaling Module) 초기화 */
    if (ESM_init(0U) < 0) {
        while (1);  /* ESM 초기화 실패 */
    }

    /* 3) Pinmux 설정 */
    Pinmux_config();

    /* 4) GPIO 초기화 */
    GPIO_Init();

    /* 5) 프레임 동기화 세마포어 생성 */
    SemaphoreP_Params semParams;
    SemaphoreP_Params_init(&semParams);
    semParams.mode = SemaphoreP_Mode_BINARY;
    g_frameSem = SemaphoreP_create(0U, &semParams);

    /* 6) UART 초기화 (921600 baud) */
    UART_Comm_Init(UART_BAUD_RATE);

    /* 7) 레이더 설정 초기화 */
    Radar_Config_Init(&g_chirpConfig, &g_frameConfig, &g_presenceConfig);

    /* 8) DSP 버퍼 초기화 */
    DSP_Processing_Init(&g_dspBuffers);

    /* 9) 알고리즘 모듈 초기화 */
    Presence_Init(&g_presenceCtx, &g_presenceConfig);
    VitalSigns_Init(&g_vitalCtx);
    Fall_Init(&g_fallCtx);
    Snore_Init(&g_snoreCtx);
    SleepStage_Init(&g_sleepCtx);

    /* 10) 레이더 하드웨어에 설정 적용 */
    Radar_Config_ApplyToHardware(&g_chirpConfig, &g_frameConfig);
}

/* ──────────────── 메인 루프 ──────────────── */

int main(void)
{
    System_Init();

    /* 센서 시작 */
    g_sensorActive = true;
    rlSensorStart(RL_DEVICE_MAP_CASCADED_1);

    while (1) {
        /* UART 명령 수신 처리 */
        ProcessCommands();

        if (!g_sensorActive) continue;

        /* 프레임 완료 대기 (세마포어 블로킹) */
        SemaphoreP_pend(g_frameSem, SemaphoreP_WAIT_FOREVER);
        if (!g_frameReady) {
            continue;
        }
        g_frameReady = false;

        /* ──── 신호 처리 파이프라인 ──── */
        DSP_ProcessFrame(&g_dspBuffers, &g_procResult);

        /* ──── 존재 감지 판정 ──── */
        Presence_Update(&g_presenceCtx, &g_procResult, &g_presenceResult);

        /* ──── LED 상태 업데이트 ──── */
        if (g_presenceResult.isPresent) {
            GPIO_SetLED(LED_PRESENT);
        } else if (g_presenceResult.state == PRESENCE_STATE_DETECTING) {
            GPIO_SetLED(LED_DETECTING);
        } else {
            GPIO_SetLED(LED_ABSENT);
        }

        /* ──── UART로 결과 전송 ──── */
        UART_SendPresenceResult(&g_presenceResult, g_procResult.frameNumber);

        /* ──── 주기적 거리값 전송 (존재 감지 시) ──── */
        if (g_presenceResult.isPresent) {
            uint32_t nowMs = g_procResult.frameNumber * RADAR_FRAME_PERIOD_MS;
            if ((nowMs - g_lastRangeReportMs) >= g_rangeReportIntervalMs) {
                g_lastRangeReportMs = nowMs;

                float closestRange = 999.0f;
                float closestVel   = 0.0f;
                for (uint16_t i = 0; i < g_procResult.numDetected; i++) {
                    if (g_procResult.points[i].rangeMeter < closestRange) {
                        closestRange = g_procResult.points[i].rangeMeter;
                        closestVel   = g_procResult.points[i].velocityMps;
                    }
                }
                if (g_procResult.numDetected > 0) {
                    UART_SendRangeReport(closestRange, closestVel,
                                         g_procResult.numDetected,
                                         g_procResult.totalEnergy,
                                         g_procResult.frameNumber);
                }
            }
        }

        /* 포인트 클라우드 (검출된 경우만) */
        if (g_procResult.numDetected > 0) {
            UART_SendPointCloud(g_procResult.points, g_procResult.numDetected,
                                g_procResult.frameNumber);
        }

        /* ──── 낙상 감지 (존재 확인 시 매 프레임) ──── */
        if (g_presenceResult.isPresent) {
            bool fallAlert = Fall_Update(&g_fallCtx, &g_procResult, &g_fallResult);
            if (fallAlert) {
                UART_SendFallAlert(&g_fallResult);
            }
        } else {
            Fall_Reset(&g_fallCtx);
        }

        /* ──── 생체 신호 측정 (존재 확인 시만) ──── */
        if (g_presenceResult.isPresent) {
            bool vitalReady = VitalSigns_ProcessFrame(&g_vitalCtx,
                                                       &g_dspBuffers,
                                                       &g_vitalResult);
            if (vitalReady) {
                UART_SendVitalSigns(&g_vitalResult);
            }

            /* ──── 무호흡 감지 (매 프레임) ──── */
            bool apneaAlert = VitalSigns_UpdateApnea(&g_vitalCtx, &g_apneaResult);
            if (apneaAlert) {
                UART_SendApneaAlert(&g_apneaResult);
            }

            /* ──── 코골이 감지 (호흡 파형 입력) ──── */
            bool snoreReady = Snore_Update(&g_snoreCtx,
                                            g_vitalResult.breathWaveform,
                                            &g_snoreResult);
            if (snoreReady && g_snoreResult.isSnoring) {
                UART_SendSnoreStatus(&g_snoreResult);
            }

            /* ──── 수면 단계 판별 (30초 에포크) ──── */
            bool sleepReady = SleepStage_Update(&g_sleepCtx,
                                                 &g_vitalResult,
                                                 vitalReady,
                                                 &g_procResult,
                                                 &g_sleepResult);
            if (sleepReady) {
                UART_SendSleepStage(&g_sleepResult);
            }
        } else {
            VitalSigns_Reset(&g_vitalCtx);
            Snore_Reset(&g_snoreCtx);
            SleepStage_Reset(&g_sleepCtx);
        }
    }

    /* never reached */
    return 0;
}
