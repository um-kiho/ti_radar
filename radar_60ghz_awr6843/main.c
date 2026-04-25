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
#include "people_tracking.h"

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
static TrackingContext_t   g_trackCtx;
static TrackingResult_t    g_trackResult;
static FallContext_t       g_perPersonFallCtx[TRACKING_MAX_PERSONS];
static FallResult_t        g_perPersonFallResult[TRACKING_MAX_PERSONS];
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

/* AOP EVM: DS3=GPIO_2(녹색), DS2=GPIO_3(적색) — mmw Out_of_Box AOP와 동일 */
#define CONFIG_GPIO_LED_GREEN   SOC_XWR68XX_GPIO_2
#define CONFIG_GPIO_LED_RED     SOC_XWR68XX_GPIO_3

/* ──────────────── GPIO (LED 상태 표시) ──────────────── */

typedef enum {
    LED_OFF = 0,
    LED_PRESENT,     /* 존재: LED ON */
    LED_ABSENT,      /* 부재: LED OFF */
    LED_DETECTING    /* 감지중: 500ms ON/OFF 블링크 */
} LedState_t;

#define LED_BLINK_PERIOD_MS       500U
#define LED_ABSENT_BLINK_PERIOD_MS 1000U

static void Leds_ApplyLevels(uint32_t greenLevel, uint32_t redLevel)
{
    GPIO_write(CONFIG_GPIO_LED_GREEN, greenLevel);
    GPIO_write(CONFIG_GPIO_LED_RED, redLevel);
}

/**
 * mmw 데모와 동일: GPIO_init() 후 Pinmux, 그 다음 setConfig.
 * 부팅 직후 녹/적 교번 점등으로 극성·핀 오류를 줄임.
 */
static void Board_BringupLedsAfterPinmux(void)
{
    GPIO_setConfig(CONFIG_GPIO_LED_GREEN, GPIO_CFG_OUTPUT);
    GPIO_setConfig(CONFIG_GPIO_LED_RED, GPIO_CFG_OUTPUT);

    for (uint32_t n = 0U; n < 8U; n++) {
        Leds_ApplyLevels(1U, 0U);
        for (volatile uint32_t d = 0U; d < 2500000U; d++) { }
        Leds_ApplyLevels(0U, 1U);
        for (volatile uint32_t d = 0U; d < 2500000U; d++) { }
    }
    Leds_ApplyLevels(1U, 1U);
}

static void Board_InitGpioAndPinmuxForLeds(void)
{
    GPIO_init();
    Pinmux_config();
    Board_BringupLedsAfterPinmux();
}

/**
 * @param state   LED 상태
 * @param nowMs   현재 시각 (ms) - LED_DETECTING 블링크 타이밍에 사용
 */
static void GPIO_SetLED(LedState_t state, uint32_t nowMs)
{
    switch (state) {
    case LED_PRESENT:
        Leds_ApplyLevels(1U, 1U);
        break;
    case LED_DETECTING:
    {
        uint32_t phase = (nowMs / LED_BLINK_PERIOD_MS) & 1U;
        uint32_t lvl = phase ? 0U : 1U;
        Leds_ApplyLevels(lvl, lvl);
        break;
    }
    case LED_ABSENT:
    default:
        /* 완전 소등이면 “부팅 실패”와 구분 어려움 → 느린 점멸로 동작 유지 표시 */
    {
        uint32_t phase = (nowMs / LED_ABSENT_BLINK_PERIOD_MS) & 1U;
        uint32_t lvl = phase ? 0U : 1U;
        Leds_ApplyLevels(lvl, lvl);
        break;
    }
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
    int32_t esmStatus;

    /* TI xWR68xx MSS 부트 순서는 SDK 데모(mmw / Out_of_Box AOP)와 동일하게 맞춤.
     * 특히 보안 디바이스에서는 LOGGER(UART) 방화벽 해제와 BSS 전원 안정화 대기가 없으면
     * UART가 전혀 동작하지 않을 수 있음. */

    /* 1) ESM — SOC보다 먼저 (SDK main.c와 동일) */
    esmStatus = ESM_init(0U);

    /* 2) SOC (MPU·DSS 설정 포함) */
    SOC_Cfg socCfg;
    memset(&socCfg, 0, sizeof(SOC_Cfg));
    socCfg.clockCfg = SOC_SysClock_INIT;
    socCfg.mpuCfg   = SOC_MPUCfg_CONFIG;
    socCfg.dssCfg   = SOC_DSSCfg_UNHALT;

    g_socHandle = SOC_init(&socCfg, &errCode);
    if (g_socHandle == NULL) {
        Board_InitGpioAndPinmuxForLeds();
        while (1) {
            Leds_ApplyLevels(1U, 1U);
            for (volatile uint32_t d = 0U; d < 800000U; d++) { }
            Leds_ApplyLevels(0U, 0U);
            for (volatile uint32_t d = 0U; d < 800000U; d++) { }
        }
    }

    /* 2-b) BSS 대기 전: GPIO 드라이버→Pinmux(TI 순서)→LED 부팅 패턴 */
    Board_InitGpioAndPinmuxForLeds();

    /* 3) BSS 전원 안정화 대기 (mmw demo 필수) */
    if (SOC_waitBSSPowerUp(g_socHandle, &errCode) < 0) {
        while (1) {
            Leds_ApplyLevels(1U, 1U);
            SOC_microDelay(80000U);
            Leds_ApplyLevels(0U, 0U);
            SOC_microDelay(80000U);
            Leds_ApplyLevels(1U, 1U);
            SOC_microDelay(80000U);
            Leds_ApplyLevels(0U, 0U);
            SOC_microDelay(500000U);
        }
    }

    /* 4) 보안 칩이면 UART(LOGGER) 방화벽 해제 */
    if (SOC_isSecureDevice(g_socHandle, &errCode)) {
        (void)SOC_controlSecureFirewall(g_socHandle,
            (uint32_t)(SOC_SECURE_FIREWALL_JTAG | SOC_SECURE_FIREWALL_LOGGER),
            SOC_SECURE_FIREWALL_DISABLE,
            &errCode);
    }

    /* 5) Pinmux/GPIO는 2-b에서 이미 수행 */

    if (esmStatus < 0) {
        while (1) {
            Leds_ApplyLevels(1U, 1U);
            SOC_microDelay(120000U);
            Leds_ApplyLevels(0U, 0U);
            SOC_microDelay(120000U);
            Leds_ApplyLevels(1U, 1U);
            SOC_microDelay(120000U);
            Leds_ApplyLevels(0U, 0U);
            SOC_microDelay(700000U);
        }
    }

    /* 6) 프레임 동기화 세마포어 생성 */
    SemaphoreP_Params semParams;
    SemaphoreP_Params_init(&semParams);
    semParams.mode = SemaphoreP_Mode_BINARY;
    g_frameSem = SemaphoreP_create(0U, &semParams);

    /* 7) UART 초기화 (UART_BAUD_RATE, include/uart_comm.h 참고) */
    if (!UART_Comm_Init(UART_BAUD_RATE)) {
        /* UART open 실패: LED 빠른 점멸로 오류 상태 표시 */
        while (1) {
            Leds_ApplyLevels(1U, 1U);
            SOC_microDelay(100000U);
            Leds_ApplyLevels(0U, 0U);
            SOC_microDelay(100000U);
        }
    }

    const char startMsg[] = "\r\n=== radar_60ghz_awr6843 started ===\r\n";
    UART_SendRawBytesPolling((const uint8_t *)startMsg, sizeof(startMsg) - 1);

    /* 8) 레이더 설정 초기화 */
    Radar_Config_Init(&g_chirpConfig, &g_frameConfig, &g_presenceConfig);

    /* 9) DSP 버퍼 초기화 */
    DSP_Processing_Init(&g_dspBuffers);

    /* 10) 알고리즘 모듈 초기화 */
    Presence_Init(&g_presenceCtx, &g_presenceConfig);
    VitalSigns_Init(&g_vitalCtx);
    Fall_Init(&g_fallCtx);
    Snore_Init(&g_snoreCtx);
    SleepStage_Init(&g_sleepCtx);

    /* 10-b) 다중 인원 추적 초기화 */
    Tracking_Init(&g_trackCtx);
    for (uint8_t i = 0; i < TRACKING_MAX_PERSONS; i++) {
        Fall_Init(&g_perPersonFallCtx[i]);
    }

    /* 11) 레이더 하드웨어에 설정 적용 */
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

        /* ──── 다중 인원 추적 (gtrack) ──── */
        Tracking_Step(&g_trackCtx, &g_procResult, &g_trackResult);

        /* ──── 존재 감지 판정 ──── */
        Presence_Update(&g_presenceCtx, &g_procResult, &g_presenceResult);

        /* gtrack 존재 결과와 병합: 추적 인원이 있으면 존재 확정 */
        bool anyonePresent = g_presenceResult.isPresent ||
                             (g_trackResult.numPersons > 0);

        /* ──── LED 상태 업데이트 ──── */
        uint32_t nowMs = g_procResult.frameNumber * RADAR_FRAME_PERIOD_MS;
        if (anyonePresent) {
            GPIO_SetLED(LED_PRESENT, nowMs);
        } else if (g_presenceResult.state == PRESENCE_STATE_DETECTING) {
            GPIO_SetLED(LED_DETECTING, nowMs);
        } else {
            GPIO_SetLED(LED_ABSENT, nowMs);
        }

        /* ──── UART: 존재 감지 결과 ──── */
        UART_SendPresenceResult(&g_presenceResult, g_procResult.frameNumber);

        /* ──── UART: 다중 인원 추적 결과 ──── */
        if (g_trackResult.numPersons > 0) {
            UART_SendTrackingResult(&g_trackResult);
        }

        /* ──── 주기적 거리값 전송 ──── */
        if (anyonePresent) {
            if ((nowMs - g_lastRangeReportMs) >= g_rangeReportIntervalMs) {
                g_lastRangeReportMs = nowMs;

                if (g_trackResult.numPersons > 0) {
                    UART_SendRangeReport(
                        g_trackResult.persons[0].rangeM,
                        g_trackResult.persons[0].radialVelMps,
                        g_trackResult.numPersons,
                        g_procResult.totalEnergy,
                        g_procResult.frameNumber);
                } else if (g_procResult.numDetected > 0) {
                    float closestRange = 999.0f;
                    float closestVel   = 0.0f;
                    for (uint16_t i = 0; i < g_procResult.numDetected; i++) {
                        if (g_procResult.points[i].rangeMeter < closestRange) {
                            closestRange = g_procResult.points[i].rangeMeter;
                            closestVel   = g_procResult.points[i].velocityMps;
                        }
                    }
                    UART_SendRangeReport(closestRange, closestVel,
                                         g_procResult.numDetected,
                                         g_procResult.totalEnergy,
                                         g_procResult.frameNumber);
                }
            }
        }

        /* ──── 포인트 클라우드 ──── */
        if (g_procResult.numDetected > 0) {
            UART_SendPointCloud(g_procResult.points, g_procResult.numDetected,
                                g_procResult.frameNumber);
        }

        /* ──── 다중 인원 낙상 감지 (추적 인원별) ──── */
        if (g_trackResult.numPersons > 0) {
            for (uint8_t p = 0; p < g_trackResult.numPersons; p++) {
                float pEnergy = g_procResult.macroEnergy / (float)g_trackResult.numPersons;
                bool fallAlert = Fall_UpdateTracked(
                    &g_perPersonFallCtx[p],
                    g_trackResult.persons[p].rangeM,
                    g_trackResult.persons[p].radialVelMps,
                    pEnergy,
                    &g_perPersonFallResult[p]);
                if (fallAlert) {
                    UART_SendFallAlert(&g_perPersonFallResult[p]);
                }
            }
        } else if (anyonePresent) {
            bool fallAlert = Fall_Update(&g_fallCtx, &g_procResult, &g_fallResult);
            if (fallAlert) {
                UART_SendFallAlert(&g_fallResult);
            }
        } else {
            Fall_Reset(&g_fallCtx);
            for (uint8_t p = 0; p < TRACKING_MAX_PERSONS; p++) {
                Fall_Reset(&g_perPersonFallCtx[p]);
            }
        }

        /* ──── 생체 신호 측정 (가장 가까운 인원 대상) ──── */
        if (anyonePresent) {
            bool vitalReady = VitalSigns_ProcessFrame(&g_vitalCtx,
                                                       &g_dspBuffers,
                                                       &g_vitalResult);
            if (vitalReady) {
                UART_SendVitalSigns(&g_vitalResult);
            }

            /* ──── 무호흡 감지 ──── */
            bool apneaAlert = VitalSigns_UpdateApnea(&g_vitalCtx, &g_apneaResult);
            if (apneaAlert) {
                UART_SendApneaAlert(&g_apneaResult);
            }

            /* ──── 코골이 감지 ──── */
            bool snoreReady = Snore_Update(&g_snoreCtx,
                                            g_vitalResult.breathWaveform,
                                            &g_snoreResult);
            if (snoreReady && g_snoreResult.isSnoring) {
                UART_SendSnoreStatus(&g_snoreResult);
            }

            /* ──── 수면 단계 판별 ──── */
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
