/**
 * @file    fall_detection.h
 * @brief   60GHz 레이더 낙상(Fall) 감지 모듈
 *
 * 감지 알고리즘:
 *   1단계 - 충격 감지: 높은 하강 속도 (음의 Doppler) 검출
 *   2단계 - 거리 급변: 대상의 range bin이 급격히 변화
 *   3단계 - 부동 확인: 낙상 후 일정 시간 동안 움직임이 매우 적음
 *
 * 상태 전이:
 *   NORMAL → FALLING → FALLEN → ALERT → (RECOVERY | NORMAL)
 */

#ifndef FALL_DETECTION_H
#define FALL_DETECTION_H

#include <stdint.h>
#include <stdbool.h>
#include "radar_config.h"
#include "data_processing.h"

/* ──────────────── 낙상 상태 ──────────────── */
typedef enum {
    FALL_STATE_NORMAL   = 0,   /* 정상 (서 있거나 움직이는 중) */
    FALL_STATE_FALLING  = 1,   /* 낙하 중 (충격 감지) */
    FALL_STATE_FALLEN   = 2,   /* 쓰러짐 (부동 확인 중) */
    FALL_STATE_ALERT    = 3,   /* 낙상 확정 (경보 발생) */
    FALL_STATE_RECOVERY = 4    /* 복귀 대기 (움직임 재개 감시) */
} FallState_t;

/* ──────────────── 낙상 감지 결과 ──────────────── */
typedef struct {
    FallState_t state;
    bool        isFallDetected;       /* 낙상 확정 여부 */
    float       currentRangeM;        /* 현재 대상 거리 (m) */
    float       fallVelocityMps;      /* 감지된 낙하 속도 (m/s) */
    float       rangeChangeM;         /* 거리 변화량 (m) */
    float       postFallEnergy;       /* 낙상 후 에너지 */
    float       fallDurationS;        /* 낙상 경과 시간 (초) */
    uint32_t    fallEventCount;       /* 누적 낙상 횟수 */
    uint32_t    frameNumber;
} FallResult_t;

/* ──────────────── 위치 추적 엔트리 ──────────────── */
typedef struct {
    float    rangeM;
    float    velocityMps;
    float    energy;
    uint32_t timestampMs;
} TrackEntry_t;

/* ──────────────── 낙상 감지 컨텍스트 ──────────────── */
typedef struct {
    FallState_t state;

    /* 위치/속도 히스토리 (순환 버퍼) */
    TrackEntry_t history[FALL_TRACK_HISTORY];
    uint8_t      histIdx;
    uint8_t      histCount;

    /* 낙하 감지 */
    float    preFallRangeM;       /* 낙하 직전 거리 */
    float    preFallEnergy;       /* 낙하 직전 에너지 */
    float    peakFallVelocity;    /* 최대 낙하 속도 */
    uint16_t impactFrameCount;    /* 충격 프레임 카운터 */

    /* 부동(Stillness) 확인 */
    uint32_t fallenStartMs;       /* 쓰러짐 시작 시각 */
    float    avgPostFallEnergy;   /* 낙상 후 평균 에너지 */

    /* 경보 */
    uint32_t alertStartMs;
    uint32_t lastAlertSentMs;
    uint32_t fallEventCount;

    /* 타이밍 */
    uint32_t frameCount;
} FallContext_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

void Fall_Init(FallContext_t *ctx);

void Fall_Reset(FallContext_t *ctx);

/**
 * 매 프레임 낙상 감지 업데이트
 *
 * @param ctx       낙상 감지 컨텍스트
 * @param procRes   DSP 처리 결과 (포인트 클라우드, 에너지)
 * @param result    [out] 낙상 감지 결과
 * @return true = 낙상 경보 전송 필요
 */
bool Fall_Update(FallContext_t *ctx,
                 const ProcessingResult_t *procRes,
                 FallResult_t *result);

/**
 * 추적 기반 낙상 감지 업데이트 (다중 인원 모드)
 * gtrack에서 제공하는 개인별 위치/속도 정보로 낙상 판정
 *
 * @param ctx           낙상 감지 컨텍스트 (인원별 1개)
 * @param rangeM        추적된 거리 (m)
 * @param velocityMps   추적된 반경 속도 (m/s)
 * @param energy        해당 인원 근처 에너지
 * @param result        [out] 낙상 감지 결과
 * @return true = 낙상 경보 전송 필요
 */
bool Fall_UpdateTracked(FallContext_t *ctx,
                        float rangeM, float velocityMps, float energy,
                        FallResult_t *result);

/**
 * 수동 경보 해제 (외부 명령으로 호출)
 */
void Fall_AcknowledgeAlert(FallContext_t *ctx);

#endif /* FALL_DETECTION_H */
