/**
 * @file    sleep_staging.h
 * @brief   60GHz 레이더 기반 수면 단계 판별 (NREM N1~N3 / REM)
 *
 * 원리:
 *   레이더에서 측정 가능한 생체 특성으로 수면 단계를 분류:
 *     - 심박수(HR) 및 변이도(HRV): N3에서 가장 낮고 안정, REM에서 상승/불규칙
 *     - 호흡수(BR) 및 규칙성: N3에서 느리고 깊고 규칙적, REM에서 불규칙
 *     - 체동(움직임 에너지): 각성 시 높음, 깊은 수면/REM에서 매우 낮음
 *
 * 분석 단위:
 *   30초 에포크 (수면 다원검사 PSG 표준과 동일)
 *
 * 수면 단계:
 *   WAKE → N1(입면기) → N2(안정 수면) → N3(깊은 수면/서파 수면)
 *   → N2 → REM → N2 … (약 90분 주기 반복)
 */

#ifndef SLEEP_STAGING_H
#define SLEEP_STAGING_H

#include <stdint.h>
#include <stdbool.h>
#include "radar_config.h"
#include "vital_signs.h"
#include "data_processing.h"

/* ──────────────── 수면 단계 ──────────────── */
typedef enum {
    SLEEP_STAGE_WAKE    = 0,   /* 각성 */
    SLEEP_STAGE_N1      = 1,   /* NREM 1단계 (입면기, 얕은 수면) */
    SLEEP_STAGE_N2      = 2,   /* NREM 2단계 (안정 수면) */
    SLEEP_STAGE_N3      = 3,   /* NREM 3단계 (깊은 수면, SWS) */
    SLEEP_STAGE_REM     = 4,   /* REM 수면 (급속안구운동) */
    SLEEP_STAGE_UNKNOWN = 5    /* 판별 불가 */
} SleepStage_t;

/* ──────────────── 수면 단계 결과 ──────────────── */
typedef struct {
    SleepStage_t stage;              /* 현재 수면 단계 */
    float        confidence;         /* 판별 신뢰도 (0.0~1.0) */

    /* 현재 에포크 특성 */
    float        meanHR;             /* 에포크 평균 심박수 (bpm) */
    float        hrVariability;      /* 심박 변이도 - HR 표준편차 (bpm) */
    float        meanBR;             /* 에포크 평균 호흡수 (bpm) */
    float        brRegularity;       /* 호흡 규칙성 (0~1, 1=완벽히 규칙) */
    float        brAmplitude;        /* 평균 호흡 진폭 */
    float        movementIndex;      /* 움직임 에너지 지표 */

    /* 누적 수면 통계 */
    uint32_t     totalSleepSec;      /* 총 수면 시간 (초, Wake 제외) */
    uint16_t     wakeEpochs;         /* 각성 에포크 수 */
    uint16_t     n1Epochs;           /* N1 에포크 수 */
    uint16_t     n2Epochs;           /* N2 에포크 수 */
    uint16_t     n3Epochs;           /* N3 에포크 수 */
    uint16_t     remEpochs;          /* REM 에포크 수 */
    uint16_t     sleepEfficiencyPct; /* 수면 효율 (0~100%) */

    uint32_t     epochNumber;
    uint32_t     frameNumber;
} SleepStageResult_t;

/* ──────────────── 내부 컨텍스트 ──────────────── */
typedef struct {
    /* 에포크 내 프레임 카운터 */
    uint32_t epochFrameCount;
    uint32_t epochNumber;
    uint32_t frameCount;

    /* 에포크 내 HR/BR 측정값 수집 */
    float    hrSamples[SLEEP_MAX_EPOCH_SAMPLES];
    float    brSamples[SLEEP_MAX_EPOCH_SAMPLES];
    float    brAmpSamples[SLEEP_MAX_EPOCH_SAMPLES];
    uint16_t sampleCount;

    /* 에포크 내 움직임 에너지 누적 */
    float    epochMoveAccum;
    uint32_t epochMoveFrames;

    /* 에포크간 히스토리 (에포크 평균) */
    float    hrHistory[SLEEP_STAGE_HISTORY_LEN];
    float    brHistory[SLEEP_STAGE_HISTORY_LEN];
    uint16_t histCount;

    /* 기저 심박수/호흡수 (수면 시작 이후 최저 안정값) */
    float    baselineHR;
    float    baselineBR;
    bool     baselineValid;

    /* 수면 단계 추적 */
    SleepStage_t currentStage;
    SleepStage_t candidateStage;
    uint16_t     candidateCount;     /* 후보 단계 연속 에포크 수 */

    /* 누적 통계 */
    uint16_t wakeEpochs;
    uint16_t n1Epochs;
    uint16_t n2Epochs;
    uint16_t n3Epochs;
    uint16_t remEpochs;
} SleepStageContext_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

/**
 * 수면 단계 모듈 초기화
 */
void SleepStage_Init(SleepStageContext_t *ctx);

/**
 * 매 프레임 업데이트
 *
 * HR/BR 측정값(유효 시)과 움직임 에너지를 에포크 버퍼에 누적.
 * 30초 에포크 완료 시 특성 추출 → 수면 단계 분류 → 결과 출력.
 *
 * @param ctx         수면 단계 컨텍스트
 * @param vital       생체 신호 결과 (HR/BR)
 * @param vitalValid  생체 신호가 유효한 프레임인 경우 true
 * @param proc        DSP 처리 결과 (움직임 에너지)
 * @param result      [out] 수면 단계 결과
 * @return true = 에포크 분석 완료, 새 결과 출력 가능
 */
bool SleepStage_Update(SleepStageContext_t *ctx,
                       const VitalSignsResult_t *vital,
                       bool vitalValid,
                       const ProcessingResult_t *proc,
                       SleepStageResult_t *result);

/**
 * 리셋 (수면 세션 종료/재시작)
 */
void SleepStage_Reset(SleepStageContext_t *ctx);

#endif /* SLEEP_STAGING_H */
