/**
 * @file    snore_detection.h
 * @brief   60GHz 레이더 비접촉 코골이 감지 모듈
 *
 * 감지 원리 (음파가 아닌 호흡 패턴 분석):
 *   1) 진폭 변동성: 코골이 시 호흡 진폭이 불규칙 (CV 증가)
 *   2) 파형 비대칭: 흡기가 강하고 길어짐 (비대칭 비율 변화)
 *   3) 에너지 스파이크: 흡기 시 에너지 급증 패턴
 *   4) 첨도(Kurtosis): 코골이 파형은 정규분포보다 뾰족함
 *
 * 입력: vital_signs 모듈의 호흡 BPF 출력 (breathSignal)
 */

#ifndef SNORE_DETECTION_H
#define SNORE_DETECTION_H

#include <stdint.h>
#include <stdbool.h>
#include "radar_config.h"

/* ──────────────── 코골이 상태 ──────────────── */
typedef enum {
    SNORE_STATE_NONE      = 0,   /* 코골이 없음 */
    SNORE_STATE_SUSPECT   = 1,   /* 코골이 의심 (확정 대기) */
    SNORE_STATE_SNORING   = 2,   /* 코골이 확정 */
    SNORE_STATE_SUBSIDING = 3    /* 코골이 감소 중 */
} SnoreState_t;

/* ──────────────── 코골이 강도 ──────────────── */
typedef enum {
    SNORE_LEVEL_NONE    = 0,
    SNORE_LEVEL_LIGHT   = 1,     /* 약한 코골이 */
    SNORE_LEVEL_MODERATE = 2,    /* 중간 코골이 */
    SNORE_LEVEL_HEAVY   = 3      /* 심한 코골이 */
} SnoreLevel_t;

/* ──────────────── 코골이 감지 결과 ──────────────── */
typedef struct {
    SnoreState_t   state;
    SnoreLevel_t   level;
    bool           isSnoring;
    float          ampCV;             /* 진폭 변동계수 (높을수록 코골이) */
    float          asymRatio;         /* 흡기/호기 비대칭 비율 */
    float          kurtosis;          /* 파형 첨도 */
    float          spikeRatio;        /* 에너지 스파이크 비율 */
    float          snoreDurationS;    /* 코골이 지속 시간 (초) */
    uint32_t       snoreEventCount;   /* 누적 코골이 에피소드 수 */
    uint32_t       totalSnoreDurationS; /* 누적 코골이 총 시간 (초) */
    float          confidence;        /* 코골이 판정 신뢰도 (0.0~1.0) */
    uint32_t       frameNumber;
} SnoreResult_t;

/* ──────────────── 코골이 감지 컨텍스트 ──────────────── */
typedef struct {
    SnoreState_t state;

    /* 호흡 파형 히스토리 (분석 윈도우) */
    float    breathHistory[SNORE_ANALYSIS_WINDOW];
    uint8_t  histIdx;
    uint8_t  histCount;

    /* 피크 추적 */
    float    peakAmps[16];        /* 최근 호흡 사이클 피크 진폭 */
    uint8_t  peakIdx;
    uint8_t  peakCount;

    /* 상태 카운터 */
    uint16_t confirmCount;
    uint16_t absentCount;

    /* 통계 */
    uint32_t snoreStartMs;
    uint32_t snoreEventCount;
    uint32_t totalSnoreDurationMs;

    /* 타이밍 */
    uint32_t lastAnalysisMs;
    uint32_t frameCount;

    /* 이전 파형 부호 (zero-crossing 검출용) */
    bool     prevPositive;
    float    cyclePeakAmp;
    float    cycleValleyAmp;
} SnoreContext_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

void Snore_Init(SnoreContext_t *ctx);

void Snore_Reset(SnoreContext_t *ctx);

/**
 * 매 프레임 호흡 파형 입력 및 코골이 분석
 *
 * @param ctx          코골이 감지 컨텍스트
 * @param breathValue  현재 프레임 호흡 BPF 출력값
 * @param result       [out] 코골이 감지 결과
 * @return true = 새 분석 결과 출력 가능
 */
bool Snore_Update(SnoreContext_t *ctx, float breathValue,
                  SnoreResult_t *result);

#endif /* SNORE_DETECTION_H */
