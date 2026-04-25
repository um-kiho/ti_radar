/**
 * @file    snore_detection.c
 * @brief   60GHz 레이더 코골이 감지 알고리즘 구현
 *
 * 분석 지표 4가지를 복합 판정:
 *   1) 진폭 변동계수(CV)  - 코골이 시 호흡 진폭이 불규칙
 *   2) 파형 비대칭 비율   - 흡기가 강하고 비대칭
 *   3) 에너지 스파이크    - 흡기 시 에너지 급증
 *   4) 첨도(Kurtosis)    - 코골이 파형이 뾰족한 형태
 */

#include "snore_detection.h"
#include <string.h>
#include <math.h>

/* ──────────────── 통계 함수 ──────────────── */

/**
 * 평균
 */
static float CalcMean(const float *data, uint16_t len)
{
    float sum = 0.0f;
    for (uint16_t i = 0; i < len; i++) sum += data[i];
    return sum / (float)len;
}

/**
 * 표준편차
 */
static float CalcStdDev(const float *data, uint16_t len, float mean)
{
    float sumSq = 0.0f;
    for (uint16_t i = 0; i < len; i++) {
        float d = data[i] - mean;
        sumSq += d * d;
    }
    return sqrtf(sumSq / (float)len);
}

/**
 * 변동계수 (Coefficient of Variation): std / mean
 * 값이 클수록 진폭이 불규칙 (코골이 특성)
 */
static float CalcCV(const float *data, uint16_t len)
{
    if (len < 2) return 0.0f;

    float absData[64];
    uint16_t n = (len > 64) ? 64 : len;
    for (uint16_t i = 0; i < n; i++) {
        absData[i] = (data[i] < 0.0f) ? -data[i] : data[i];
    }

    float mean = CalcMean(absData, n);
    if (mean < 1e-8f) return 0.0f;

    float sd = CalcStdDev(absData, n, mean);
    return sd / mean;
}

/**
 * 첨도 (Kurtosis): 4차 모멘트 / (2차 모멘트)^2 - 3
 * 정규분포 = 0, 뾰족하면 양수 (코골이는 양수 경향)
 */
static float CalcKurtosis(const float *data, uint16_t len)
{
    if (len < 4) return 0.0f;

    float mean = CalcMean(data, len);
    float m2 = 0.0f, m4 = 0.0f;

    for (uint16_t i = 0; i < len; i++) {
        float d = data[i] - mean;
        float d2 = d * d;
        m2 += d2;
        m4 += d2 * d2;
    }

    m2 /= (float)len;
    m4 /= (float)len;

    if (m2 < 1e-12f) return 0.0f;
    return (m4 / (m2 * m2));  /* excess kurtosis + 3 → raw kurtosis */
}

/**
 * 에너지 스파이크 비율: 최대 에너지 / 평균 에너지
 */
static float CalcSpikeRatio(const float *data, uint16_t len)
{
    if (len < 2) return 1.0f;

    float maxVal = 0.0f;
    float sum = 0.0f;

    for (uint16_t i = 0; i < len; i++) {
        float absV = (data[i] < 0.0f) ? -data[i] : data[i];
        if (absV > maxVal) maxVal = absV;
        sum += absV;
    }

    float mean = sum / (float)len;
    if (mean < 1e-8f) return 1.0f;
    return maxVal / mean;
}

/**
 * 흡기/호기 비대칭 비율
 * 양의 반주기(흡기) 에너지 vs 음의 반주기(호기) 에너지
 * 정상: ~1.0, 코골이: 흡기>호기 → 비율 증가
 */
static float CalcAsymmetry(const float *data, uint16_t len)
{
    float posSum = 0.0f, negSum = 0.0f;
    uint16_t posCount = 0, negCount = 0;

    for (uint16_t i = 0; i < len; i++) {
        if (data[i] > 0.0f) {
            posSum += data[i];
            posCount++;
        } else {
            negSum += -data[i];
            negCount++;
        }
    }

    float posAvg = (posCount > 0) ? (posSum / (float)posCount) : 0.0f;
    float negAvg = (negCount > 0) ? (negSum / (float)negCount) : 0.0f;

    if (negAvg < 1e-8f) return 1.0f;
    return posAvg / negAvg;
}

/**
 * 코골이 강도 판정
 */
static SnoreLevel_t CalcSnoreLevel(float cv, float kurtosis, float spikeRatio)
{
    float score = 0.0f;

    score += (cv - SNORE_AMP_CV_THRESH) * 3.0f;
    score += (kurtosis - SNORE_KURTOSIS_THRESH) * 0.5f;
    score += (spikeRatio - SNORE_ENERGY_SPIKE_RATIO) * 1.0f;

    if (score > 2.0f) return SNORE_LEVEL_HEAVY;
    if (score > 0.8f) return SNORE_LEVEL_MODERATE;
    if (score > 0.0f) return SNORE_LEVEL_LIGHT;
    return SNORE_LEVEL_NONE;
}

/* ──────────────── 공개 함수 ──────────────── */

void Snore_Init(SnoreContext_t *ctx)
{
    memset(ctx, 0, sizeof(SnoreContext_t));
    ctx->state = SNORE_STATE_NONE;
}

void Snore_Reset(SnoreContext_t *ctx)
{
    uint32_t savedEvents = ctx->snoreEventCount;
    uint32_t savedTotal  = ctx->totalSnoreDurationMs;
    memset(ctx, 0, sizeof(SnoreContext_t));
    ctx->state = SNORE_STATE_NONE;
    ctx->snoreEventCount     = savedEvents;
    ctx->totalSnoreDurationMs = savedTotal;
}

bool Snore_Update(SnoreContext_t *ctx, float breathValue,
                  SnoreResult_t *result)
{
    ctx->frameCount++;
    uint32_t nowMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;

    /* ── 호흡 파형 히스토리 저장 ── */
    ctx->breathHistory[ctx->histIdx] = breathValue;
    ctx->histIdx = (ctx->histIdx + 1) % SNORE_ANALYSIS_WINDOW;
    if (ctx->histCount < SNORE_ANALYSIS_WINDOW) ctx->histCount++;

    /* ── 피크 추적 (zero-crossing 기반 사이클 피크) ── */
    bool curPositive = (breathValue >= 0.0f);
    float absBv = (breathValue < 0.0f) ? -breathValue : breathValue;

    if (absBv > ctx->cyclePeakAmp) ctx->cyclePeakAmp = absBv;

    if (curPositive != ctx->prevPositive && ctx->frameCount > 2) {
        /* Zero-crossing 발생 = 반주기 완료 */
        if (ctx->cyclePeakAmp > SNORE_MIN_BREATH_AMP) {
            ctx->peakAmps[ctx->peakIdx] = ctx->cyclePeakAmp;
            ctx->peakIdx = (ctx->peakIdx + 1) % 16;
            if (ctx->peakCount < 16) ctx->peakCount++;
        }
        ctx->cyclePeakAmp = 0.0f;
    }
    ctx->prevPositive = curPositive;

    /* ── 분석 주기 확인 ── */
    bool analysisTime = (nowMs - ctx->lastAnalysisMs) >= SNORE_ANALYSIS_INTERVAL_MS;
    if (!analysisTime || ctx->histCount < SNORE_ANALYSIS_WINDOW / 2) {
        result->state     = ctx->state;
        result->isSnoring = (ctx->state == SNORE_STATE_SNORING);
        result->frameNumber = ctx->frameCount;
        return false;
    }
    ctx->lastAnalysisMs = nowMs;

    /* ── 통계 분석 ── */
    float ampCV      = CalcCV(ctx->breathHistory, ctx->histCount);
    float asymRatio  = CalcAsymmetry(ctx->breathHistory, ctx->histCount);
    float kurtosis   = CalcKurtosis(ctx->breathHistory, ctx->histCount);
    float spikeRatio = CalcSpikeRatio(ctx->breathHistory, ctx->histCount);

    /* 피크 변동계수 (사이클별 진폭 일관성) */
    float peakCV = 0.0f;
    if (ctx->peakCount >= 3) {
        peakCV = CalcCV(ctx->peakAmps, ctx->peakCount);
    }

    /* ── 코골이 판정 (복합 점수) ── */
    uint8_t indicators = 0;
    if (ampCV > SNORE_AMP_CV_THRESH)          indicators++;
    if (asymRatio > SNORE_ASYM_RATIO_THRESH ||
        asymRatio < (1.0f / SNORE_ASYM_RATIO_THRESH)) indicators++;
    if (spikeRatio > SNORE_ENERGY_SPIKE_RATIO) indicators++;
    if (kurtosis > SNORE_KURTOSIS_THRESH)      indicators++;
    if (peakCV > 0.4f)                          indicators++;

    bool snoreDetected = (indicators >= 3);

    /* ── 상태 머신 ── */
    switch (ctx->state) {
    case SNORE_STATE_NONE:
        if (snoreDetected) {
            ctx->state = SNORE_STATE_SUSPECT;
            ctx->confirmCount = 1;
            ctx->absentCount  = 0;
        }
        break;

    case SNORE_STATE_SUSPECT:
        if (snoreDetected) {
            ctx->confirmCount++;
            if (ctx->confirmCount >= SNORE_CONFIRM_CYCLES) {
                ctx->state = SNORE_STATE_SNORING;
                ctx->snoreStartMs = nowMs;
                ctx->snoreEventCount++;
            }
        } else {
            ctx->state = SNORE_STATE_NONE;
            ctx->confirmCount = 0;
        }
        break;

    case SNORE_STATE_SNORING:
        ctx->totalSnoreDurationMs += SNORE_ANALYSIS_INTERVAL_MS;
        if (!snoreDetected) {
            ctx->state = SNORE_STATE_SUBSIDING;
            ctx->absentCount = 1;
        }
        break;

    case SNORE_STATE_SUBSIDING:
        if (snoreDetected) {
            ctx->state = SNORE_STATE_SNORING;
            ctx->absentCount = 0;
        } else {
            ctx->absentCount++;
            if (ctx->absentCount >= SNORE_ABSENT_CYCLES) {
                ctx->state = SNORE_STATE_NONE;
            }
        }
        break;

    default:
        ctx->state = SNORE_STATE_NONE;
        break;
    }

    /* ── 결과 구성 ── */
    result->state      = ctx->state;
    result->isSnoring  = (ctx->state == SNORE_STATE_SNORING) ||
                         (ctx->state == SNORE_STATE_SUBSIDING);
    result->level      = snoreDetected ? CalcSnoreLevel(ampCV, kurtosis, spikeRatio)
                                       : SNORE_LEVEL_NONE;
    result->ampCV      = ampCV;
    result->asymRatio  = asymRatio;
    result->kurtosis   = kurtosis;
    result->spikeRatio = spikeRatio;
    result->snoreEventCount    = ctx->snoreEventCount;
    result->totalSnoreDurationS = ctx->totalSnoreDurationMs / 1000U;
    result->frameNumber        = ctx->frameCount;

    /* 신뢰도: 지표 수 기반 */
    result->confidence = (float)indicators / 5.0f;
    if (result->confidence > 1.0f) result->confidence = 1.0f;

    /* 코골이 지속 시간 */
    if (ctx->state >= SNORE_STATE_SNORING && ctx->snoreStartMs > 0) {
        result->snoreDurationS = (float)(nowMs - ctx->snoreStartMs) / 1000.0f;
    } else {
        result->snoreDurationS = 0.0f;
    }

    return true;
}
