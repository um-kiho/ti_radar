/**
 * @file    sleep_staging.c
 * @brief   60GHz 레이더 기반 수면 단계 판별 알고리즘
 *
 * 알고리즘 개요:
 *   1) 30초 에포크 단위로 데이터 수집
 *   2) 에포크 완료 시 6가지 특성 추출:
 *        - 평균 심박수 (meanHR)
 *        - 심박 변이도 (hrStd, HRV 근사)
 *        - 평균 호흡수 (meanBR)
 *        - 호흡 규칙성 (brRegularity, 변동계수 기반)
 *        - 호흡 진폭 (brAmplitude, 호흡 깊이)
 *        - 움직임 지표 (movementIndex, macro 에너지)
 *   3) 점수 기반 분류기: 각 수면 단계(Wake/N1/N2/N3/REM)에 대한
 *      점수를 계산하여 최고 점수 단계 선택
 *   4) 상태 전이 규칙: 연속 에포크 확인으로 안정적 판별
 *
 * 수면 단계별 레이더 감지 특성:
 *   Wake: 높은 움직임, 불규칙한 HR/BR
 *   N1:   약간의 움직임, HR 감소 시작, BR 안정화 중
 *   N2:   움직임 거의 없음, 안정된 HR/BR, 규칙적 호흡
 *   N3:   움직임 최소, 최저 HR, 느리고 깊고 규칙적인 호흡
 *   REM:  움직임 최소(근긴장 저하), HR 상승/불규칙, BR 불규칙
 */

#include "sleep_staging.h"
#include <string.h>
#include <math.h>

/* ──────────────── 내부 상수 ──────────────── */

#define EPOCH_FRAMES  ((SLEEP_EPOCH_SEC * 1000U) / RADAR_FRAME_PERIOD_MS)
#define NUM_STAGES    5   /* WAKE, N1, N2, N3, REM */
#define SCORE_MAX     10.0f

/* ──────────────── 통계 유틸리티 ──────────────── */

static float CalcMean(const float *arr, uint16_t n)
{
    if (n == 0) return 0.0f;
    float sum = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        sum += arr[i];
    }
    return sum / (float)n;
}

static float CalcStd(const float *arr, uint16_t n, float mean)
{
    if (n < 2) return 0.0f;
    float sumSq = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        float d = arr[i] - mean;
        sumSq += d * d;
    }
    return sqrtf(sumSq / (float)(n - 1));
}

/**
 * 호흡 규칙성: 1 - 정규화된 표준편차 (CV)
 * 1.0 = 완벽히 규칙, 0.0 = 매우 불규칙
 */
static float CalcRegularity(const float *arr, uint16_t n, float mean)
{
    if (n < 3 || mean < 1e-6f) return 0.5f;
    float std = CalcStd(arr, n, mean);
    float cv = std / mean;
    float reg = 1.0f - cv;
    if (reg < 0.0f) reg = 0.0f;
    if (reg > 1.0f) reg = 1.0f;
    return reg;
}

/* ──────────────── 특성 추출 ──────────────── */

typedef struct {
    float meanHR;
    float hrStd;
    float meanBR;
    float brRegularity;
    float brAmplitude;
    float movementIndex;
} EpochFeatures_t;

static void ExtractFeatures(const SleepStageContext_t *ctx, EpochFeatures_t *feat)
{
    if (ctx->sampleCount > 0) {
        feat->meanHR = CalcMean(ctx->hrSamples, ctx->sampleCount);
        feat->hrStd  = CalcStd(ctx->hrSamples, ctx->sampleCount, feat->meanHR);
        feat->meanBR = CalcMean(ctx->brSamples, ctx->sampleCount);
        feat->brRegularity = CalcRegularity(ctx->brSamples, ctx->sampleCount, feat->meanBR);
        feat->brAmplitude  = CalcMean(ctx->brAmpSamples, ctx->sampleCount);
    } else {
        feat->meanHR       = 0.0f;
        feat->hrStd        = 0.0f;
        feat->meanBR       = 0.0f;
        feat->brRegularity = 0.5f;
        feat->brAmplitude  = 0.0f;
    }

    if (ctx->epochMoveFrames > 0) {
        feat->movementIndex = ctx->epochMoveAccum / (float)ctx->epochMoveFrames;
    } else {
        feat->movementIndex = 0.0f;
    }
}

/* ──────────────── 기저값 업데이트 ──────────────── */

static void UpdateBaseline(SleepStageContext_t *ctx, float meanHR, float meanBR)
{
    if (ctx->histCount < SLEEP_STAGE_HISTORY_LEN) {
        ctx->hrHistory[ctx->histCount] = meanHR;
        ctx->brHistory[ctx->histCount] = meanBR;
        ctx->histCount++;
    } else {
        /* 원형 시프트 */
        for (uint16_t i = 0; i < SLEEP_STAGE_HISTORY_LEN - 1; i++) {
            ctx->hrHistory[i] = ctx->hrHistory[i + 1];
            ctx->brHistory[i] = ctx->brHistory[i + 1];
        }
        ctx->hrHistory[SLEEP_STAGE_HISTORY_LEN - 1] = meanHR;
        ctx->brHistory[SLEEP_STAGE_HISTORY_LEN - 1] = meanBR;
    }

    if (ctx->epochNumber >= SLEEP_BASELINE_WARMUP && meanHR > 30.0f) {
        if (!ctx->baselineValid) {
            ctx->baselineHR    = meanHR;
            ctx->baselineBR    = meanBR;
            ctx->baselineValid = true;
        } else {
            /* 기저값은 수면 중 관측된 최저 안정 HR/BR 추적 (IIR) */
            if (meanHR < ctx->baselineHR) {
                ctx->baselineHR = ctx->baselineHR * 0.7f + meanHR * 0.3f;
            }
            if (meanBR < ctx->baselineBR && meanBR > 4.0f) {
                ctx->baselineBR = ctx->baselineBR * 0.7f + meanBR * 0.3f;
            }
        }
    }
}

/* ──────────────── 점수 기반 수면 단계 분류 ──────────────── */

/**
 * 각 단계에 대한 점수를 계산하고 최고 점수 단계 반환
 *
 * 특성별 가중치:
 *   움직임: 최대 3.0 (가장 강력한 각성/수면 구분자)
 *   호흡 규칙성: 최대 2.0 (N3 vs REM 핵심 구분자)
 *   HR 상대값: 최대 2.0 (N3 vs REM 보조 구분자)
 *   HR 변이도: 최대 1.5
 *   호흡수: 최대 1.0
 *   호흡 진폭: 최대 0.5
 */
static SleepStage_t ClassifyEpoch(const SleepStageContext_t *ctx,
                                  const EpochFeatures_t *feat,
                                  float *outConfidence)
{
    float scores[NUM_STAGES];
    memset(scores, 0, sizeof(scores));

    float move  = feat->movementIndex;
    float hr    = feat->meanHR;
    float hrStd = feat->hrStd;
    float br    = feat->meanBR;
    float brReg = feat->brRegularity;
    float brAmp = feat->brAmplitude;

    float baseHR = ctx->baselineValid ? ctx->baselineHR : hr;
    float hrDelta = hr - baseHR;

    /* ── 1) 움직임 기반 점수 (max 3.0) ── */
    if (move > SLEEP_MOVE_WAKE_THRESH) {
        scores[SLEEP_STAGE_WAKE] += 3.0f;
    } else if (move > SLEEP_MOVE_LIGHT_THRESH) {
        scores[SLEEP_STAGE_WAKE] += 1.0f;
        scores[SLEEP_STAGE_N1]   += 2.0f;
    } else if (move > SLEEP_MOVE_DEEP_THRESH) {
        scores[SLEEP_STAGE_N1]   += 1.0f;
        scores[SLEEP_STAGE_N2]   += 2.0f;
    } else {
        /* 움직임 매우 적음: N3 또는 REM */
        scores[SLEEP_STAGE_N2]   += 0.5f;
        scores[SLEEP_STAGE_N3]   += 1.5f;
        scores[SLEEP_STAGE_REM]  += 1.5f;
    }

    /* ── 2) HR 상대값 (기저 대비, max 2.0) ── */
    if (ctx->baselineValid) {
        if (hrDelta < SLEEP_HR_DEEP_OFFSET) {
            scores[SLEEP_STAGE_N3]  += 2.0f;
            scores[SLEEP_STAGE_N2]  += 0.5f;
        } else if (hrDelta < -2.0f) {
            scores[SLEEP_STAGE_N3]  += 1.0f;
            scores[SLEEP_STAGE_N2]  += 1.5f;
        } else if (hrDelta > SLEEP_HR_REM_OFFSET) {
            scores[SLEEP_STAGE_REM]  += 2.0f;
            scores[SLEEP_STAGE_WAKE] += 0.5f;
        } else if (hrDelta > 2.0f) {
            scores[SLEEP_STAGE_REM]  += 1.0f;
            scores[SLEEP_STAGE_N1]   += 0.5f;
        } else {
            scores[SLEEP_STAGE_N1]   += 0.7f;
            scores[SLEEP_STAGE_N2]   += 1.0f;
        }
    } else {
        scores[SLEEP_STAGE_N1] += 0.5f;
        scores[SLEEP_STAGE_N2] += 0.5f;
    }

    /* ── 3) HR 변이도 (max 1.5) ── */
    if (hrStd < SLEEP_HR_STD_DEEP_MAX) {
        scores[SLEEP_STAGE_N3]  += 1.5f;
        scores[SLEEP_STAGE_N2]  += 0.5f;
    } else if (hrStd < 2.5f) {
        scores[SLEEP_STAGE_N2]  += 1.0f;
        scores[SLEEP_STAGE_N1]  += 0.5f;
    } else if (hrStd > SLEEP_HR_STD_REM_MIN) {
        scores[SLEEP_STAGE_REM]  += 1.5f;
        scores[SLEEP_STAGE_WAKE] += 0.5f;
    } else {
        scores[SLEEP_STAGE_N1]   += 0.7f;
        scores[SLEEP_STAGE_WAKE] += 0.3f;
    }

    /* ── 4) 호흡 규칙성 (max 2.0) ── */
    if (brReg > SLEEP_BR_REG_DEEP_MIN) {
        scores[SLEEP_STAGE_N3]  += 2.0f;
        scores[SLEEP_STAGE_N2]  += 0.5f;
    } else if (brReg > 0.70f) {
        scores[SLEEP_STAGE_N2]  += 1.5f;
        scores[SLEEP_STAGE_N3]  += 0.5f;
    } else if (brReg < SLEEP_BR_REG_REM_MAX) {
        scores[SLEEP_STAGE_REM]  += 2.0f;
        scores[SLEEP_STAGE_WAKE] += 0.5f;
    } else {
        scores[SLEEP_STAGE_N1]   += 1.0f;
        scores[SLEEP_STAGE_N2]   += 0.5f;
    }

    /* ── 5) 호흡수 (max 1.0) ── */
    if (br > 0.0f) {
        if (br < SLEEP_BR_DEEP_MAX_BPM) {
            scores[SLEEP_STAGE_N3]  += 1.0f;
        } else if (br < 14.0f) {
            scores[SLEEP_STAGE_N2]  += 0.7f;
            scores[SLEEP_STAGE_N3]  += 0.3f;
        } else if (br > 18.0f) {
            scores[SLEEP_STAGE_WAKE] += 0.5f;
            scores[SLEEP_STAGE_REM]  += 0.3f;
        } else {
            scores[SLEEP_STAGE_N1]   += 0.4f;
            scores[SLEEP_STAGE_N2]   += 0.4f;
        }
    }

    /* ── 6) 호흡 진폭 (max 0.5) ── */
    if (brAmp > SLEEP_BR_AMP_DEEP_MIN) {
        scores[SLEEP_STAGE_N3]  += 0.5f;
        scores[SLEEP_STAGE_N2]  += 0.2f;
    } else if (brAmp > 0.005f) {
        scores[SLEEP_STAGE_N2]  += 0.3f;
        scores[SLEEP_STAGE_N1]  += 0.2f;
    }

    /* ── 최고 점수 단계 선택 ── */
    float maxScore = 0.0f;
    SleepStage_t bestStage = SLEEP_STAGE_UNKNOWN;

    for (uint8_t s = 0; s < NUM_STAGES; s++) {
        if (scores[s] > maxScore) {
            maxScore = scores[s];
            bestStage = (SleepStage_t)s;
        }
    }

    *outConfidence = maxScore / SCORE_MAX;
    if (*outConfidence > 1.0f) *outConfidence = 1.0f;

    return bestStage;
}

/* ──────────────── 상태 전이 규칙 ──────────────── */

/**
 * 연속 에포크 확인 및 불가능한 전이 방지
 * - 동일 후보 단계가 SLEEP_CONFIRM_EPOCHS 연속이면 단계 변경
 * - Wake→N3 직접 전이 방지 (N1/N2를 경유해야 함)
 */
static SleepStage_t ApplyTransition(SleepStageContext_t *ctx, SleepStage_t rawStage)
{
    /* 초기 상태 */
    if (ctx->epochNumber <= 1) {
        ctx->currentStage   = rawStage;
        ctx->candidateStage = rawStage;
        ctx->candidateCount = 1;
        return rawStage;
    }

    /* 동일 후보 연속 카운트 */
    if (rawStage == ctx->candidateStage) {
        ctx->candidateCount++;
    } else {
        ctx->candidateStage = rawStage;
        ctx->candidateCount = 1;
    }

    /* 확정 조건 미달: 현재 단계 유지 */
    if (ctx->candidateCount < SLEEP_CONFIRM_EPOCHS) {
        return ctx->currentStage;
    }

    /* 불가능한 직접 전이 보정 */
    SleepStage_t target = rawStage;
    SleepStage_t cur    = ctx->currentStage;

    /* Wake → N3 (중간 단계 필요) */
    if (cur == SLEEP_STAGE_WAKE && target == SLEEP_STAGE_N3) {
        target = SLEEP_STAGE_N1;
    }
    /* Wake → REM (수면 시작 직후 REM 억제) */
    if (cur == SLEEP_STAGE_WAKE && target == SLEEP_STAGE_REM) {
        if (ctx->epochNumber < 20) {  /* ~10분 미만이면 REM 억제 */
            target = SLEEP_STAGE_N1;
        }
    }
    /* N3 → REM (보통 N2를 경유) */
    if (cur == SLEEP_STAGE_N3 && target == SLEEP_STAGE_REM) {
        target = SLEEP_STAGE_N2;
    }

    ctx->currentStage = target;
    return target;
}

/* ──────────────── 통계 업데이트 ──────────────── */

static void UpdateStats(SleepStageContext_t *ctx, SleepStage_t stage)
{
    switch (stage) {
    case SLEEP_STAGE_WAKE: ctx->wakeEpochs++; break;
    case SLEEP_STAGE_N1:   ctx->n1Epochs++;   break;
    case SLEEP_STAGE_N2:   ctx->n2Epochs++;   break;
    case SLEEP_STAGE_N3:   ctx->n3Epochs++;   break;
    case SLEEP_STAGE_REM:  ctx->remEpochs++;  break;
    default: break;
    }
}

/* ──────────────── 공개 함수 ──────────────── */

void SleepStage_Init(SleepStageContext_t *ctx)
{
    memset(ctx, 0, sizeof(SleepStageContext_t));
    ctx->currentStage   = SLEEP_STAGE_WAKE;
    ctx->candidateStage = SLEEP_STAGE_WAKE;
    ctx->baselineValid  = false;
}

void SleepStage_Reset(SleepStageContext_t *ctx)
{
    SleepStage_Init(ctx);
}

bool SleepStage_Update(SleepStageContext_t *ctx,
                       const VitalSignsResult_t *vital,
                       bool vitalValid,
                       const ProcessingResult_t *proc,
                       SleepStageResult_t *result)
{
    ctx->frameCount++;
    ctx->epochFrameCount++;

    /* ── 매 프레임: 움직임 에너지 누적 ── */
    ctx->epochMoveAccum += proc->macroEnergy;
    ctx->epochMoveFrames++;

    /* ── 유효한 생체 신호 수신 시: HR/BR 샘플 저장 ── */
    if (vitalValid && vital->isValid && ctx->sampleCount < SLEEP_MAX_EPOCH_SAMPLES) {
        ctx->hrSamples[ctx->sampleCount]    = vital->heartRateBpm;
        ctx->brSamples[ctx->sampleCount]    = vital->breathRateBpm;
        float absAmp = vital->breathWaveform;
        if (absAmp < 0.0f) absAmp = -absAmp;
        ctx->brAmpSamples[ctx->sampleCount] = absAmp;
        ctx->sampleCount++;
    }

    /* ── 에포크 미완료: 계속 수집 ── */
    if (ctx->epochFrameCount < EPOCH_FRAMES) {
        return false;
    }

    /* ────────────────── 에포크 분석 시작 ────────────────── */
    ctx->epochNumber++;

    /* 1) 특성 추출 */
    EpochFeatures_t feat;
    ExtractFeatures(ctx, &feat);

    /* 2) 기저값 업데이트 */
    if (feat.meanHR > 0.0f) {
        UpdateBaseline(ctx, feat.meanHR, feat.meanBR);
    }

    /* 3) 충분한 데이터가 없으면 UNKNOWN */
    SleepStage_t stage;
    float confidence = 0.0f;

    if (ctx->sampleCount < 3) {
        stage = SLEEP_STAGE_UNKNOWN;
        confidence = 0.0f;
    } else {
        /* 4) 점수 기반 분류 */
        stage = ClassifyEpoch(ctx, &feat, &confidence);

        /* 5) 상태 전이 규칙 적용 */
        stage = ApplyTransition(ctx, stage);
    }

    /* 6) 통계 업데이트 */
    UpdateStats(ctx, stage);

    /* 7) 결과 구성 */
    uint32_t totalEpochs = ctx->wakeEpochs + ctx->n1Epochs +
                           ctx->n2Epochs + ctx->n3Epochs + ctx->remEpochs;
    uint32_t sleepEpochs = ctx->n1Epochs + ctx->n2Epochs +
                           ctx->n3Epochs + ctx->remEpochs;

    result->stage            = stage;
    result->confidence       = confidence;
    result->meanHR           = feat.meanHR;
    result->hrVariability    = feat.hrStd;
    result->meanBR           = feat.meanBR;
    result->brRegularity     = feat.brRegularity;
    result->brAmplitude      = feat.brAmplitude;
    result->movementIndex    = feat.movementIndex;
    result->totalSleepSec    = sleepEpochs * SLEEP_EPOCH_SEC;
    result->wakeEpochs       = ctx->wakeEpochs;
    result->n1Epochs         = ctx->n1Epochs;
    result->n2Epochs         = ctx->n2Epochs;
    result->n3Epochs         = ctx->n3Epochs;
    result->remEpochs        = ctx->remEpochs;
    result->epochNumber      = ctx->epochNumber;
    result->frameNumber      = ctx->frameCount;

    if (totalEpochs > 0) {
        result->sleepEfficiencyPct = (uint16_t)((sleepEpochs * 100U) / totalEpochs);
    } else {
        result->sleepEfficiencyPct = 0;
    }

    /* 8) 에포크 카운터 리셋 */
    ctx->epochFrameCount = 0;
    ctx->sampleCount     = 0;
    ctx->epochMoveAccum  = 0.0f;
    ctx->epochMoveFrames = 0;

    return true;
}
