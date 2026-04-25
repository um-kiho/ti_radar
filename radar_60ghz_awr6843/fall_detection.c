/**
 * @file    fall_detection.c
 * @brief   60GHz 레이더 낙상 감지 알고리즘 구현
 *
 * 낙상 패턴:
 *   1) 급격한 하강 속도 (Doppler > 임계값)
 *   2) 대상 거리(range)의 급변
 *   3) 충격 직후 에너지 스파이크 → 이후 급감
 *   4) 일정 시간 이상 부동(Stillness) 상태 지속
 *
 * 오감지 방지:
 *   - 단순히 앉는 동작과 구분 (속도 + 부동 시간 복합 판정)
 *   - 걷다가 멈추는 것과 구분 (거리 급변 + 에너지 패턴)
 */

#include "fall_detection.h"
#include <string.h>
#include <math.h>

/* ──────────────── 내부 함수 ──────────────── */

/**
 * 검출 포인트 중 가장 가까운 대상의 거리와 속도 추출
 */
static void GetClosestTarget(const ProcessingResult_t *procRes,
                              float *rangeM, float *velocityMps)
{
    float minRange = 999.0f;
    float vel = 0.0f;

    for (uint16_t i = 0; i < procRes->numDetected; i++) {
        if (procRes->points[i].rangeMeter < minRange) {
            minRange = procRes->points[i].rangeMeter;
            vel = procRes->points[i].velocityMps;
        }
    }

    *rangeM      = (procRes->numDetected > 0) ? minRange : 0.0f;
    *velocityMps = vel;
}

/**
 * 최대 절대 속도 포인트 추출 (낙하 충격 감지용)
 */
static float GetMaxAbsVelocity(const ProcessingResult_t *procRes)
{
    float maxAbsVel = 0.0f;
    for (uint16_t i = 0; i < procRes->numDetected; i++) {
        float absV = procRes->points[i].velocityMps;
        if (absV < 0.0f) absV = -absV;
        if (absV > maxAbsVel) {
            maxAbsVel = absV;
        }
    }
    return maxAbsVel;
}

/**
 * 히스토리에서 N프레임 전 평균 거리 계산
 */
static float GetHistoryAvgRange(const FallContext_t *ctx, uint8_t lookback)
{
    if (ctx->histCount == 0) return 0.0f;

    float sum = 0.0f;
    uint8_t count = 0;
    uint8_t n = (lookback < ctx->histCount) ? lookback : ctx->histCount;

    for (uint8_t i = 0; i < n; i++) {
        uint8_t idx = (ctx->histIdx + FALL_TRACK_HISTORY - 1 - i) % FALL_TRACK_HISTORY;
        if (ctx->history[idx].rangeM > 0.01f) {
            sum += ctx->history[idx].rangeM;
            count++;
        }
    }

    return (count > 0) ? (sum / (float)count) : 0.0f;
}

/* ──────────────── 공개 함수 ──────────────── */

void Fall_Init(FallContext_t *ctx)
{
    memset(ctx, 0, sizeof(FallContext_t));
    ctx->state = FALL_STATE_NORMAL;
}

void Fall_Reset(FallContext_t *ctx)
{
    uint32_t savedEvents = ctx->fallEventCount;
    memset(ctx, 0, sizeof(FallContext_t));
    ctx->state = FALL_STATE_NORMAL;
    ctx->fallEventCount = savedEvents;
}

void Fall_AcknowledgeAlert(FallContext_t *ctx)
{
    if (ctx->state == FALL_STATE_ALERT) {
        ctx->state = FALL_STATE_NORMAL;
    }
}

bool Fall_Update(FallContext_t *ctx,
                 const ProcessingResult_t *procRes,
                 FallResult_t *result)
{
    ctx->frameCount++;
    uint32_t nowMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
    bool sendAlert = false;

    /* ── 현재 프레임 대상 정보 추출 ── */
    float curRange = 0.0f, curVelocity = 0.0f;
    GetClosestTarget(procRes, &curRange, &curVelocity);
    float maxAbsVel = GetMaxAbsVelocity(procRes);
    float curEnergy = procRes->macroEnergy + procRes->microEnergy;

    /* ── 히스토리 저장 ── */
    ctx->history[ctx->histIdx].rangeM      = curRange;
    ctx->history[ctx->histIdx].velocityMps = curVelocity;
    ctx->history[ctx->histIdx].energy      = curEnergy;
    ctx->history[ctx->histIdx].timestampMs = nowMs;
    ctx->histIdx = (ctx->histIdx + 1) % FALL_TRACK_HISTORY;
    if (ctx->histCount < FALL_TRACK_HISTORY) ctx->histCount++;

    /* ── 이전 평균 거리 (0.5초 전) ── */
    float prevAvgRange = GetHistoryAvgRange(ctx, FALL_TRACK_HISTORY / 2);
    float rangeChange = 0.0f;
    if (prevAvgRange > 0.01f && curRange > 0.01f) {
        rangeChange = prevAvgRange - curRange;
        if (rangeChange < 0.0f) rangeChange = -rangeChange;
    }

    /* ──── 상태 머신 ──── */
    switch (ctx->state) {

    case FALL_STATE_NORMAL:
        /*
         * 낙하 시작 감지 조건:
         *   - 높은 속도 (Doppler 절대값 > 임계값)
         *   - 또는 거리 급변 (range change > 임계값)
         */
        if (maxAbsVel > FALL_VELOCITY_THRESH_MPS ||
            rangeChange > FALL_RANGE_CHANGE_M) {
            ctx->state            = FALL_STATE_FALLING;
            ctx->preFallRangeM    = prevAvgRange;
            ctx->preFallEnergy    = curEnergy;
            ctx->peakFallVelocity = maxAbsVel;
            ctx->impactFrameCount = 1;
        }
        break;

    case FALL_STATE_FALLING:
        /* 충격 지속 프레임 카운트 */
        if (maxAbsVel > ctx->peakFallVelocity) {
            ctx->peakFallVelocity = maxAbsVel;
        }
        ctx->impactFrameCount++;

        if (ctx->impactFrameCount >= FALL_IMPACT_FRAMES) {
            /*
             * 충격 구간 종료 → 부동 확인 단계 전환
             * 추가 조건: 거리가 변했거나 에너지 패턴이 변화
             */
            float totalRangeChange = 0.0f;
            if (ctx->preFallRangeM > 0.01f && curRange > 0.01f) {
                totalRangeChange = ctx->preFallRangeM - curRange;
                if (totalRangeChange < 0.0f) totalRangeChange = -totalRangeChange;
            }

            if (ctx->peakFallVelocity > FALL_VELOCITY_THRESH_MPS ||
                totalRangeChange > FALL_RANGE_CHANGE_M) {
                ctx->state           = FALL_STATE_FALLEN;
                ctx->fallenStartMs   = nowMs;
                ctx->avgPostFallEnergy = curEnergy;
            } else {
                /* 단순 움직임으로 판단 → 정상 복귀 */
                ctx->state = FALL_STATE_NORMAL;
            }
        }
        break;

    case FALL_STATE_FALLEN:
        /* 부동(Stillness) 확인: 에너지가 낮은 상태 지속 */
        ctx->avgPostFallEnergy = ctx->avgPostFallEnergy * 0.9f + curEnergy * 0.1f;

        {
            uint32_t elapsed = nowMs - ctx->fallenStartMs;
            bool isStill = (ctx->avgPostFallEnergy < FALL_STILLNESS_THRESH);

            if (isStill && elapsed >= (FALL_STILLNESS_SEC * 1000U)) {
                /* 낙상 확정 */
                ctx->state          = FALL_STATE_ALERT;
                ctx->alertStartMs   = nowMs;
                ctx->lastAlertSentMs = nowMs;
                ctx->fallEventCount++;
                sendAlert = true;
            } else if (!isStill && elapsed >= (FALL_STILLNESS_SEC * 1000U)) {
                /* 움직임 재개 → 낙상이 아닌 것으로 판단 */
                ctx->state = FALL_STATE_NORMAL;
            }
        }
        break;

    case FALL_STATE_ALERT:
        /* 낙상 경보 상태 유지 + 반복 전송 */
        if (curEnergy > FALL_STILLNESS_THRESH * 3.0f) {
            /* 움직임 재개 → 복귀 대기 */
            ctx->state = FALL_STATE_RECOVERY;
        } else {
            /* 반복 경보 */
            if ((nowMs - ctx->lastAlertSentMs) >= (FALL_ALERT_REPEAT_SEC * 1000U)) {
                ctx->lastAlertSentMs = nowMs;
                sendAlert = true;
            }
        }
        break;

    case FALL_STATE_RECOVERY:
        {
            uint32_t recElapsed = nowMs - ctx->alertStartMs;
            if (curEnergy > FALL_STILLNESS_THRESH * 2.0f) {
                /* 충분한 움직임 → 정상 복귀 */
                ctx->state = FALL_STATE_NORMAL;
                sendAlert = true;  /* 복귀 알림 */
            } else if (recElapsed >= (FALL_RECOVERY_SEC * 1000U)) {
                /* 복귀 타임아웃 → 여전히 위험, 경보 재발생 */
                ctx->state = FALL_STATE_ALERT;
                ctx->lastAlertSentMs = nowMs;
                sendAlert = true;
            }
        }
        break;

    default:
        ctx->state = FALL_STATE_NORMAL;
        break;
    }

    /* ──── 결과 구성 ──── */
    result->state           = ctx->state;
    result->isFallDetected  = (ctx->state == FALL_STATE_ALERT);
    result->currentRangeM   = curRange;
    result->fallVelocityMps = ctx->peakFallVelocity;
    result->rangeChangeM    = rangeChange;
    result->postFallEnergy  = ctx->avgPostFallEnergy;
    result->fallEventCount  = ctx->fallEventCount;
    result->frameNumber     = ctx->frameCount;

    if (ctx->state >= FALL_STATE_FALLING && ctx->fallenStartMs > 0) {
        result->fallDurationS = (float)(nowMs - ctx->fallenStartMs) / 1000.0f;
    } else {
        result->fallDurationS = 0.0f;
    }

    return sendAlert;
}

/* ════════════════════════════════════════════════════════════
 *  추적 기반 낙상 감지 (다중 인원 모드)
 *  gtrack에서 제공하는 개인별 위치/속도로 직접 판정
 * ════════════════════════════════════════════════════════════ */

bool Fall_UpdateTracked(FallContext_t *ctx,
                        float rangeM, float velocityMps, float energy,
                        FallResult_t *result)
{
    ctx->frameCount++;
    uint32_t nowMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
    bool sendAlert = false;

    float curRange    = rangeM;
    float curVelocity = velocityMps;
    float curEnergy   = energy;
    float absVel      = (curVelocity < 0.0f) ? -curVelocity : curVelocity;

    /* ── 히스토리 저장 ── */
    ctx->history[ctx->histIdx].rangeM      = curRange;
    ctx->history[ctx->histIdx].velocityMps = curVelocity;
    ctx->history[ctx->histIdx].energy      = curEnergy;
    ctx->history[ctx->histIdx].timestampMs = nowMs;
    ctx->histIdx = (ctx->histIdx + 1) % FALL_TRACK_HISTORY;
    if (ctx->histCount < FALL_TRACK_HISTORY) ctx->histCount++;

    float prevAvgRange = GetHistoryAvgRange(ctx, FALL_TRACK_HISTORY / 2);
    float rangeChange = 0.0f;
    if (prevAvgRange > 0.01f && curRange > 0.01f) {
        rangeChange = prevAvgRange - curRange;
        if (rangeChange < 0.0f) rangeChange = -rangeChange;
    }

    /* ──── 상태 머신 (Fall_Update와 동일한 로직) ──── */
    switch (ctx->state) {
    case FALL_STATE_NORMAL:
        if (absVel > FALL_VELOCITY_THRESH_MPS ||
            rangeChange > FALL_RANGE_CHANGE_M) {
            ctx->state            = FALL_STATE_FALLING;
            ctx->preFallRangeM    = prevAvgRange;
            ctx->preFallEnergy    = curEnergy;
            ctx->peakFallVelocity = absVel;
            ctx->impactFrameCount = 1;
        }
        break;

    case FALL_STATE_FALLING:
        if (absVel > ctx->peakFallVelocity) {
            ctx->peakFallVelocity = absVel;
        }
        ctx->impactFrameCount++;
        if (ctx->impactFrameCount >= FALL_IMPACT_FRAMES) {
            float totalRangeChange = 0.0f;
            if (ctx->preFallRangeM > 0.01f && curRange > 0.01f) {
                totalRangeChange = ctx->preFallRangeM - curRange;
                if (totalRangeChange < 0.0f) totalRangeChange = -totalRangeChange;
            }
            if (ctx->peakFallVelocity > FALL_VELOCITY_THRESH_MPS ||
                totalRangeChange > FALL_RANGE_CHANGE_M) {
                ctx->state             = FALL_STATE_FALLEN;
                ctx->fallenStartMs     = nowMs;
                ctx->avgPostFallEnergy = curEnergy;
            } else {
                ctx->state = FALL_STATE_NORMAL;
            }
        }
        break;

    case FALL_STATE_FALLEN:
        ctx->avgPostFallEnergy = ctx->avgPostFallEnergy * 0.9f + curEnergy * 0.1f;
        {
            uint32_t elapsed = nowMs - ctx->fallenStartMs;
            bool isStill = (ctx->avgPostFallEnergy < FALL_STILLNESS_THRESH);
            if (isStill && elapsed >= (FALL_STILLNESS_SEC * 1000U)) {
                ctx->state           = FALL_STATE_ALERT;
                ctx->alertStartMs    = nowMs;
                ctx->lastAlertSentMs = nowMs;
                ctx->fallEventCount++;
                sendAlert = true;
            } else if (!isStill && elapsed >= (FALL_STILLNESS_SEC * 1000U)) {
                ctx->state = FALL_STATE_NORMAL;
            }
        }
        break;

    case FALL_STATE_ALERT:
        if (curEnergy > FALL_STILLNESS_THRESH * 3.0f) {
            ctx->state = FALL_STATE_RECOVERY;
        } else if ((nowMs - ctx->lastAlertSentMs) >= (FALL_ALERT_REPEAT_SEC * 1000U)) {
            ctx->lastAlertSentMs = nowMs;
            sendAlert = true;
        }
        break;

    case FALL_STATE_RECOVERY:
        {
            uint32_t recElapsed = nowMs - ctx->alertStartMs;
            if (curEnergy > FALL_STILLNESS_THRESH * 2.0f) {
                ctx->state = FALL_STATE_NORMAL;
                sendAlert = true;
            } else if (recElapsed >= (FALL_RECOVERY_SEC * 1000U)) {
                ctx->state           = FALL_STATE_ALERT;
                ctx->lastAlertSentMs = nowMs;
                sendAlert = true;
            }
        }
        break;

    default:
        ctx->state = FALL_STATE_NORMAL;
        break;
    }

    /* ──── 결과 구성 ──── */
    result->state           = ctx->state;
    result->isFallDetected  = (ctx->state == FALL_STATE_ALERT);
    result->currentRangeM   = curRange;
    result->fallVelocityMps = ctx->peakFallVelocity;
    result->rangeChangeM    = rangeChange;
    result->postFallEnergy  = ctx->avgPostFallEnergy;
    result->fallEventCount  = ctx->fallEventCount;
    result->frameNumber     = ctx->frameCount;

    if (ctx->state >= FALL_STATE_FALLING && ctx->fallenStartMs > 0) {
        result->fallDurationS = (float)(nowMs - ctx->fallenStartMs) / 1000.0f;
    } else {
        result->fallDurationS = 0.0f;
    }

    return sendAlert;
}
