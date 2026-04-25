/**
 * @file    presence_detection.c
 * @brief   레이더 기반 존재 감지 상태 머신 구현
 *
 * 상태 전이:
 *   INIT → ABSENT ↔ DETECTING → PRESENT ↔ LEAVING → ABSENT
 */

#include "presence_detection.h"
#include <string.h>

#define IIR_ALPHA_DEFAULT  0.2f

void Presence_Init(PresenceContext_t *ctx, const PresenceConfig_t *config)
{
    memset(ctx, 0, sizeof(PresenceContext_t));
    ctx->config   = *config;
    ctx->state    = PRESENCE_STATE_INIT;
    ctx->alphaIIR = IIR_ALPHA_DEFAULT;
}

void Presence_Reset(PresenceContext_t *ctx)
{
    PresenceConfig_t savedCfg = ctx->config;
    memset(ctx, 0, sizeof(PresenceContext_t));
    ctx->config = savedCfg;
    ctx->state  = PRESENCE_STATE_INIT;
    ctx->alphaIIR = IIR_ALPHA_DEFAULT;
}

void Presence_SetThresholds(PresenceContext_t *ctx,
                            float macroThresh,
                            float microThresh)
{
    ctx->config.macroThreshold = macroThresh;
    ctx->config.microThreshold = microThresh;
}

/**
 * 이동 평균(IIR) 업데이트
 */
static float IIR_Update(float prev, float newVal, float alpha)
{
    return prev * (1.0f - alpha) + newVal * alpha;
}

/**
 * 감지된 포인트 중 가장 가까운 거리 반환
 */
static float FindClosestRange(const ProcessingResult_t *procRes)
{
    float minRange = 999.0f;
    for (uint16_t i = 0; i < procRes->numDetected; i++) {
        if (procRes->points[i].rangeMeter < minRange) {
            minRange = procRes->points[i].rangeMeter;
        }
    }
    return minRange;
}

void Presence_Update(PresenceContext_t *ctx,
                     const ProcessingResult_t *procRes,
                     PresenceResult_t *result)
{
    ctx->frameCount++;

    /* IIR 필터로 에너지 평활화 */
    ctx->avgMacroEnergy = IIR_Update(ctx->avgMacroEnergy,
                                     procRes->macroEnergy, ctx->alphaIIR);
    ctx->avgMicroEnergy = IIR_Update(ctx->avgMicroEnergy,
                                     procRes->microEnergy, ctx->alphaIIR);

    /* 감지 조건: macro 또는 micro 에너지가 임계값 초과 */
    bool macroDetected = (ctx->avgMacroEnergy > ctx->config.macroThreshold);
    bool microDetected = (ctx->avgMicroEnergy > ctx->config.microThreshold);
    bool motionDetected = macroDetected || microDetected;

    /* ──── 상태 머신 ──── */
    switch (ctx->state) {
    case PRESENCE_STATE_INIT:
        ctx->state      = PRESENCE_STATE_ABSENT;
        ctx->absentCount = 0;
        ctx->absentStartMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
        break;

    case PRESENCE_STATE_ABSENT:
        if (motionDetected) {
            ctx->state        = PRESENCE_STATE_DETECTING;
            ctx->confirmCount = 1;
        }
        break;

    case PRESENCE_STATE_DETECTING:
        if (motionDetected) {
            ctx->confirmCount++;
            if (ctx->confirmCount >= ctx->config.confirmFrames) {
                ctx->state          = PRESENCE_STATE_PRESENT;
                ctx->presentStartMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
                ctx->absentCount    = 0;
            }
        } else {
            ctx->state        = PRESENCE_STATE_ABSENT;
            ctx->confirmCount = 0;
            ctx->absentStartMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
        }
        break;

    case PRESENCE_STATE_PRESENT:
        if (!motionDetected) {
            ctx->state       = PRESENCE_STATE_LEAVING;
            ctx->absentCount = 1;
        }
        break;

    case PRESENCE_STATE_LEAVING:
        if (motionDetected) {
            ctx->state       = PRESENCE_STATE_PRESENT;
            ctx->absentCount = 0;
        } else {
            ctx->absentCount++;
            if (ctx->absentCount >= ctx->config.absentFrames) {
                ctx->state         = PRESENCE_STATE_ABSENT;
                ctx->absentStartMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
            }
        }
        break;

    default:
        ctx->state = PRESENCE_STATE_INIT;
        break;
    }

    /* ──── 결과 출력 ──── */
    result->state       = ctx->state;
    result->isPresent   = (ctx->state == PRESENCE_STATE_PRESENT) ||
                          (ctx->state == PRESENCE_STATE_LEAVING);
    result->macroEnergy = ctx->avgMacroEnergy;
    result->microEnergy = ctx->avgMicroEnergy;

    /* Confidence 계산: 에너지 비율 기반 (0.0 ~ 1.0) */
    float macroConf = ctx->avgMacroEnergy / (ctx->config.macroThreshold + 1e-10f);
    float microConf = ctx->avgMicroEnergy / (ctx->config.microThreshold + 1e-10f);
    float conf = (macroConf > microConf) ? macroConf : microConf;
    if (conf > 1.0f) conf = 1.0f;
    result->confidence = conf;

    /* 감지 거리 */
    result->detectedRangeM = FindClosestRange(procRes);

    /* 시간 정보 */
    uint32_t nowMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
    if (result->isPresent) {
        result->presentDurationMs = nowMs - ctx->presentStartMs;
        result->absentDurationMs  = 0;
    } else {
        result->presentDurationMs = 0;
        result->absentDurationMs  = nowMs - ctx->absentStartMs;
    }
}
