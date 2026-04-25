/**
 * @file    people_tracking.c
 * @brief   TI gtrack 기반 다중 인원 추적 구현
 *
 * gtrack 라이브러리 래퍼:
 *   - CFAR DetectedPoint_t → GTRACK_measurementPoint 변환
 *   - gtrack_create/step/delete 호출
 *   - 추적 결과를 TrackedPerson_t 구조체로 변환
 */

#include "people_tracking.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdarg.h>

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

/* ════════════════════════════════════════════════════════════
 *  gtrack 외부 의존 함수 (gtrack.h의 Dependencies 섹션)
 * ════════════════════════════════════════════════════════════ */

void *gtrack_alloc(uint32_t numElements, uint32_t sizeInBytes)
{
    return malloc((size_t)numElements * (size_t)sizeInBytes);
}

void gtrack_free(void *pFree, uint32_t sizeInBytes)
{
    (void)sizeInBytes;
    free(pFree);
}

void gtrack_log(GTRACK_VERBOSE_TYPE level, const char *format, ...)
{
    (void)level;
    (void)format;
}

/* ════════════════════════════════════════════════════════════
 *  초기화
 * ════════════════════════════════════════════════════════════ */

void Tracking_Init(TrackingContext_t *ctx)
{
    int32_t errCode;

    memset(ctx, 0, sizeof(TrackingContext_t));

    /* ── Gating 파라미터 ── */
    ctx->gatingParams.gain          = TRACKING_GATE_GAIN;
    ctx->gatingParams.limits.depth  = 3.0f;   /* range gate (m) */
    ctx->gatingParams.limits.width  = 2.0f;   /* angle gate (rad) */
    ctx->gatingParams.limits.height = 0.0f;   /* 2D 미사용 */
    ctx->gatingParams.limits.vel    = 2.0f;   /* doppler gate (m/s) */

    /* ── Allocation 파라미터 (새 트랙 생성 조건) ── */
    ctx->allocParams.snrThre          = TRACKING_ALLOC_SNR_THRE;
    ctx->allocParams.snrThreObscured  = TRACKING_ALLOC_SNR_THRE * 2.0f;
    ctx->allocParams.velocityThre     = 0.1f;
    ctx->allocParams.pointsThre       = TRACKING_ALLOC_POINTS_THRE;
    ctx->allocParams.maxDistanceThre  = 4.0f;  /* squared distance (m²) */
    ctx->allocParams.maxVelThre       = 2.0f;

    /* ── State management 파라미터 ── */
    ctx->stateParams.det2actThre     = TRACKING_DET2ACT_THRE;
    ctx->stateParams.det2freeThre    = 5U;
    ctx->stateParams.active2freeThre = TRACKING_ACTIVE2FREE_THRE;
    ctx->stateParams.static2freeThre = TRACKING_STATIC2FREE_THRE;
    ctx->stateParams.exit2freeThre   = 10U;
    ctx->stateParams.sleep2freeThre  = 600U;

    /* ── Scenery (감지 영역) ── */
    ctx->sceneryParams.sensorPosition.x  = 0.0f;
    ctx->sceneryParams.sensorPosition.y  = 0.0f;
    ctx->sceneryParams.sensorPosition.z  = 0.0f;
    ctx->sceneryParams.sensorOrientation.azimTilt  = 0.0f;
    ctx->sceneryParams.sensorOrientation.elevTilt  = 0.0f;

    ctx->sceneryParams.numBoundaryBoxes = 1U;
    ctx->sceneryParams.boundaryBox[0].x1 = TRACKING_BOUNDARY_LEFT_M;
    ctx->sceneryParams.boundaryBox[0].x2 = TRACKING_BOUNDARY_RIGHT_M;
    ctx->sceneryParams.boundaryBox[0].y1 = TRACKING_BOUNDARY_NEAR_M;
    ctx->sceneryParams.boundaryBox[0].y2 = TRACKING_BOUNDARY_FAR_M;
    ctx->sceneryParams.boundaryBox[0].z1 = 0.0f;
    ctx->sceneryParams.boundaryBox[0].z2 = 0.0f;

    ctx->sceneryParams.numStaticBoxes = 1U;
    ctx->sceneryParams.staticBox[0].x1 = TRACKING_BOUNDARY_LEFT_M  + 0.5f;
    ctx->sceneryParams.staticBox[0].x2 = TRACKING_BOUNDARY_RIGHT_M - 0.5f;
    ctx->sceneryParams.staticBox[0].y1 = TRACKING_BOUNDARY_NEAR_M  + 0.2f;
    ctx->sceneryParams.staticBox[0].y2 = TRACKING_BOUNDARY_FAR_M   - 0.5f;
    ctx->sceneryParams.staticBox[0].z1 = 0.0f;
    ctx->sceneryParams.staticBox[0].z2 = 0.0f;

    /* ── Presence detection ── */
    ctx->presenceParams.pointsThre       = 3U;
    ctx->presenceParams.velocityThre     = 0.1f;
    ctx->presenceParams.on2offThre       = 30U;
    ctx->presenceParams.numOccupancyBoxes = 1U;
    ctx->presenceParams.occupancyBox[0]  = ctx->sceneryParams.boundaryBox[0];

    /* ── Advanced 파라미터 구조체 연결 ── */
    ctx->advParams.gatingParams     = &ctx->gatingParams;
    ctx->advParams.allocationParams = &ctx->allocParams;
    ctx->advParams.stateParams      = &ctx->stateParams;
    ctx->advParams.sceneryParams    = &ctx->sceneryParams;
    ctx->advParams.presenceParams   = &ctx->presenceParams;

    /* ── Module config ── */
    ctx->config.stateVectorType         = GTRACK_STATE_VECTORS_2DA;
    ctx->config.verbose                 = GTRACK_VERBOSE_NONE;
    ctx->config.maxNumPoints            = MAX_DETECTED_POINTS;
    ctx->config.maxNumTracks            = TRACKING_MAX_PERSONS;
    ctx->config.initialRadialVelocity   = 0.0f;
    ctx->config.maxRadialVelocity       = RADAR_MAX_VELOCITY_M_S;
    ctx->config.radialVelocityResolution = RADAR_VELOCITY_RES_M_S;
    ctx->config.maxAcceleration[0]      = TRACKING_MAX_ACCEL_XY;
    ctx->config.maxAcceleration[1]      = TRACKING_MAX_ACCEL_XY;
    ctx->config.maxAcceleration[2]      = 0.0f;
    ctx->config.deltaT                  = (float)RADAR_FRAME_PERIOD_MS;
    ctx->config.advParams               = &ctx->advParams;

    /* ── gtrack 인스턴스 생성 ── */
    ctx->gtrackHandle = gtrack_create(&ctx->config, &errCode);
}

/* ════════════════════════════════════════════════════════════
 *  프레임 처리
 * ════════════════════════════════════════════════════════════ */

void Tracking_Step(TrackingContext_t *ctx,
                   const ProcessingResult_t *procRes,
                   TrackingResult_t *result)
{
    if (ctx->gtrackHandle == NULL) {
        result->numPersons = 0;
        result->presence   = 0;
        return;
    }

    ctx->frameCount++;

    /* ── CFAR 포인트 → gtrack 측정 포인트 변환 ── */
    uint16_t numPts = procRes->numDetected;
    if (numPts > MAX_DETECTED_POINTS) {
        numPts = MAX_DETECTED_POINTS;
    }

    for (uint16_t i = 0; i < numPts; i++) {
        ctx->pointBuf[i].vector.range   = procRes->points[i].rangeMeter;
        ctx->pointBuf[i].vector.angle   = procRes->points[i].azimuthRad;
        ctx->pointBuf[i].vector.doppler = procRes->points[i].velocityMps;
        ctx->pointBuf[i].snr            = procRes->points[i].snrLinear;
    }

    /* ── gtrack 스텝 실행 ── */
    uint16_t numTargets = 0;
    uint8_t  presence   = 0;

    gtrack_step(ctx->gtrackHandle,
                ctx->pointBuf, NULL, numPts,
                ctx->targetBuf, &numTargets,
                ctx->targetIndex, NULL,
                &presence, NULL);

    /* ── 결과 변환 ── */
    result->numPersons  = (numTargets > TRACKING_MAX_PERSONS)
                        ? TRACKING_MAX_PERSONS : (uint8_t)numTargets;
    result->presence    = presence;
    result->frameNumber = ctx->frameCount;

    for (uint8_t i = 0; i < result->numPersons; i++) {
        TrackedPerson_t  *p = &result->persons[i];
        GTRACK_targetDesc *t = &ctx->targetBuf[i];

        p->id       = (uint8_t)t->tid;
        p->active   = true;
        p->posX     = t->S[0];
        p->posY     = t->S[1];
        p->velX     = t->S[2];
        p->velY     = t->S[3];
        p->accX     = t->S[4];
        p->accY     = t->S[5];
        p->rangeM   = sqrtf(t->S[0] * t->S[0] + t->S[1] * t->S[1]);
        p->azimuthDeg  = atan2f(t->S[0], t->S[1]) * (180.0f / M_PI);
        p->radialVelMps = (t->S[0] * t->S[2] + t->S[1] * t->S[3])
                        / (p->rangeM + 1e-6f);
        p->confidence  = t->confidenceLevel;
        p->dimWidth    = t->dim[1];
        p->dimDepth    = t->dim[0];
    }

    for (uint8_t i = result->numPersons; i < TRACKING_MAX_PERSONS; i++) {
        memset(&result->persons[i], 0, sizeof(TrackedPerson_t));
    }
}

/* ════════════════════════════════════════════════════════════
 *  해제
 * ════════════════════════════════════════════════════════════ */

void Tracking_Delete(TrackingContext_t *ctx)
{
    if (ctx->gtrackHandle != NULL) {
        gtrack_delete(ctx->gtrackHandle);
        ctx->gtrackHandle = NULL;
    }
}
