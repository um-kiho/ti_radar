/**
 * @file    people_tracking.h
 * @brief   TI gtrack 기반 다중 인원 추적 모듈 (최대 6명)
 *
 * gtrack 라이브러리:
 *   - 포인트 클라우드 → 사람별 그룹화 → 칼만 필터 추적
 *   - 2D 모드: (Range, Azimuth, Doppler) 입력 → (X, Y) 카르테시안 추적
 *   - Extended Kalman Filter + 상수 가속도 모델 (2DA)
 */

#ifndef PEOPLE_TRACKING_H
#define PEOPLE_TRACKING_H

#include <stdint.h>
#include <stdbool.h>
#include "radar_config.h"
#include "data_processing.h"

#define GTRACK_2D
#include <ti/alg/gtrack/gtrack.h>

/* ──────────────── 추적된 인원 정보 ──────────────── */
typedef struct {
    uint8_t  id;              /* 추적 ID (0~249) */
    bool     active;
    float    posX;            /* X 위치 (m) - 횡방향 */
    float    posY;            /* Y 위치 (m) - 종방향(거리) */
    float    velX;            /* X 속도 (m/s) */
    float    velY;            /* Y 속도 (m/s) */
    float    accX;            /* X 가속도 (m/s²) */
    float    accY;            /* Y 가속도 (m/s²) */
    float    rangeM;          /* 거리 (m) = sqrt(posX²+posY²) */
    float    azimuthDeg;      /* 방위각 (도) */
    float    radialVelMps;    /* 반경 방향 속도 (m/s) */
    float    confidence;      /* 신뢰도 (0.0~1.0) */
    float    dimWidth;        /* 추정 폭 (m) */
    float    dimDepth;        /* 추정 깊이 (m) */
} TrackedPerson_t;

/* ──────────────── 추적 결과 ──────────────── */
typedef struct {
    uint8_t          numPersons;
    TrackedPerson_t  persons[TRACKING_MAX_PERSONS];
    uint8_t          presence;      /* gtrack 존재 감지 결과 */
    uint32_t         frameNumber;
} TrackingResult_t;

/* ──────────────── 추적 컨텍스트 ──────────────── */
typedef struct {
    void                       *gtrackHandle;
    GTRACK_moduleConfig         config;
    GTRACK_gatingParams         gatingParams;
    GTRACK_allocationParams     allocParams;
    GTRACK_stateParams          stateParams;
    GTRACK_sceneryParams        sceneryParams;
    GTRACK_presenceParams       presenceParams;
    GTRACK_advancedParameters   advParams;
    GTRACK_measurementPoint     pointBuf[MAX_DETECTED_POINTS];
    GTRACK_targetDesc           targetBuf[TRACKING_MAX_PERSONS];
    uint8_t                     targetIndex[MAX_DETECTED_POINTS];
    uint32_t                    frameCount;
} TrackingContext_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

/**
 * gtrack 인스턴스 생성 및 파라미터 설정
 */
void Tracking_Init(TrackingContext_t *ctx);

/**
 * 한 프레임의 CFAR 결과를 입력받아 다중 인원 추적 수행
 *
 * @param ctx      추적 컨텍스트
 * @param procRes  DSP 처리 결과 (포인트 클라우드)
 * @param result   [out] 추적 결과
 */
void Tracking_Step(TrackingContext_t *ctx,
                   const ProcessingResult_t *procRes,
                   TrackingResult_t *result);

/**
 * gtrack 인스턴스 해제
 */
void Tracking_Delete(TrackingContext_t *ctx);

#endif /* PEOPLE_TRACKING_H */
