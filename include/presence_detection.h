/**
 * @file    presence_detection.h
 * @brief   레이더 기반 존재 감지 상태 머신
 *
 * 감지 전략:
 *   1) Macro Motion: Range Profile 에너지 급변 → 사람 이동
 *   2) Micro Motion: 프레임 간 미세 변화 → 호흡/손동작 등 정적 존재
 *   3) Hysteresis: 오감지 방지를 위한 확정 프레임 카운트
 */

#ifndef PRESENCE_DETECTION_H
#define PRESENCE_DETECTION_H

#include <stdint.h>
#include <stdbool.h>
#include "radar_config.h"
#include "data_processing.h"

/* ──────────────── 상태 정의 ──────────────── */
typedef enum {
    PRESENCE_STATE_INIT = 0,
    PRESENCE_STATE_ABSENT,       /* 부재 */
    PRESENCE_STATE_DETECTING,    /* 감지 중 (확정 대기) */
    PRESENCE_STATE_PRESENT,      /* 존재 확정 */
    PRESENCE_STATE_LEAVING        /* 떠나는 중 (부재 대기) */
} PresenceState_t;

/* ──────────────── 존재 감지 결과 ──────────────── */
typedef struct {
    PresenceState_t state;
    bool            isPresent;
    float           confidence;       /* 0.0 ~ 1.0 */
    float           detectedRangeM;   /* 감지된 거리 */
    float           macroEnergy;
    float           microEnergy;
    uint32_t        presentDurationMs;
    uint32_t        absentDurationMs;
} PresenceResult_t;

/* ──────────────── 내부 컨텍스트 ──────────────── */
typedef struct {
    PresenceState_t  state;
    PresenceConfig_t config;
    uint16_t         confirmCount;
    uint16_t         absentCount;
    float            avgMacroEnergy;  /* 이동 평균 */
    float            avgMicroEnergy;
    float            alphaIIR;        /* IIR 필터 계수 */
    uint32_t         presentStartMs;
    uint32_t         absentStartMs;
    uint32_t         frameCount;
} PresenceContext_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

/**
 * 존재 감지 모듈 초기화
 */
void Presence_Init(PresenceContext_t *ctx, const PresenceConfig_t *config);

/**
 * 한 프레임의 처리 결과를 입력받아 존재 판정
 * @param ctx      존재 감지 컨텍스트
 * @param procRes  DSP 처리 결과
 * @param result   [out] 존재 감지 결과
 */
void Presence_Update(PresenceContext_t *ctx,
                     const ProcessingResult_t *procRes,
                     PresenceResult_t *result);

/**
 * 상태 리셋
 */
void Presence_Reset(PresenceContext_t *ctx);

/**
 * 런타임 파라미터 변경
 */
void Presence_SetThresholds(PresenceContext_t *ctx,
                            float macroThresh,
                            float microThresh);

#endif /* PRESENCE_DETECTION_H */
