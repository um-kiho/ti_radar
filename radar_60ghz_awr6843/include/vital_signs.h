/**
 * @file    vital_signs.h
 * @brief   60GHz 레이더 비접촉 생체 신호 측정 (심박 + 호흡)
 *
 * 원리:
 *   60GHz 레이더는 가슴 벽의 미세 변위를 감지:
 *     - 호흡: 1~12mm 변위 @ 0.1~0.5 Hz (6~30 breaths/min)
 *     - 심박: 0.1~0.5mm 변위 @ 0.8~2.0 Hz (48~120 bpm)
 *
 * 처리 흐름:
 *   Range FFT → 대상 Range Bin 선택 → 위상(Phase) 추출
 *   → DC 제거 → 대역통과 필터(BPF) → FFT → 피크 검출
 *   → 호흡률(BPM) / 심박수(BPM) 출력
 */

#ifndef VITAL_SIGNS_H
#define VITAL_SIGNS_H

#include <stdint.h>
#include <stdbool.h>
#include "radar_config.h"
#include "data_processing.h"

/* ──────────────── 무호흡 심각도 ──────────────── */
typedef enum {
    APNEA_SEVERITY_NONE   = 0,   /* 정상 호흡 */
    APNEA_SEVERITY_MILD   = 1,   /* 경미 (10~20초) */
    APNEA_SEVERITY_MOD    = 2,   /* 중등 (20~40초) */
    APNEA_SEVERITY_SEVERE = 3    /* 심각 (40초 이상) */
} ApneaSeverity_t;

/* ──────────────── 무호흡 감지 상태 ──────────────── */
typedef enum {
    APNEA_STATE_NORMAL    = 0,   /* 정상 호흡 중 */
    APNEA_STATE_SUSPECT   = 1,   /* 호흡 약화/미감지 (타이머 진행 중) */
    APNEA_STATE_APNEA     = 2,   /* 무호흡 확정 (타임아웃 초과) */
    APNEA_STATE_RECOVERY  = 3    /* 호흡 복귀 중 (정상 복귀 확인 대기) */
} ApneaState_t;

/* ──────────────── 무호흡 감지 결과 ──────────────── */
typedef struct {
    ApneaState_t    state;
    ApneaSeverity_t severity;
    bool            isApnea;           /* 무호흡 여부 */
    float           noBreathDurationS; /* 호흡 미감지 지속 시간 (초) */
    float           breathAmplitude;   /* 현재 호흡 파형 진폭 */
    float           breathConfidence;  /* 현재 호흡 신뢰도 */
    uint32_t        apneaEventCount;   /* 누적 무호흡 이벤트 횟수 */
    uint32_t        totalApneaDurationS; /* 누적 무호흡 총 시간 (초) */
    uint32_t        frameNumber;
} ApneaResult_t;

/* ──────────────── 생체 신호 결과 ──────────────── */
typedef struct {
    float    breathRateBpm;     /* 호흡수 (breaths per minute) */
    float    heartRateBpm;      /* 심박수 (beats per minute) */
    float    breathConfidence;  /* 호흡 측정 신뢰도 (0.0~1.0) */
    float    heartConfidence;   /* 심박 측정 신뢰도 (0.0~1.0) */
    float    breathWaveform;    /* 현재 호흡 파형 값 (시각화용) */
    float    heartWaveform;     /* 현재 심박 파형 값 (시각화용) */
    float    targetRangeM;      /* 감지된 대상 거리 */
    bool     isValid;           /* 측정 유효 여부 */
    uint32_t frameNumber;
} VitalSignsResult_t;

/* ──────────────── 내부 컨텍스트 ──────────────── */
typedef struct {
    /* 위상 히스토리 (순환 버퍼) */
    float    phaseBuf[VITAL_PHASE_BUF_LEN];
    uint16_t phaseIdx;
    uint16_t phaseCount;           /* 수집된 샘플 수 */

    /* 대역 필터링된 신호 */
    float    breathSignal[VITAL_PHASE_BUF_LEN];
    float    heartSignal[VITAL_PHASE_BUF_LEN];

    /* IIR 필터 상태 (2차 Butterworth) */
    float    breathBpfState[4];    /* x[n-1], x[n-2], y[n-1], y[n-2] */
    float    heartBpfState[4];

    /* 대상 추적 */
    uint16_t targetRangeBin;
    float    prevPhase;
    float    unwrappedPhase;
    float    dcRemoveAccum;        /* DC 제거용 이동 평균 */

    /* 이전 결과 (평활화) */
    float    avgBreathRate;
    float    avgHeartRate;

    /* 출력 타이밍 */
    uint32_t lastOutputMs;
    uint32_t frameCount;

    /* ── 무호흡 감지 상태 ── */
    ApneaState_t apneaState;
    uint32_t     noBreathStartMs;     /* 호흡 미감지 시작 시각 */
    uint32_t     recoveryStartMs;     /* 호흡 복귀 시작 시각 */
    uint32_t     lastApneaAlertMs;    /* 마지막 경보 전송 시각 */
    uint32_t     apneaEventCount;     /* 누적 무호흡 이벤트 수 */
    uint32_t     totalApneaDurationMs;/* 누적 무호흡 시간 (ms) */
    uint32_t     apneaTimeoutMs;      /* 무호흡 판정 시간 (ms, 런타임 변경 가능) */
    float        breathAmpAccum;      /* 호흡 진폭 이동 평균 */
    float        peakBreathAmp;       /* 현재 호흡 사이클 최대 진폭 */
} VitalSignsContext_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

/**
 * 생체 신호 모듈 초기화
 */
void VitalSigns_Init(VitalSignsContext_t *ctx);

/**
 * 한 프레임 처리: Range FFT 결과에서 위상 추출 후 누적
 *
 * @param ctx      생체 신호 컨텍스트
 * @param bufs     DSP 처리 버퍼 (Range FFT 완료 상태)
 * @param result   [out] 생체 신호 결과 (유효할 때만 갱신)
 * @return true = 새 결과 출력 가능, false = 아직 누적 중
 */
bool VitalSigns_ProcessFrame(VitalSignsContext_t *ctx,
                             const DspBuffers_t *bufs,
                             VitalSignsResult_t *result);

/**
 * 대상 Range Bin 자동 선택 (최대 에너지 기반)
 */
uint16_t VitalSigns_FindTargetBin(const DspBuffers_t *bufs);

/**
 * 리셋
 */
void VitalSigns_Reset(VitalSignsContext_t *ctx);

/**
 * 무호흡 판정 시간 런타임 설정
 * @param timeoutSec  무호흡 판정 시간 (초)
 */
void VitalSigns_SetApneaTimeout(VitalSignsContext_t *ctx, uint32_t timeoutSec);

/**
 * 무호흡 감지 업데이트 (매 프레임 호출)
 *
 * 호흡 파형 진폭과 신뢰도를 모니터링하여 무호흡 상태 판정.
 * 설정된 시간(APNEA_TIMEOUT_SEC) 이상 호흡이 감지되지 않으면
 * 무호흡(APNEA)으로 판정.
 *
 * @param ctx     생체 신호 컨텍스트
 * @param result  [out] 무호흡 감지 결과
 * @return true = 무호흡 경보 전송 필요 (새 이벤트 또는 반복 주기)
 */
bool VitalSigns_UpdateApnea(VitalSignsContext_t *ctx, ApneaResult_t *result);

/**
 * 무호흡 통계 리셋
 */
void VitalSigns_ResetApneaStats(VitalSignsContext_t *ctx);

#endif /* VITAL_SIGNS_H */
