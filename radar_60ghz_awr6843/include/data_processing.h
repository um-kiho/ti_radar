/**
 * @file    data_processing.h
 * @brief   AWR6843AOP 레이더 신호 처리 파이프라인
 *
 * 처리 흐름: ADC Raw → Range FFT → Doppler FFT → CFAR → 포인트 클라우드
 */

#ifndef DATA_PROCESSING_H
#define DATA_PROCESSING_H

#include <stdint.h>
#include "radar_config.h"

/* ──────────────── 복소수 타입 ──────────────── */
typedef struct {
    int16_t real;
    int16_t imag;
} cmplx16_t;

typedef struct {
    float real;
    float imag;
} cmplx32f_t;

/* ──────────────── 검출 포인트 ──────────────── */
typedef struct {
    uint16_t rangeIdx;
    int16_t  dopplerIdx;
    float    rangeMeter;
    float    velocityMps;
    float    azimuthRad;    /* 방위각 (라디안) - 다중 인원 추적용 */
    float    snrDb;
    float    snrLinear;     /* SNR (선형) - gtrack 입력용 */
    float    peakPower;
} DetectedPoint_t;

/* ──────────────── 처리 결과 ──────────────── */
#define MAX_DETECTED_POINTS 128

typedef struct {
    DetectedPoint_t points[MAX_DETECTED_POINTS];
    uint16_t        numDetected;
    float           rangeProfile[RADAR_NUM_RANGE_BINS];
    float           totalEnergy;
    float           microEnergy;   /* Slow-time 에너지 (미세 움직임) */
    float           macroEnergy;   /* 대형 움직임 에너지 */
    uint32_t        frameNumber;
} ProcessingResult_t;

/* ──────────────── 내부 버퍼 (DSP 메모리에 배치) ──────────────── */
typedef struct {
    cmplx16_t  adcDataBuf[RADAR_NUM_RX][RADAR_CHIRPS_PER_FRAME][RADAR_ADC_SAMPLES];
    cmplx32f_t rangeFftBuf[RADAR_NUM_RX][RADAR_CHIRPS_PER_FRAME][RADAR_NUM_RANGE_BINS];
    cmplx32f_t dopplerFftBuf[RADAR_NUM_RX][RADAR_NUM_RANGE_BINS][RADAR_NUM_DOPPLER_BINS];
    float      powerMap[RADAR_NUM_RANGE_BINS][RADAR_NUM_DOPPLER_BINS];
    float      prevRangeProfile[RADAR_NUM_RANGE_BINS]; /* 이전 프레임 (배경 제거용) */
} DspBuffers_t;

/* ──────────────── 함수 프로토타입 ──────────────── */

/**
 * DSP 처리 초기화 (버퍼 클리어, 윈도우 함수 생성)
 */
void DSP_Processing_Init(DspBuffers_t *bufs);

/**
 * Range FFT 수행 (전체 chirp에 대해)
 * Hanning 윈도우 적용 후 1D FFT
 */
void DSP_RangeFFT(DspBuffers_t *bufs);

/**
 * Doppler FFT 수행 (각 range bin에 대해 slow-time FFT)
 */
void DSP_DopplerFFT(DspBuffers_t *bufs);

/**
 * 파워 맵 생성 (magnitude^2)
 */
void DSP_ComputePowerMap(DspBuffers_t *bufs);

/**
 * CA-CFAR 검출기
 */
uint16_t DSP_CFAR_Detect(const DspBuffers_t *bufs, DetectedPoint_t *points,
                         uint16_t maxPoints);

/**
 * 에너지 계산 (존재 감지용)
 *  - macro: 현재 프레임 Range Profile의 절대 에너지
 *  - micro: 이전 프레임과의 차이 에너지 (미세 움직임)
 */
void DSP_ComputeEnergy(DspBuffers_t *bufs, float *macroEnergy, float *microEnergy);

/**
 * 전체 파이프라인 실행 (한 프레임 처리)
 */
void DSP_ProcessFrame(DspBuffers_t *bufs, ProcessingResult_t *result);

#endif /* DATA_PROCESSING_H */
