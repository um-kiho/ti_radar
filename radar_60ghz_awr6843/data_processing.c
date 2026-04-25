/**
 * @file    data_processing.c
 * @brief   레이더 신호 처리 파이프라인 구현
 *
 * 처리 흐름:
 *   ADC Raw Data → Windowing → Range FFT → Doppler FFT
 *   → Power Map → CFAR Detection → Point Cloud
 */

#include "data_processing.h"
#include <string.h>
#include <math.h>

/*
 * TI DSPLIB는 C674x DSP 전용 — MSS(ARM) 빌드에서는 소프트웨어 FFT 사용
 * DSP 코어에서 빌드 시: #include <ti/dsplib/dsplib.h>
 */

/* ──────────────── Hanning 윈도우 테이블 ──────────────── */
static float s_hanningWin[RADAR_ADC_SAMPLES];

/* ──────────────── 내부 함수 ──────────────── */

static void GenerateHanningWindow(float *win, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        win[i] = 0.5f * (1.0f - cosf(2.0f * 3.14159265f * (float)i / (float)(len - 1)));
    }
}

/**
 * In-place Radix-2 DIT FFT (float complex)
 * 실제 환경에서는 TI DSPLIB의 DSPF_sp_fftSPxSP() 사용 권장
 */
static void FFT_Complex(cmplx32f_t *data, uint16_t N)
{
    /* 비트 리버설 */
    uint16_t j = 0;
    for (uint16_t i = 1; i < N - 1; i++) {
        uint16_t bit = N >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            cmplx32f_t tmp = data[i];
            data[i] = data[j];
            data[j] = tmp;
        }
    }

    /* 버터플라이 연산 */
    for (uint16_t step = 2; step <= N; step <<= 1) {
        float angle = -2.0f * 3.14159265f / (float)step;
        cmplx32f_t wStep;
        wStep.real = cosf(angle);
        wStep.imag = sinf(angle);

        for (uint16_t k = 0; k < N; k += step) {
            cmplx32f_t w = {1.0f, 0.0f};
            uint16_t half = step >> 1;
            for (uint16_t m = 0; m < half; m++) {
                cmplx32f_t t;
                t.real = w.real * data[k + m + half].real
                       - w.imag * data[k + m + half].imag;
                t.imag = w.real * data[k + m + half].imag
                       + w.imag * data[k + m + half].real;

                cmplx32f_t u = data[k + m];
                data[k + m].real      = u.real + t.real;
                data[k + m].imag      = u.imag + t.imag;
                data[k + m + half].real = u.real - t.real;
                data[k + m + half].imag = u.imag - t.imag;

                float wNew = w.real * wStep.real - w.imag * wStep.imag;
                w.imag     = w.real * wStep.imag + w.imag * wStep.real;
                w.real     = wNew;
            }
        }
    }
}

/* ──────────────── 공개 함수 ──────────────── */

void DSP_Processing_Init(DspBuffers_t *bufs)
{
    memset(bufs, 0, sizeof(DspBuffers_t));
    GenerateHanningWindow(s_hanningWin, RADAR_ADC_SAMPLES);
}

void DSP_RangeFFT(DspBuffers_t *bufs)
{
    for (uint8_t rx = 0; rx < RADAR_NUM_RX; rx++) {
        for (uint16_t chirp = 0; chirp < RADAR_CHIRPS_PER_FRAME; chirp++) {
            /* ADC 데이터 → float 변환 + 윈도우 적용 */
            for (uint16_t s = 0; s < RADAR_ADC_SAMPLES; s++) {
                float win = s_hanningWin[s];
                bufs->rangeFftBuf[rx][chirp][s].real =
                    (float)bufs->adcDataBuf[rx][chirp][s].real * win;
                bufs->rangeFftBuf[rx][chirp][s].imag =
                    (float)bufs->adcDataBuf[rx][chirp][s].imag * win;
            }
            /* Range FFT */
            FFT_Complex(bufs->rangeFftBuf[rx][chirp], RADAR_NUM_RANGE_BINS);
        }
    }
}

void DSP_DopplerFFT(DspBuffers_t *bufs)
{
    cmplx32f_t tempCol[RADAR_NUM_DOPPLER_BINS];

    for (uint8_t rx = 0; rx < RADAR_NUM_RX; rx++) {
        for (uint16_t rBin = 0; rBin < RADAR_NUM_RANGE_BINS; rBin++) {
            /* 각 range bin에 대해 slow-time 데이터 추출 */
            for (uint16_t chirp = 0; chirp < RADAR_CHIRPS_PER_FRAME; chirp++) {
                tempCol[chirp] = bufs->rangeFftBuf[rx][chirp][rBin];
            }
            /* Doppler FFT */
            FFT_Complex(tempCol, RADAR_NUM_DOPPLER_BINS);

            /* 결과 저장 */
            for (uint16_t dBin = 0; dBin < RADAR_NUM_DOPPLER_BINS; dBin++) {
                bufs->dopplerFftBuf[rx][rBin][dBin] = tempCol[dBin];
            }
        }
    }
}

void DSP_ComputePowerMap(DspBuffers_t *bufs)
{
    for (uint16_t rBin = 0; rBin < RADAR_NUM_RANGE_BINS; rBin++) {
        for (uint16_t dBin = 0; dBin < RADAR_NUM_DOPPLER_BINS; dBin++) {
            float power = 0.0f;
            /* Non-coherent integration: RX 안테나 전체 파워 합산 */
            for (uint8_t rx = 0; rx < RADAR_NUM_RX; rx++) {
                float re = bufs->dopplerFftBuf[rx][rBin][dBin].real;
                float im = bufs->dopplerFftBuf[rx][rBin][dBin].imag;
                power += (re * re + im * im);
            }
            bufs->powerMap[rBin][dBin] = power;
        }
    }
}

/**
 * RX 안테나 배열에서 방위각(Azimuth) 추정
 * 4 RX 안테나 (lambda/2 간격) DFT 기반 각도 추정
 */
static float EstimateAzimuth(const DspBuffers_t *bufs, uint16_t rBin, uint16_t dBin)
{
    #define AZ_FFT_SIZE 16
    float maxMag = 0.0f;
    int peakBin = 0;

    for (int k = 0; k < AZ_FFT_SIZE; k++) {
        float sumR = 0.0f, sumI = 0.0f;
        for (uint8_t n = 0; n < RADAR_NUM_RX; n++) {
            float ang = -2.0f * 3.14159265f * (float)k * (float)n / (float)AZ_FFT_SIZE;
            float cosA = cosf(ang);
            float sinA = sinf(ang);
            float re = bufs->dopplerFftBuf[n][rBin][dBin].real;
            float im = bufs->dopplerFftBuf[n][rBin][dBin].imag;
            sumR += re * cosA - im * sinA;
            sumI += re * sinA + im * cosA;
        }
        float mag = sumR * sumR + sumI * sumI;
        if (mag > maxMag) {
            maxMag = mag;
            peakBin = k;
        }
    }

    int shiftedBin = (peakBin >= AZ_FFT_SIZE / 2) ? (peakBin - AZ_FFT_SIZE) : peakBin;
    float sinTheta = (float)shiftedBin / (float)(AZ_FFT_SIZE / 2);
    if (sinTheta > 1.0f) sinTheta = 1.0f;
    if (sinTheta < -1.0f) sinTheta = -1.0f;

    return asinf(sinTheta);
    #undef AZ_FFT_SIZE
}

uint16_t DSP_CFAR_Detect(const DspBuffers_t *bufs, DetectedPoint_t *points,
                         uint16_t maxPoints)
{
    uint16_t numDet = 0;
    const uint16_t guard  = CFAR_GUARD_CELLS;
    const uint16_t train  = CFAR_TRAINING_CELLS;
    const float    threshScale = powf(10.0f, CFAR_THRESHOLD_SCALE / 10.0f);

    /* 관심 영역 range bin 범위 계산 */
    uint16_t nearBin = (uint16_t)(PRESENCE_NEAR_RANGE_M / RADAR_RANGE_RES_M);
    uint16_t farBin  = (uint16_t)(PRESENCE_FAR_RANGE_M  / RADAR_RANGE_RES_M);
    if (farBin >= RADAR_NUM_RANGE_BINS) farBin = RADAR_NUM_RANGE_BINS - 1;

    for (uint16_t rBin = nearBin; rBin <= farBin; rBin++) {
        for (uint16_t dBin = 0; dBin < RADAR_NUM_DOPPLER_BINS; dBin++) {
            float cellUnderTest = bufs->powerMap[rBin][dBin];

            /* CA-CFAR: 양쪽 training cells 평균 */
            float noiseSum = 0.0f;
            uint16_t count = 0;

            for (int16_t k = -(int16_t)(guard + train);
                 k <= (int16_t)(guard + train); k++) {
                if (k == 0) continue;
                if ((uint16_t)((int16_t)k < 0 ? -k : k) <= guard) continue;

                int16_t idx = (int16_t)rBin + k;
                if (idx < 0 || idx >= (int16_t)RADAR_NUM_RANGE_BINS) continue;

                noiseSum += bufs->powerMap[idx][dBin];
                count++;
            }

            if (count == 0) continue;
            float noiseAvg  = noiseSum / (float)count;
            float threshold = noiseAvg * threshScale;

            if (cellUnderTest > threshold && numDet < maxPoints) {
                float snrLin = cellUnderTest / (noiseAvg + 1e-10f);
                points[numDet].rangeIdx    = rBin;
                points[numDet].dopplerIdx  = (int16_t)dBin - (int16_t)(RADAR_NUM_DOPPLER_BINS / 2);
                points[numDet].rangeMeter  = (float)rBin * RADAR_RANGE_RES_M;
                points[numDet].velocityMps = (float)points[numDet].dopplerIdx * RADAR_VELOCITY_RES_M_S;
                points[numDet].azimuthRad  = EstimateAzimuth(bufs, rBin, dBin);
                points[numDet].peakPower   = cellUnderTest;
                points[numDet].snrDb       = 10.0f * log10f(snrLin);
                points[numDet].snrLinear   = snrLin;
                numDet++;
            }
        }
    }
    return numDet;
}

void DSP_ComputeEnergy(DspBuffers_t *bufs, float *macroEnergy, float *microEnergy)
{
    float macro = 0.0f;
    float micro = 0.0f;

    uint16_t nearBin = (uint16_t)(PRESENCE_NEAR_RANGE_M / RADAR_RANGE_RES_M);
    uint16_t farBin  = (uint16_t)(PRESENCE_FAR_RANGE_M  / RADAR_RANGE_RES_M);
    if (farBin >= RADAR_NUM_RANGE_BINS) farBin = RADAR_NUM_RANGE_BINS - 1;

    /* Range Profile 생성 (전 Doppler bin 합산) + 에너지 계산 */
    for (uint16_t rBin = nearBin; rBin <= farBin; rBin++) {
        float binPower = 0.0f;
        for (uint16_t dBin = 0; dBin < RADAR_NUM_DOPPLER_BINS; dBin++) {
            binPower += bufs->powerMap[rBin][dBin];
        }
        /* 현재 range profile */
        float current = sqrtf(binPower);

        /* Macro: 현재 프레임의 절대 에너지 */
        macro += current;

        /* Micro: 이전 프레임과의 변화량 (미세 움직임 감지) */
        float diff = current - bufs->prevRangeProfile[rBin];
        micro += diff * diff;

        bufs->prevRangeProfile[rBin] = current;
    }

    *macroEnergy = macro;
    *microEnergy = sqrtf(micro);
}

void DSP_ProcessFrame(DspBuffers_t *bufs, ProcessingResult_t *result)
{
    static uint32_t s_frameCount = 0;

    /* 1. Range FFT */
    DSP_RangeFFT(bufs);

    /* 2. Doppler FFT */
    DSP_DopplerFFT(bufs);

    /* 3. Power Map */
    DSP_ComputePowerMap(bufs);

    /* 4. CFAR Detection */
    result->numDetected = DSP_CFAR_Detect(bufs, result->points, MAX_DETECTED_POINTS);

    /* 5. Energy computation (for presence detection) */
    DSP_ComputeEnergy(bufs, &result->macroEnergy, &result->microEnergy);
    result->totalEnergy = result->macroEnergy + result->microEnergy;

    /* 6. Range Profile 복사 */
    uint16_t nearBin = (uint16_t)(PRESENCE_NEAR_RANGE_M / RADAR_RANGE_RES_M);
    uint16_t farBin  = (uint16_t)(PRESENCE_FAR_RANGE_M  / RADAR_RANGE_RES_M);
    if (farBin >= RADAR_NUM_RANGE_BINS) farBin = RADAR_NUM_RANGE_BINS - 1;
    for (uint16_t i = nearBin; i <= farBin; i++) {
        result->rangeProfile[i] = bufs->prevRangeProfile[i];
    }

    result->frameNumber = s_frameCount++;
}
