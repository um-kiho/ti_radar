/**
 * @file    vital_signs.c
 * @brief   60GHz 레이더 비접촉 생체 신호 측정 구현
 *
 * 알고리즘:
 *   1) Range FFT에서 대상 range bin의 복소 값 추출
 *   2) 프레임 간 위상(phase) 차분 → 가슴 벽 변위에 비례
 *   3) Phase Unwrapping (2π 경계 보정)
 *   4) DC 제거 (이동 평균)
 *   5) 대역통과 필터(BPF):
 *        호흡: 0.1~0.5 Hz  /  심박: 0.8~2.0 Hz
 *   6) FFT 스펙트럼 분석 → 피크 주파수 검출
 *   7) BPM 변환 및 신뢰도 계산
 */

#include "vital_signs.h"
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

/* ──────────────── 2차 IIR BPF 계수 ──────────────── */

/*
 * Butterworth 2nd order BPF 계수 (사전 계산)
 * 샘플링 주파수 = 1 / RADAR_FRAME_PERIOD_MS * 1000 = 20 Hz
 *
 * 호흡 필터: 0.1 ~ 0.5 Hz
 * 심박 필터: 0.8 ~ 2.0 Hz
 *
 * Transfer function: H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 */

typedef struct {
    float b0, b1, b2;
    float a1, a2;
} BiquadCoeffs_t;

/* 호흡 BPF: fc1=0.1Hz, fc2=0.5Hz, fs=20Hz */
static const BiquadCoeffs_t s_breathBpf = {
    .b0 =  0.06745527f,
    .b1 =  0.0f,
    .b2 = -0.06745527f,
    .a1 = -1.8005898f,
    .a2 =  0.8650895f
};

/* 심박 BPF: fc1=0.8Hz, fc2=2.0Hz, fs=20Hz */
static const BiquadCoeffs_t s_heartBpf = {
    .b0 =  0.17267347f,
    .b1 =  0.0f,
    .b2 = -0.17267347f,
    .a1 = -1.3205657f,
    .a2 =  0.6546531f
};

/* ──────────────── 내부 함수 ──────────────── */

/**
 * 2차 IIR 필터 (Direct Form I)
 */
static float Biquad_Process(const BiquadCoeffs_t *c, float *state, float x)
{
    float y = c->b0 * x + c->b1 * state[0] + c->b2 * state[1]
              - c->a1 * state[2] - c->a2 * state[3];

    state[1] = state[0];  /* x[n-2] = x[n-1] */
    state[0] = x;          /* x[n-1] = x[n]   */
    state[3] = state[2];  /* y[n-2] = y[n-1] */
    state[2] = y;          /* y[n-1] = y[n]   */

    return y;
}

/**
 * Phase Unwrapping: 연속 위상으로 변환
 */
static float PhaseUnwrap(float prevPhase, float curPhase, float *unwrapped)
{
    float diff = curPhase - prevPhase;

    /* ±π 경계 보정 */
    while (diff > M_PI)  diff -= 2.0f * M_PI;
    while (diff < -M_PI) diff += 2.0f * M_PI;

    *unwrapped += diff;
    return *unwrapped;
}

/**
 * Real FFT (for spectrum analysis of vital signs)
 * N개 실수 입력 → N/2+1개 magnitude 출력
 */
static void RealFFT_Magnitude(const float *input, float *magOut, uint16_t N)
{
    /* 실수 → 복소 변환 후 FFT */
    /* 메모리 절약을 위해 스택 할당 (N ≤ 512) */
    cmplx32f_t temp[VITAL_FFT_LEN];

    for (uint16_t i = 0; i < N; i++) {
        temp[i].real = input[i];
        temp[i].imag = 0.0f;
    }

    /* In-place radix-2 FFT (data_processing.c의 FFT와 동일한 알고리즘) */
    /* 비트 리버설 */
    uint16_t j = 0;
    for (uint16_t i = 1; i < N - 1; i++) {
        uint16_t bit = N >> 1;
        while (j & bit) { j ^= bit; bit >>= 1; }
        j ^= bit;
        if (i < j) {
            cmplx32f_t tmp = temp[i];
            temp[i] = temp[j];
            temp[j] = tmp;
        }
    }

    /* 버터플라이 */
    for (uint16_t step = 2; step <= N; step <<= 1) {
        float angle = -2.0f * M_PI / (float)step;
        float wR = cosf(angle), wI = sinf(angle);
        for (uint16_t k = 0; k < N; k += step) {
            float curR = 1.0f, curI = 0.0f;
            uint16_t half = step >> 1;
            for (uint16_t m = 0; m < half; m++) {
                float tR = curR * temp[k+m+half].real - curI * temp[k+m+half].imag;
                float tI = curR * temp[k+m+half].imag + curI * temp[k+m+half].real;
                temp[k+m+half].real = temp[k+m].real - tR;
                temp[k+m+half].imag = temp[k+m].imag - tI;
                temp[k+m].real += tR;
                temp[k+m].imag += tI;
                float newR = curR * wR - curI * wI;
                curI = curR * wI + curI * wR;
                curR = newR;
            }
        }
    }

    /* Magnitude 계산 (N/2+1 bins) */
    for (uint16_t i = 0; i <= N / 2; i++) {
        magOut[i] = sqrtf(temp[i].real * temp[i].real + temp[i].imag * temp[i].imag);
    }
}

/**
 * 주파수 대역 내 피크 검출
 * @return 피크 주파수 (Hz), 못 찾으면 0
 */
static float FindPeakFrequency(const float *magSpectrum, uint16_t fftLen,
                                float fs, float fMin, float fMax,
                                float *confidence)
{
    float freqRes = fs / (float)fftLen;
    uint16_t binMin = (uint16_t)(fMin / freqRes);
    uint16_t binMax = (uint16_t)(fMax / freqRes);

    if (binMin < 1) binMin = 1;
    if (binMax > fftLen / 2) binMax = fftLen / 2;

    float maxMag = 0.0f;
    uint16_t maxBin = 0;
    float totalEnergy = 0.0f;

    for (uint16_t i = binMin; i <= binMax; i++) {
        totalEnergy += magSpectrum[i];
        if (magSpectrum[i] > maxMag) {
            maxMag = magSpectrum[i];
            maxBin = i;
        }
    }

    if (maxMag < 1e-6f || totalEnergy < 1e-6f) {
        *confidence = 0.0f;
        return 0.0f;
    }

    /* 포물선 보간 (parabolic interpolation) → 더 정밀한 주파수 */
    float peakFreq;
    if (maxBin > binMin && maxBin < binMax) {
        float alpha = magSpectrum[maxBin - 1];
        float beta  = magSpectrum[maxBin];
        float gamma = magSpectrum[maxBin + 1];
        float delta = 0.5f * (alpha - gamma) / (alpha - 2.0f * beta + gamma + 1e-10f);
        peakFreq = ((float)maxBin + delta) * freqRes;
    } else {
        peakFreq = (float)maxBin * freqRes;
    }

    /* 신뢰도: 피크 에너지 / 전체 에너지 (SNR 기반) */
    float peakEnergy = 0.0f;
    int16_t peakWidth = 2;
    for (int16_t i = (int16_t)maxBin - peakWidth; i <= (int16_t)maxBin + peakWidth; i++) {
        if (i >= (int16_t)binMin && i <= (int16_t)binMax) {
            peakEnergy += magSpectrum[i];
        }
    }
    *confidence = peakEnergy / (totalEnergy + 1e-10f);

    return peakFreq;
}

/* ──────────────── 공개 함수 ──────────────── */

void VitalSigns_Init(VitalSignsContext_t *ctx)
{
    memset(ctx, 0, sizeof(VitalSignsContext_t));
    ctx->apneaState     = APNEA_STATE_NORMAL;
    ctx->apneaTimeoutMs = (uint32_t)APNEA_TIMEOUT_SEC * 1000U;
}

void VitalSigns_Reset(VitalSignsContext_t *ctx)
{
    uint32_t savedTimeout  = ctx->apneaTimeoutMs;
    uint32_t savedEvents   = ctx->apneaEventCount;
    uint32_t savedTotalMs  = ctx->totalApneaDurationMs;
    memset(ctx, 0, sizeof(VitalSignsContext_t));
    ctx->apneaState          = APNEA_STATE_NORMAL;
    ctx->apneaTimeoutMs      = savedTimeout;
    ctx->apneaEventCount     = savedEvents;
    ctx->totalApneaDurationMs = savedTotalMs;
}

uint16_t VitalSigns_FindTargetBin(const DspBuffers_t *bufs)
{
    uint16_t nearBin = (uint16_t)(VITAL_RANGE_MIN_M / RADAR_RANGE_RES_M);
    uint16_t farBin  = (uint16_t)(VITAL_RANGE_MAX_M  / RADAR_RANGE_RES_M);
    if (farBin >= RADAR_NUM_RANGE_BINS) farBin = RADAR_NUM_RANGE_BINS - 1;

    float maxPower = 0.0f;
    uint16_t bestBin = nearBin;

    for (uint16_t rBin = nearBin; rBin <= farBin; rBin++) {
        float power = 0.0f;
        /* DC Doppler bin (정적 대상) 근처의 에너지 합산 */
        for (uint8_t rx = 0; rx < RADAR_NUM_RX; rx++) {
            float re = bufs->rangeFftBuf[rx][0][rBin].real;
            float im = bufs->rangeFftBuf[rx][0][rBin].imag;
            power += (re * re + im * im);
        }
        if (power > maxPower) {
            maxPower = power;
            bestBin = rBin;
        }
    }

    return bestBin;
}

bool VitalSigns_ProcessFrame(VitalSignsContext_t *ctx,
                             const DspBuffers_t *bufs,
                             VitalSignsResult_t *result)
{
    ctx->frameCount++;

    /* ── 1) 대상 range bin 선택 (주기적 업데이트) ── */
    if (ctx->frameCount % 40 == 1) {
        ctx->targetRangeBin = VitalSigns_FindTargetBin(bufs);
    }

    uint16_t tBin = ctx->targetRangeBin;
    result->targetRangeM = (float)tBin * RADAR_RANGE_RES_M;

    /* ── 2) 위상(Phase) 추출 ── */
    /* RX 안테나 합산 (coherent integration for SNR improvement) */
    float sumReal = 0.0f, sumImag = 0.0f;
    for (uint8_t rx = 0; rx < RADAR_NUM_RX; rx++) {
        sumReal += bufs->rangeFftBuf[rx][0][tBin].real;
        sumImag += bufs->rangeFftBuf[rx][0][tBin].imag;
    }

    float currentPhase = atan2f(sumImag, sumReal);

    /* ── 3) Phase Unwrapping ── */
    float unwrapped;
    if (ctx->phaseCount == 0) {
        ctx->prevPhase = currentPhase;
        ctx->unwrappedPhase = 0.0f;
        unwrapped = 0.0f;
    } else {
        unwrapped = PhaseUnwrap(ctx->prevPhase, currentPhase, &ctx->unwrappedPhase);
    }
    ctx->prevPhase = currentPhase;

    /* ── 4) DC 제거 (exponential moving average) ── */
    float dcAlpha = 0.01f;
    ctx->dcRemoveAccum = ctx->dcRemoveAccum * (1.0f - dcAlpha) + unwrapped * dcAlpha;
    float acSignal = unwrapped - ctx->dcRemoveAccum;

    /* ── 5) 순환 버퍼에 저장 ── */
    ctx->phaseBuf[ctx->phaseIdx] = acSignal;

    /* ── 6) BPF 필터링 ── */
    float breathVal = Biquad_Process(&s_breathBpf, ctx->breathBpfState, acSignal);
    float heartVal  = Biquad_Process(&s_heartBpf,  ctx->heartBpfState,  acSignal);

    ctx->breathSignal[ctx->phaseIdx] = breathVal;
    ctx->heartSignal[ctx->phaseIdx]  = heartVal;

    ctx->phaseIdx = (ctx->phaseIdx + 1) % VITAL_PHASE_BUF_LEN;
    if (ctx->phaseCount < VITAL_PHASE_BUF_LEN) {
        ctx->phaseCount++;
    }

    /* 현재 파형 값 (실시간 시각화용) */
    result->breathWaveform = breathVal;
    result->heartWaveform  = heartVal;
    result->frameNumber    = ctx->frameCount;

    /* 호흡 진폭 추적 (무호흡 감지용) */
    float absBreath = (breathVal < 0.0f) ? -breathVal : breathVal;
    if (absBreath > ctx->peakBreathAmp) {
        ctx->peakBreathAmp = absBreath;
    }
    ctx->breathAmpAccum = ctx->breathAmpAccum * 0.95f + absBreath * 0.05f;

    /* ── 7) 충분한 데이터가 쌓였고, 출력 주기가 되면 스펙트럼 분석 ── */
    uint32_t nowMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
    bool minDataReady = (ctx->phaseCount >= VITAL_FFT_LEN / 2);
    bool outputTime = (nowMs - ctx->lastOutputMs >= VITAL_OUTPUT_INTERVAL_MS);

    if (!minDataReady || !outputTime) {
        result->isValid = false;
        return false;
    }

    ctx->lastOutputMs = nowMs;

    /* ── 순환 버퍼 → 연속 배열 (FFT 입력용) ── */
    float breathBuf[VITAL_FFT_LEN];
    float heartBuf[VITAL_FFT_LEN];
    memset(breathBuf, 0, sizeof(breathBuf));
    memset(heartBuf,  0, sizeof(heartBuf));

    uint16_t len = (ctx->phaseCount < VITAL_FFT_LEN) ? ctx->phaseCount : VITAL_FFT_LEN;
    uint16_t startIdx;
    if (ctx->phaseCount >= VITAL_FFT_LEN) {
        startIdx = (ctx->phaseIdx + VITAL_PHASE_BUF_LEN - VITAL_FFT_LEN) % VITAL_PHASE_BUF_LEN;
    } else {
        startIdx = 0;
    }

    for (uint16_t i = 0; i < len; i++) {
        uint16_t idx = (startIdx + i) % VITAL_PHASE_BUF_LEN;

        /* Hanning 윈도우 적용 */
        float win = 0.5f * (1.0f - cosf(2.0f * M_PI * (float)i / (float)(len - 1)));
        breathBuf[i] = ctx->breathSignal[idx] * win;
        heartBuf[i]  = ctx->heartSignal[idx]  * win;
    }

    /* ── 8) FFT 스펙트럼 분석 ── */
    float breathMag[VITAL_FFT_LEN / 2 + 1];
    float heartMag[VITAL_FFT_LEN / 2 + 1];

    float fs = 1000.0f / (float)RADAR_FRAME_PERIOD_MS;  /* 20 Hz */

    RealFFT_Magnitude(breathBuf, breathMag, VITAL_FFT_LEN);
    RealFFT_Magnitude(heartBuf,  heartMag,  VITAL_FFT_LEN);

    /* ── 9) 피크 주파수 검출 ── */
    float breathConf = 0.0f, heartConf = 0.0f;

    float breathFreq = FindPeakFrequency(breathMag, VITAL_FFT_LEN, fs,
                                          VITAL_BREATH_FREQ_MIN_HZ,
                                          VITAL_BREATH_FREQ_MAX_HZ,
                                          &breathConf);

    float heartFreq = FindPeakFrequency(heartMag, VITAL_FFT_LEN, fs,
                                         VITAL_HEART_FREQ_MIN_HZ,
                                         VITAL_HEART_FREQ_MAX_HZ,
                                         &heartConf);

    /* Hz → BPM 변환 */
    float breathBpm = breathFreq * 60.0f;
    float heartBpm  = heartFreq  * 60.0f;

    /* ── 10) IIR 평활화 ── */
    if (breathConf > VITAL_CONFIDENCE_THRESH) {
        ctx->avgBreathRate = ctx->avgBreathRate * (1.0f - VITAL_IIR_ALPHA)
                           + breathBpm * VITAL_IIR_ALPHA;
    }
    if (heartConf > VITAL_CONFIDENCE_THRESH) {
        ctx->avgHeartRate = ctx->avgHeartRate * (1.0f - VITAL_IIR_ALPHA)
                          + heartBpm * VITAL_IIR_ALPHA;
    }

    /* ── 결과 출력 ── */
    result->breathRateBpm    = ctx->avgBreathRate;
    result->heartRateBpm     = ctx->avgHeartRate;
    result->breathConfidence = breathConf;
    result->heartConfidence  = heartConf;
    result->targetRangeM     = (float)tBin * RADAR_RANGE_RES_M;
    result->frameNumber      = ctx->frameCount;
    result->isValid          = (breathConf > VITAL_CONFIDENCE_THRESH) ||
                               (heartConf  > VITAL_CONFIDENCE_THRESH);

    return true;
}

/* ────────────────────────────────────────────────────────────
 *  무호흡 (Apnea) 감지
 * ──────────────────────────────────────────────────────────── */

void VitalSigns_SetApneaTimeout(VitalSignsContext_t *ctx, uint32_t timeoutSec)
{
    ctx->apneaTimeoutMs = timeoutSec * 1000U;
}

void VitalSigns_ResetApneaStats(VitalSignsContext_t *ctx)
{
    ctx->apneaEventCount      = 0;
    ctx->totalApneaDurationMs = 0;
    ctx->apneaState           = APNEA_STATE_NORMAL;
    ctx->noBreathStartMs      = 0;
    ctx->recoveryStartMs      = 0;
    ctx->lastApneaAlertMs     = 0;
    ctx->peakBreathAmp        = 0.0f;
    ctx->breathAmpAccum       = 0.0f;
}

/**
 * 호흡 유효 판별: 진폭과 신뢰도 두 조건을 모두 확인
 */
static bool IsBreathingDetected(const VitalSignsContext_t *ctx, float breathConf)
{
    return (ctx->breathAmpAccum > APNEA_BREATH_AMP_THRESH) &&
           (breathConf > APNEA_CONF_THRESH);
}

/**
 * 심각도 등급 계산
 */
static ApneaSeverity_t CalcSeverity(float durationSec)
{
    if (durationSec >= (float)APNEA_SEVERITY_SEVERE_SEC)
        return APNEA_SEVERITY_SEVERE;
    if (durationSec >= (float)APNEA_SEVERITY_MOD_SEC)
        return APNEA_SEVERITY_MOD;
    if (durationSec >= (float)APNEA_SEVERITY_MILD_SEC)
        return APNEA_SEVERITY_MILD;
    return APNEA_SEVERITY_NONE;
}

bool VitalSigns_UpdateApnea(VitalSignsContext_t *ctx, ApneaResult_t *result)
{
    uint32_t nowMs = ctx->frameCount * RADAR_FRAME_PERIOD_MS;
    bool sendAlert = false;

    /* 마지막 생체 신호 결과의 호흡 신뢰도 사용 */
    float breathConf = 0.0f;
    if (ctx->avgBreathRate > 0.0f) {
        /* 호흡 BPF 진폭이 충분하면 신뢰도가 있는 것으로 간주 */
        breathConf = (ctx->breathAmpAccum > APNEA_BREATH_AMP_THRESH) ? 0.5f : 0.0f;
    }

    bool breathing = IsBreathingDetected(ctx, breathConf);

    /* ──── 상태 머신 ──── */
    switch (ctx->apneaState) {

    case APNEA_STATE_NORMAL:
        if (!breathing) {
            ctx->apneaState      = APNEA_STATE_SUSPECT;
            ctx->noBreathStartMs = nowMs;
        }
        ctx->peakBreathAmp = 0.0f;
        break;

    case APNEA_STATE_SUSPECT:
        if (breathing) {
            /* 호흡 복귀 → 정상 */
            ctx->apneaState = APNEA_STATE_NORMAL;
        } else {
            uint32_t elapsed = nowMs - ctx->noBreathStartMs;
            if (elapsed >= ctx->apneaTimeoutMs) {
                /* 무호흡 확정 */
                ctx->apneaState = APNEA_STATE_APNEA;
                ctx->apneaEventCount++;
                ctx->lastApneaAlertMs = nowMs;
                sendAlert = true;
            }
        }
        break;

    case APNEA_STATE_APNEA:
        if (breathing) {
            /* 호흡 복귀 시도 → 복귀 확인 대기 */
            ctx->apneaState      = APNEA_STATE_RECOVERY;
            ctx->recoveryStartMs = nowMs;
        } else {
            /* 무호흡 지속 중 → 누적 시간 갱신 */
            uint32_t elapsed = nowMs - ctx->noBreathStartMs;
            ctx->totalApneaDurationMs += RADAR_FRAME_PERIOD_MS;

            /* 반복 경보 전송 */
            if ((nowMs - ctx->lastApneaAlertMs) >= (APNEA_ALERT_REPEAT_SEC * 1000U)) {
                ctx->lastApneaAlertMs = nowMs;
                sendAlert = true;
            }
            (void)elapsed;
        }
        break;

    case APNEA_STATE_RECOVERY:
        if (!breathing) {
            /* 다시 호흡 중단 → 무호흡으로 복귀 */
            ctx->apneaState = APNEA_STATE_APNEA;
        } else {
            uint32_t recoveryElapsed = nowMs - ctx->recoveryStartMs;
            if (recoveryElapsed >= (APNEA_RECOVERY_SEC * 1000U)) {
                /* 호흡 완전 복귀 확정 */
                ctx->apneaState = APNEA_STATE_NORMAL;
                sendAlert = true;  /* 복귀 알림 전송 */
            }
        }
        break;

    default:
        ctx->apneaState = APNEA_STATE_NORMAL;
        break;
    }

    /* ──── 결과 구성 ──── */
    float noBreathDurS = 0.0f;
    if (ctx->apneaState != APNEA_STATE_NORMAL) {
        noBreathDurS = (float)(nowMs - ctx->noBreathStartMs) / 1000.0f;
    }

    result->state              = ctx->apneaState;
    result->isApnea            = (ctx->apneaState == APNEA_STATE_APNEA);
    result->severity           = CalcSeverity(noBreathDurS);
    result->noBreathDurationS  = noBreathDurS;
    result->breathAmplitude    = ctx->breathAmpAccum;
    result->breathConfidence   = breathConf;
    result->apneaEventCount    = ctx->apneaEventCount;
    result->totalApneaDurationS = ctx->totalApneaDurationMs / 1000U;
    result->frameNumber        = ctx->frameCount;

    return sendAlert;
}
