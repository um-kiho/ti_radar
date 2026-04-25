/**
 * @file    radar_config.h
 * @brief   AWR6843AOP 60GHz 레이더 Chirp/Frame 설정 파라미터
 *
 * AWR6843AOP: 3TX / 4RX, Antenna-on-Package
 * FMCW Chirp 파라미터는 존재 감지(Presence Detection)에 최적화
 */

#ifndef RADAR_CONFIG_H
#define RADAR_CONFIG_H

#include <stdint.h>

/* ──────────────── 시스템 클럭 ──────────────── */
#define RADAR_SYS_CLK_MHZ          200U

/* ──────────────── RF 파라미터 ──────────────── */
#define RADAR_START_FREQ_GHZ       60.0f
#define RADAR_FREQ_SLOPE_MHZ_US    40.0f    /* 주파수 기울기 */
#define RADAR_BANDWIDTH_MHZ        3200.0f  /* 대역폭 → 거리 해상도 ~4.7cm */
#define RADAR_IDLE_TIME_US         5.0f
#define RADAR_RAMP_END_TIME_US     87.0f
#define RADAR_ADC_START_TIME_US    6.0f

/* ──────────────── ADC 설정 ──────────────── */
#define RADAR_ADC_SAMPLES          256U
#define RADAR_ADC_SAMPLE_RATE_KSPS 5000U    /* 5 Msps */
#define RADAR_ADC_BITS             16U

/* ──────────────── 안테나 설정 (AWR6843AOP) ──────────────── */
#define RADAR_NUM_TX               3U
#define RADAR_NUM_RX               4U
#define RADAR_NUM_VIRTUAL_ANT      (RADAR_NUM_TX * RADAR_NUM_RX) /* 12 */

/* ──────────────── 프레임 설정 ──────────────── */
#define RADAR_CHIRPS_PER_FRAME     32U      /* L3 RAM (768KB) 제한으로 32 사용 */
#define RADAR_FRAME_PERIOD_MS      50U      /* 20 FPS */
#define RADAR_NUM_DOPPLER_BINS     RADAR_CHIRPS_PER_FRAME
#define RADAR_NUM_RANGE_BINS       RADAR_ADC_SAMPLES

/* ──────────────── 유도 파라미터 (자동 계산) ──────────────── */
#define SPEED_OF_LIGHT_M_S         3.0e8f
#define RADAR_WAVELENGTH_M         (SPEED_OF_LIGHT_M_S / (RADAR_START_FREQ_GHZ * 1.0e9f))
#define RADAR_RANGE_RES_M          (SPEED_OF_LIGHT_M_S / (2.0f * RADAR_BANDWIDTH_MHZ * 1.0e6f))
#define RADAR_MAX_RANGE_M          (RADAR_ADC_SAMPLE_RATE_KSPS * 1.0e3f * SPEED_OF_LIGHT_M_S \
                                    / (2.0f * RADAR_FREQ_SLOPE_MHZ_US * 1.0e12f))
#define RADAR_VELOCITY_RES_M_S     (RADAR_WAVELENGTH_M / (2.0f * RADAR_CHIRPS_PER_FRAME \
                                    * (RADAR_IDLE_TIME_US + RADAR_RAMP_END_TIME_US) * 1.0e-6f))
#define RADAR_MAX_VELOCITY_M_S     (RADAR_WAVELENGTH_M / (4.0f \
                                    * (RADAR_IDLE_TIME_US + RADAR_RAMP_END_TIME_US) * 1.0e-6f))

/* ──────────────── 존재 감지 파라미터 ──────────────── */
#define PRESENCE_NEAR_RANGE_M      0.2f     /* 최소 감지 거리 */
#define PRESENCE_FAR_RANGE_M       5.0f     /* 최대 감지 거리 */
#define PRESENCE_ENERGY_THRESHOLD  500.0f   /* 에너지 임계값 (튜닝 필요) */
#define PRESENCE_MICRO_THRESHOLD   100.0f   /* 미세 움직임 임계값 */
#define PRESENCE_MACRO_THRESHOLD   2000.0f  /* 대형 움직임 임계값 */
#define PRESENCE_CONFIRM_FRAMES    3U       /* 감지 확정 프레임 수 */
#define PRESENCE_ABSENT_FRAMES     30U      /* 부재 확정 프레임 수 */

/* ──────────────── 생체 신호 (Vital Signs) 파라미터 ──────────────── */
#define VITAL_RANGE_MIN_M          0.3f     /* 측정 대상 최소 거리 */
#define VITAL_RANGE_MAX_M          1.5f     /* 측정 대상 최대 거리 (근거리 권장) */

#define VITAL_BREATH_FREQ_MIN_HZ   0.1f     /* 호흡: 6 breaths/min */
#define VITAL_BREATH_FREQ_MAX_HZ   0.5f     /* 호흡: 30 breaths/min */
#define VITAL_HEART_FREQ_MIN_HZ    0.8f     /* 심박: 48 bpm */
#define VITAL_HEART_FREQ_MAX_HZ    2.0f     /* 심박: 120 bpm */

#define VITAL_PHASE_BUF_LEN        512U     /* 위상 버퍼 길이 (~25.6초 @20FPS) */
#define VITAL_FFT_LEN              512U     /* 스펙트럼 분석 FFT 크기 */
#define VITAL_IIR_ALPHA            0.3f     /* 위상 평활화 IIR 계수 */
#define VITAL_CONFIDENCE_THRESH    0.3f     /* 유효 측정 신뢰도 임계값 */

#define VITAL_OUTPUT_INTERVAL_MS   1000U    /* 생체 신호 출력 주기 (1초) */

/* ──────────────── 무호흡 감지 (Apnea Detection) 파라미터 ──────────────── */
#define APNEA_TIMEOUT_SEC          10U     /* 무호흡 판정 시간 (초) - 사용자 설정 가능 */
#define APNEA_BREATH_AMP_THRESH    0.005f  /* 호흡 파형 진폭 최소 임계값 */
#define APNEA_CONF_THRESH          0.15f   /* 호흡 신뢰도 하한 (이 이하면 호흡 없음) */
#define APNEA_ALERT_REPEAT_SEC     5U      /* 무호흡 경보 반복 전송 주기 (초) */
#define APNEA_RECOVERY_SEC         3U      /* 호흡 복귀 확정 시간 (초) */
#define APNEA_SEVERITY_MILD_SEC    10U     /* 경미: 10~20초 */
#define APNEA_SEVERITY_MOD_SEC     20U     /* 중등: 20~40초 */
#define APNEA_SEVERITY_SEVERE_SEC  40U     /* 심각: 40초 이상 */

/* ──────────────── 코골이 감지 (Snore Detection) 파라미터 ──────────────── */
#define SNORE_ANALYSIS_WINDOW      60U     /* 분석 윈도우 (프레임 수, 3초@20FPS) */
#define SNORE_ANALYSIS_INTERVAL_MS 2000U   /* 코골이 분석 주기 (ms) */
#define SNORE_AMP_CV_THRESH        0.35f   /* 진폭 변동계수(CV) 임계값 - 코골이: CV높음 */
#define SNORE_ASYM_RATIO_THRESH    0.6f    /* 흡기/호기 비대칭 비율 임계값 */
#define SNORE_ENERGY_SPIKE_RATIO   1.8f    /* 에너지 스파이크 비율 (평균 대비) */
#define SNORE_CONFIRM_CYCLES       3U      /* 코골이 확정 연속 사이클 수 */
#define SNORE_ABSENT_CYCLES        5U      /* 코골이 소멸 확정 사이클 수 */
#define SNORE_KURTOSIS_THRESH      3.5f    /* 첨도 임계값 (정규분포=3, 코골이>3) */
#define SNORE_MIN_BREATH_AMP       0.008f  /* 코골이 분석 최소 호흡 진폭 */

/* ──────────────── 주기적 거리 전송 ──────────────── */
#define RANGE_REPORT_INTERVAL_MS   500U    /* 거리값 전송 주기 (ms) - 사용자 설정 가능 */

/* ──────────────── 낙상 감지 (Fall Detection) 파라미터 ──────────────── */
#define FALL_VELOCITY_THRESH_MPS   1.0f    /* 하강 속도 임계값 (m/s, 음의 Doppler) */
#define FALL_RANGE_CHANGE_M        0.3f    /* 낙상 시 거리 급변 임계값 (m) */
#define FALL_ENERGY_DROP_RATIO     0.3f    /* 낙상 후 에너지 감소 비율 (30%) */
#define FALL_IMPACT_FRAMES         6U      /* 낙하 충격 감지 프레임 수 (300ms) */
#define FALL_STILLNESS_SEC         3U      /* 낙상 후 부동 확인 시간 (초) */
#define FALL_STILLNESS_THRESH      50.0f   /* 부동 상태 에너지 임계값 */
#define FALL_RECOVERY_SEC          10U     /* 자동 복귀 대기 시간 (초) */
#define FALL_TRACK_HISTORY         20U     /* 위치 추적 히스토리 프레임 수 (1초) */
#define FALL_ALERT_REPEAT_SEC      10U     /* 낙상 경보 반복 전송 주기 (초) */

/* ──────────────── 수면 단계 판별 (Sleep Staging) 파라미터 ──────────────── */
#define SLEEP_EPOCH_SEC            30U      /* 분석 에포크 (수면 의학 표준: 30초) */
#define SLEEP_MAX_EPOCH_SAMPLES    32U      /* 에포크 내 최대 HR/BR 샘플 수 */
#define SLEEP_STAGE_HISTORY_LEN    60U      /* 에포크 히스토리 (~30분) */

/* 움직임 기반 임계값 */
#define SLEEP_MOVE_WAKE_THRESH     500.0f   /* 각성 판단 움직임 에너지 */
#define SLEEP_MOVE_LIGHT_THRESH    100.0f   /* N1 움직임 상한 */
#define SLEEP_MOVE_DEEP_THRESH     20.0f    /* N3/REM 움직임 상한 (거의 부동) */

/* 심박 기반 임계값 */
#define SLEEP_HR_DEEP_OFFSET       (-5.0f)  /* N3: 기저HR 대비 감소량 (bpm) */
#define SLEEP_HR_REM_OFFSET        5.0f     /* REM: 기저HR 대비 증가량 (bpm) */
#define SLEEP_HR_STD_DEEP_MAX      1.5f     /* N3: HR 표준편차 상한 (매우 안정) */
#define SLEEP_HR_STD_REM_MIN       3.0f     /* REM: HR 표준편차 하한 (불규칙) */

/* 호흡 기반 임계값 */
#define SLEEP_BR_DEEP_MAX_BPM      12.0f    /* N3 호흡수 상한 */
#define SLEEP_BR_REG_DEEP_MIN      0.85f    /* N3 호흡 규칙성 하한 (0~1) */
#define SLEEP_BR_REG_REM_MAX       0.60f    /* REM 호흡 규칙성 상한 */
#define SLEEP_BR_AMP_DEEP_MIN      0.015f   /* N3 호흡 진폭 하한 (깊은 호흡) */

/* 상태 전이 */
#define SLEEP_CONFIRM_EPOCHS       2U       /* 단계 확정 필요 연속 에포크 수 */
#define SLEEP_BASELINE_WARMUP      6U       /* 기저값 안정화 에포크 (~3분) */

/* ──────────────── 다중 인원 추적 (People Tracking) 파라미터 ──────────────── */
#define TRACKING_MAX_PERSONS       1U       /* 최대 추적 인원 수 (TI gtrack 기반) */
#define TRACKING_ANGLE_FFT_SIZE    16U      /* 각도 추정 FFT 크기 (제로 패딩) */
#define TRACKING_MAX_ACCEL_XY      2.0f     /* 최대 가속도 (m/s²) */
#define TRACKING_BOUNDARY_NEAR_M   0.3f     /* 추적 영역 최소 거리 */
#define TRACKING_BOUNDARY_FAR_M    5.0f     /* 추적 영역 최대 거리 */
#define TRACKING_BOUNDARY_LEFT_M   (-3.0f)  /* 추적 영역 좌측 한계 */
#define TRACKING_BOUNDARY_RIGHT_M  3.0f     /* 추적 영역 우측 한계 */
#define TRACKING_ALLOC_SNR_THRE    100.0f   /* 새 트랙 할당 최소 SNR (선형) */
#define TRACKING_ALLOC_POINTS_THRE 3U       /* 새 트랙 할당 최소 포인트 수 */
#define TRACKING_GATE_GAIN         3.0f     /* 게이팅 함수 이득 */
#define TRACKING_DET2ACT_THRE      3U       /* 감지→활성 전환 프레임 */
#define TRACKING_ACTIVE2FREE_THRE  30U      /* 활성→해제 미감지 프레임 */
#define TRACKING_STATIC2FREE_THRE  60U      /* 정적→해제 미감지 프레임 */

/* ──────────────── CFAR 설정 ──────────────── */
#define CFAR_GUARD_CELLS           4U
#define CFAR_TRAINING_CELLS        8U
#define CFAR_THRESHOLD_SCALE       12.0f    /* dB */

/* ──────────────── 구조체 정의 ──────────────── */
typedef struct {
    float    startFreqGHz;
    float    freqSlopeMHzPerUs;
    float    idleTimeUs;
    float    rampEndTimeUs;
    float    adcStartTimeUs;
    uint16_t adcSamples;
    uint16_t sampleRateKsps;
} RadarChirpConfig_t;

typedef struct {
    uint16_t chirpsPerFrame;
    uint16_t framePeriodMs;
    uint8_t  numTx;
    uint8_t  numRx;
} RadarFrameConfig_t;

typedef struct {
    float nearRangeM;
    float farRangeM;
    float energyThreshold;
    float microThreshold;
    float macroThreshold;
    uint8_t confirmFrames;
    uint8_t absentFrames;
} PresenceConfig_t;

/* ──────────────── 함수 프로토타입 ──────────────── */
void Radar_Config_Init(RadarChirpConfig_t *chirpCfg,
                       RadarFrameConfig_t *frameCfg,
                       PresenceConfig_t   *presCfg);

void Radar_Config_ApplyToHardware(const RadarChirpConfig_t *chirpCfg,
                                  const RadarFrameConfig_t *frameCfg);

#endif /* RADAR_CONFIG_H */
