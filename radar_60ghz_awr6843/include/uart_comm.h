/**
 * @file    uart_comm.h
 * @brief   UART 통신 프로토콜 (결과 출력 / CLI 명령 수신)
 *
 * 프레임 프로토콜:
 *   [SYNC(2B)] [MSG_TYPE(1B)] [LENGTH(2B)] [PAYLOAD(NB)] [CRC16(2B)]
 *
 * 기본 UART 설정: 921600 baud, 8N1
 */

#ifndef UART_COMM_H
#define UART_COMM_H

#include <stdint.h>
#include <stdbool.h>
#include "presence_detection.h"
#include "data_processing.h"
#include "vital_signs.h"
#include "fall_detection.h"
#include "snore_detection.h"
#include "sleep_staging.h"
#include "people_tracking.h"

/* ──────────────── UART 설정 ──────────────── */
#define UART_BAUD_RATE             115200U
#define UART_TX_BUF_SIZE           2048U
#define UART_RX_BUF_SIZE           256U

/* ──────────────── 프로토콜 상수 ──────────────── */
#define UART_SYNC_WORD             0xAA55U
#define UART_HEADER_SIZE           5U     /* SYNC(2) + TYPE(1) + LEN(2) */
#define UART_CRC_SIZE              2U

/* ──────────────── 메시지 타입 ──────────────── */
typedef enum {
    MSG_TYPE_PRESENCE_STATUS  = 0x01,   /* 존재 감지 결과 */
    MSG_TYPE_POINT_CLOUD      = 0x02,   /* 검출 포인트 목록 */
    MSG_TYPE_RANGE_PROFILE    = 0x03,   /* Range Profile 데이터 */
    MSG_TYPE_ENERGY_INFO      = 0x04,   /* 에너지 정보 */
    MSG_TYPE_VITAL_SIGNS      = 0x05,   /* 생체 신호 (심박/호흡) */
    MSG_TYPE_APNEA_ALERT      = 0x06,   /* 무호흡 경보 */
    MSG_TYPE_RANGE_REPORT     = 0x07,   /* 주기적 거리 보고 */
    MSG_TYPE_FALL_ALERT       = 0x08,   /* 낙상 경보 */
    MSG_TYPE_SNORE_STATUS     = 0x09,   /* 코골이 상태 */
    MSG_TYPE_SLEEP_STAGE      = 0x0A,   /* 수면 단계 */
    MSG_TYPE_TRACKING_INFO    = 0x0B,   /* 다중 인원 추적 결과 */
    MSG_TYPE_SYSTEM_STATUS    = 0x10,   /* 시스템 상태 */
    MSG_TYPE_CONFIG_ACK       = 0x20,   /* 설정 응답 */
    MSG_TYPE_CMD_SET_THRESH   = 0x80,   /* 임계값 설정 명령 */
    MSG_TYPE_CMD_START        = 0x81,   /* 센서 시작 */
    MSG_TYPE_CMD_STOP         = 0x82,   /* 센서 중지 */
    MSG_TYPE_CMD_RESET        = 0x83,   /* 리셋 */
    MSG_TYPE_CMD_SET_APNEA    = 0x84,   /* 무호흡 타임아웃 설정 */
    MSG_TYPE_CMD_SET_RANGE_INTERVAL = 0x85, /* 거리 전송 주기 설정 */
    MSG_TYPE_CMD_FALL_ACK     = 0x86,   /* 낙상 경보 해제 */
} UartMsgType_t;

/* ──────────────── 존재 상태 패킷 ──────────────── */
#pragma pack(push, 1)
typedef struct {
    uint32_t frameNum;
    uint8_t  presenceState;    /* PresenceState_t */
    uint8_t  isPresent;
    uint16_t confidencePct;    /* 0~1000 → 0.0~100.0% */
    int16_t  detectedRangeCm;  /* cm 단위 */
    uint16_t macroEnergyScaled;
    uint16_t microEnergyScaled;
} UartPresencePacket_t;

typedef struct {
    uint32_t frameNum;
    uint16_t heartRateBpm10;    /* BPM × 10 (예: 72.5 → 725) */
    uint16_t breathRateBpm10;   /* BPM × 10 (예: 16.2 → 162) */
    uint16_t heartConfPct;      /* 0~1000 → 0.0~100.0% */
    uint16_t breathConfPct;     /* 0~1000 → 0.0~100.0% */
    int16_t  heartWaveform;     /* 파형 값 × 100 */
    int16_t  breathWaveform;    /* 파형 값 × 100 */
    int16_t  targetRangeCm;     /* 대상 거리 cm */
    uint8_t  isValid;
} UartVitalSignsPacket_t;

typedef struct {
    uint32_t frameNum;
    uint8_t  apneaState;          /* ApneaState_t */
    uint8_t  severity;            /* ApneaSeverity_t */
    uint8_t  isApnea;
    uint8_t  reserved;
    uint16_t noBreathDurationS10; /* 미감지 시간 × 10 (예: 12.5초 → 125) */
    uint16_t breathAmplitude100;  /* 호흡 진폭 × 100 */
    uint32_t apneaEventCount;     /* 누적 무호흡 횟수 */
    uint32_t totalApneaDurationS; /* 누적 무호흡 총 시간 (초) */
} UartApneaPacket_t;

typedef struct {
    uint32_t frameNum;
    int16_t  rangeCm;             /* 감지 거리 (cm) */
    int16_t  velocityCmps;        /* 속도 (cm/s) */
    uint16_t numTargets;          /* 감지된 대상 수 */
    uint16_t energyScaled;        /* 에너지 */
} UartRangeReportPacket_t;

typedef struct {
    uint32_t frameNum;
    uint8_t  fallState;           /* FallState_t */
    uint8_t  isFallDetected;
    int16_t  currentRangeCm;      /* 현재 거리 (cm) */
    int16_t  fallVelocityCmps;    /* 낙하 속도 (cm/s) */
    int16_t  rangeChangeCm;       /* 거리 변화량 (cm) */
    uint16_t postFallEnergy;
    uint16_t fallDurationS10;     /* 경과 시간 × 10 */
    uint32_t fallEventCount;      /* 누적 낙상 횟수 */
} UartFallPacket_t;

typedef struct {
    uint32_t frameNum;
    uint8_t  snoreState;          /* SnoreState_t */
    uint8_t  snoreLevel;          /* SnoreLevel_t */
    uint8_t  isSnoring;
    uint8_t  confidencePct;       /* 0~100 */
    uint16_t ampCV100;            /* 변동계수 × 100 */
    uint16_t asymRatio100;        /* 비대칭 비율 × 100 */
    uint16_t kurtosis100;         /* 첨도 × 100 */
    uint16_t snoreDurationS;      /* 코골이 지속 시간 (초) */
    uint32_t snoreEventCount;     /* 누적 에피소드 수 */
    uint32_t totalSnoreDurationS; /* 누적 총 시간 (초) */
} UartSnorePacket_t;

typedef struct {
    uint32_t frameNum;
    uint8_t  sleepStage;           /* SleepStage_t */
    uint8_t  confidencePct;        /* 0~100 */
    uint16_t meanHR10;             /* 평균 HR × 10 */
    uint16_t hrVariability100;     /* HRV(표준편차) × 100 */
    uint16_t meanBR10;             /* 평균 BR × 10 */
    uint16_t brRegularity100;      /* 규칙성 × 100 (0~100) */
    uint16_t brAmplitude1000;      /* 진폭 × 1000 */
    uint16_t movementIndex;        /* 움직임 지표 */
    uint32_t totalSleepSec;        /* 총 수면 시간 (초) */
    uint16_t wakeEpochs;
    uint16_t n1Epochs;
    uint16_t n2Epochs;
    uint16_t n3Epochs;
    uint16_t remEpochs;
    uint16_t sleepEfficiencyPct;   /* 수면 효율 (0~100) */
    uint32_t epochNumber;
} UartSleepStagePacket_t;

typedef struct {
    uint8_t  personId;
    int16_t  posXCm;              /* X 위치 (cm) */
    int16_t  posYCm;              /* Y 위치 (cm) */
    int16_t  velXCmps;            /* X 속도 (cm/s) */
    int16_t  velYCmps;            /* Y 속도 (cm/s) */
    int16_t  rangeCm;             /* 거리 (cm) */
    int16_t  azimuthDeg10;        /* 방위각 × 10 (도) */
    uint16_t confidencePct;       /* 신뢰도 (0~1000) */
} UartTrackedPersonEntry_t;

typedef struct {
    uint32_t frameNum;
    uint8_t  numPersons;
    uint8_t  presence;
    uint8_t  reserved[2];
    UartTrackedPersonEntry_t persons[TRACKING_MAX_PERSONS];
} UartTrackingPacket_t;
#pragma pack(pop)

/* ──────────────── 함수 프로토타입 ──────────────── */

/**
 * UART 하드웨어 초기화
 */
bool UART_Comm_Init(uint32_t baudRate);

/**
 * 존재 감지 결과 전송
 */
void UART_SendPresenceResult(const PresenceResult_t *result, uint32_t frameNum);

/**
 * 검출 포인트 클라우드 전송
 */
void UART_SendPointCloud(const DetectedPoint_t *points, uint16_t numPoints,
                         uint32_t frameNum);

/**
 * Range Profile 전송
 */
void UART_SendRangeProfile(const float *profile, uint16_t numBins, uint32_t frameNum);

/**
 * 생체 신호 결과 전송 (심박/호흡)
 */
void UART_SendVitalSigns(const VitalSignsResult_t *vitals);

/**
 * 무호흡 경보 전송
 */
void UART_SendApneaAlert(const ApneaResult_t *apnea);

/**
 * 주기적 거리 보고 전송
 */
void UART_SendRangeReport(float rangeM, float velocityMps,
                          uint16_t numTargets, float energy,
                          uint32_t frameNum);

/**
 * 낙상 경보 전송
 */
void UART_SendFallAlert(const FallResult_t *fall);

/**
 * 코골이 상태 전송
 */
void UART_SendSnoreStatus(const SnoreResult_t *snore);

/**
 * 수면 단계 결과 전송
 */
void UART_SendSleepStage(const SleepStageResult_t *sleep);

/**
 * 다중 인원 추적 결과 전송
 */
void UART_SendTrackingResult(const TrackingResult_t *tracking);

/**
 * 수신된 명령 처리 (Non-blocking 폴링)
 * @return 수신된 메시지 타입, 없으면 0
 */
uint8_t UART_ProcessRxCommand(uint8_t *payloadBuf, uint16_t *payloadLen);

/**
 * CRC16 계산 (CCITT)
 */
uint16_t UART_CalcCRC16(const uint8_t *data, uint16_t len);

/**
 * 로우레벨: 바이트 배열 전송
 */
void UART_SendRawBytes(const uint8_t *data, uint16_t len);

/**
 * 로우레벨: 폴링 전송 (초기 부팅 메시지 등, DMA/스케줄 없이 즉시 송신)
 */
void UART_SendRawBytesPolling(const uint8_t *data, uint16_t len);

#endif /* UART_COMM_H */
