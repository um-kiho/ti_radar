/**
 * @file    uart_comm.c
 * @brief   UART 통신 구현 (결과 출력 / CLI 명령 수신)
 */

#include "uart_comm.h"
#include <string.h>

/* TI UART 드라이버 */
#include <ti/drivers/uart/UART.h>
#include <ti/common/sys_common.h>

/* ──────────────── 내부 버퍼 / 드라이버 핸들 ──────────────── */
static UART_Handle s_uartHandle = NULL;      /* UARTA: command/user port */
static uint8_t  s_txBuf[UART_TX_BUF_SIZE];
static uint8_t  s_rxBuf[UART_RX_BUF_SIZE];
static uint16_t s_rxIdx = 0;

/* ──────────────── CRC16 (CCITT) 테이블 (Polynomial 0x1021) ──────────────── */
static uint16_t crc16_table[256];

static void CRC16_InitTable(void)
{
    for (uint16_t i = 0; i < 256U; i++) {
        uint16_t crc = i << 8;
        for (uint8_t j = 0; j < 8U; j++) {
            if (crc & 0x8000U) {
                crc = (crc << 1) ^ 0x1021U;
            } else {
                crc <<= 1;
            }
        }
        crc16_table[i] = crc;
    }
}

/* ──────────────── 내부 함수 ──────────────── */

/**
 * 플랫폼 UART 바이트 전송 (TI UART 드라이버)
 */
static void HAL_UART_Transmit(const uint8_t *data, uint16_t len)
{
    if (s_uartHandle != NULL) {
        UART_write(s_uartHandle, (uint8_t *)data, (size_t)len);
    }
}

/**
 * 플랫폼 UART 수신 (Non-blocking, 1바이트)
 * @return 수신 데이터, 없으면 -1
 */
static int16_t HAL_UART_ReceiveByte(void)
{
    if (s_uartHandle == NULL) return -1;

    uint8_t byte;
    int32_t ret = UART_readPolling(s_uartHandle, &byte, 1U);
    return (ret > 0) ? (int16_t)byte : -1;
}

/**
 * 패킷 프레임 구성 후 전송
 */
static void SendPacket(UartMsgType_t msgType, const uint8_t *payload, uint16_t payloadLen)
{
    uint16_t idx = 0;

    /* SYNC */
    s_txBuf[idx++] = (uint8_t)(UART_SYNC_WORD >> 8);
    s_txBuf[idx++] = (uint8_t)(UART_SYNC_WORD & 0xFF);

    /* MSG TYPE */
    s_txBuf[idx++] = (uint8_t)msgType;

    /* LENGTH */
    s_txBuf[idx++] = (uint8_t)(payloadLen >> 8);
    s_txBuf[idx++] = (uint8_t)(payloadLen & 0xFF);

    /* PAYLOAD */
    if (payload != NULL && payloadLen > 0) {
        memcpy(&s_txBuf[idx], payload, payloadLen);
        idx += payloadLen;
    }

    /* CRC16 (헤더 + payload) */
    uint16_t crc = UART_CalcCRC16(s_txBuf, idx);
    s_txBuf[idx++] = (uint8_t)(crc >> 8);
    s_txBuf[idx++] = (uint8_t)(crc & 0xFF);

    HAL_UART_Transmit(s_txBuf, idx);
}

/* ──────────────── 공개 함수 ──────────────── */

bool UART_Comm_Init(uint32_t baudRate)
{
    /* CRC 테이블 초기화 */
    CRC16_InitTable();

    /* UART 드라이버 초기화 */
    UART_init();

    UART_Params uartParams;
    UART_Params_init(&uartParams);
    uartParams.clockFrequency = MSS_SYS_VCLK;
    uartParams.baudRate       = baudRate;
    uartParams.dataLength     = UART_LEN_8;
    uartParams.stopBits       = UART_STOP_ONE;
    uartParams.parityType     = UART_PAR_NONE;
    uartParams.readDataMode   = UART_DATA_BINARY;
    uartParams.writeDataMode  = UART_DATA_BINARY;
    uartParams.isPinMuxDone   = 1U;
    s_uartHandle = UART_open(0U, &uartParams);
    if (s_uartHandle == NULL) {
        return false;
    }

    s_rxIdx = 0;
    memset(s_txBuf, 0, sizeof(s_txBuf));
    memset(s_rxBuf, 0, sizeof(s_rxBuf));
    return true;
}

uint16_t UART_CalcCRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        uint8_t tableIdx = (uint8_t)((crc >> 8) ^ data[i]);
        crc = (crc << 8) ^ crc16_table[tableIdx];
    }
    return crc;
}

void UART_SendPresenceResult(const PresenceResult_t *result, uint32_t frameNum)
{
    UartPresencePacket_t pkt;

    pkt.frameNum          = frameNum;
    pkt.presenceState     = (uint8_t)result->state;
    pkt.isPresent         = result->isPresent ? 1 : 0;
    pkt.confidencePct     = (uint16_t)(result->confidence * 1000.0f);
    pkt.detectedRangeCm   = (int16_t)(result->detectedRangeM * 100.0f);
    pkt.macroEnergyScaled = (uint16_t)(result->macroEnergy);
    pkt.microEnergyScaled = (uint16_t)(result->microEnergy);

    SendPacket(MSG_TYPE_PRESENCE_STATUS, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendPointCloud(const DetectedPoint_t *points, uint16_t numPoints,
                         uint32_t frameNum)
{
    uint16_t idx = 0;
    uint8_t buf[4 + MAX_DETECTED_POINTS * 8]; /* 간략 패킷 */

    /* 프레임 번호 */
    buf[idx++] = (uint8_t)(frameNum >> 24);
    buf[idx++] = (uint8_t)(frameNum >> 16);
    buf[idx++] = (uint8_t)(frameNum >> 8);
    buf[idx++] = (uint8_t)(frameNum);

    /* 각 포인트: range(2B) + doppler(2B) + snr(2B) + power(2B) */
    for (uint16_t i = 0; i < numPoints && i < MAX_DETECTED_POINTS; i++) {
        int16_t rangeCm = (int16_t)(points[i].rangeMeter * 100.0f);
        int16_t velCmps = (int16_t)(points[i].velocityMps * 100.0f);
        int16_t snr10   = (int16_t)(points[i].snrDb * 10.0f);
        uint16_t power  = (uint16_t)(points[i].peakPower);

        buf[idx++] = (uint8_t)(rangeCm >> 8);
        buf[idx++] = (uint8_t)(rangeCm);
        buf[idx++] = (uint8_t)(velCmps >> 8);
        buf[idx++] = (uint8_t)(velCmps);
        buf[idx++] = (uint8_t)(snr10 >> 8);
        buf[idx++] = (uint8_t)(snr10);
        buf[idx++] = (uint8_t)(power >> 8);
        buf[idx++] = (uint8_t)(power);
    }

    SendPacket(MSG_TYPE_POINT_CLOUD, buf, idx);
}

void UART_SendVitalSigns(const VitalSignsResult_t *vitals)
{
    UartVitalSignsPacket_t pkt;

    pkt.frameNum       = vitals->frameNumber;
    pkt.heartRateBpm10 = (uint16_t)(vitals->heartRateBpm * 10.0f);
    pkt.breathRateBpm10 = (uint16_t)(vitals->breathRateBpm * 10.0f);
    pkt.heartConfPct   = (uint16_t)(vitals->heartConfidence * 1000.0f);
    pkt.breathConfPct  = (uint16_t)(vitals->breathConfidence * 1000.0f);
    pkt.heartWaveform  = (int16_t)(vitals->heartWaveform * 100.0f);
    pkt.breathWaveform = (int16_t)(vitals->breathWaveform * 100.0f);
    pkt.targetRangeCm  = (int16_t)(vitals->targetRangeM * 100.0f);
    pkt.isValid        = vitals->isValid ? 1 : 0;

    SendPacket(MSG_TYPE_VITAL_SIGNS, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendApneaAlert(const ApneaResult_t *apnea)
{
    UartApneaPacket_t pkt;

    pkt.frameNum             = apnea->frameNumber;
    pkt.apneaState           = (uint8_t)apnea->state;
    pkt.severity             = (uint8_t)apnea->severity;
    pkt.isApnea              = apnea->isApnea ? 1 : 0;
    pkt.reserved             = 0;
    pkt.noBreathDurationS10  = (uint16_t)(apnea->noBreathDurationS * 10.0f);
    pkt.breathAmplitude100   = (uint16_t)(apnea->breathAmplitude * 100.0f);
    pkt.apneaEventCount      = apnea->apneaEventCount;
    pkt.totalApneaDurationS  = apnea->totalApneaDurationS;

    SendPacket(MSG_TYPE_APNEA_ALERT, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendSnoreStatus(const SnoreResult_t *snore)
{
    UartSnorePacket_t pkt;

    pkt.frameNum             = snore->frameNumber;
    pkt.snoreState           = (uint8_t)snore->state;
    pkt.snoreLevel           = (uint8_t)snore->level;
    pkt.isSnoring            = snore->isSnoring ? 1 : 0;
    pkt.confidencePct        = (uint8_t)(snore->confidence * 100.0f);
    pkt.ampCV100             = (uint16_t)(snore->ampCV * 100.0f);
    pkt.asymRatio100         = (uint16_t)(snore->asymRatio * 100.0f);
    pkt.kurtosis100          = (uint16_t)(snore->kurtosis * 100.0f);
    pkt.snoreDurationS       = (uint16_t)(snore->snoreDurationS);
    pkt.snoreEventCount      = snore->snoreEventCount;
    pkt.totalSnoreDurationS  = snore->totalSnoreDurationS;

    SendPacket(MSG_TYPE_SNORE_STATUS, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendSleepStage(const SleepStageResult_t *sleep)
{
    UartSleepStagePacket_t pkt;

    pkt.frameNum           = sleep->frameNumber;
    pkt.sleepStage         = (uint8_t)sleep->stage;
    pkt.confidencePct      = (uint8_t)(sleep->confidence * 100.0f);
    pkt.meanHR10           = (uint16_t)(sleep->meanHR * 10.0f);
    pkt.hrVariability100   = (uint16_t)(sleep->hrVariability * 100.0f);
    pkt.meanBR10           = (uint16_t)(sleep->meanBR * 10.0f);
    pkt.brRegularity100    = (uint16_t)(sleep->brRegularity * 100.0f);
    pkt.brAmplitude1000    = (uint16_t)(sleep->brAmplitude * 1000.0f);
    pkt.movementIndex      = (uint16_t)(sleep->movementIndex);
    pkt.totalSleepSec      = sleep->totalSleepSec;
    pkt.wakeEpochs         = sleep->wakeEpochs;
    pkt.n1Epochs           = sleep->n1Epochs;
    pkt.n2Epochs           = sleep->n2Epochs;
    pkt.n3Epochs           = sleep->n3Epochs;
    pkt.remEpochs          = sleep->remEpochs;
    pkt.sleepEfficiencyPct = sleep->sleepEfficiencyPct;
    pkt.epochNumber        = sleep->epochNumber;

    SendPacket(MSG_TYPE_SLEEP_STAGE, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendRangeReport(float rangeM, float velocityMps,
                          uint16_t numTargets, float energy,
                          uint32_t frameNum)
{
    UartRangeReportPacket_t pkt;

    pkt.frameNum      = frameNum;
    pkt.rangeCm       = (int16_t)(rangeM * 100.0f);
    pkt.velocityCmps  = (int16_t)(velocityMps * 100.0f);
    pkt.numTargets    = numTargets;
    pkt.energyScaled  = (uint16_t)(energy);

    SendPacket(MSG_TYPE_RANGE_REPORT, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendFallAlert(const FallResult_t *fall)
{
    UartFallPacket_t pkt;

    pkt.frameNum         = fall->frameNumber;
    pkt.fallState        = (uint8_t)fall->state;
    pkt.isFallDetected   = fall->isFallDetected ? 1 : 0;
    pkt.currentRangeCm   = (int16_t)(fall->currentRangeM * 100.0f);
    pkt.fallVelocityCmps = (int16_t)(fall->fallVelocityMps * 100.0f);
    pkt.rangeChangeCm    = (int16_t)(fall->rangeChangeM * 100.0f);
    pkt.postFallEnergy   = (uint16_t)(fall->postFallEnergy);
    pkt.fallDurationS10  = (uint16_t)(fall->fallDurationS * 10.0f);
    pkt.fallEventCount   = fall->fallEventCount;

    SendPacket(MSG_TYPE_FALL_ALERT, (const uint8_t *)&pkt, sizeof(pkt));
}

void UART_SendTrackingResult(const TrackingResult_t *tracking)
{
    UartTrackingPacket_t pkt;
    memset(&pkt, 0, sizeof(pkt));

    pkt.frameNum    = tracking->frameNumber;
    pkt.numPersons  = tracking->numPersons;
    pkt.presence    = tracking->presence;

    for (uint8_t i = 0; i < tracking->numPersons && i < TRACKING_MAX_PERSONS; i++) {
        const TrackedPerson_t *p = &tracking->persons[i];
        UartTrackedPersonEntry_t *e = &pkt.persons[i];

        e->personId      = p->id;
        e->posXCm        = (int16_t)(p->posX * 100.0f);
        e->posYCm        = (int16_t)(p->posY * 100.0f);
        e->velXCmps      = (int16_t)(p->velX * 100.0f);
        e->velYCmps      = (int16_t)(p->velY * 100.0f);
        e->rangeCm       = (int16_t)(p->rangeM * 100.0f);
        e->azimuthDeg10  = (int16_t)(p->azimuthDeg * 10.0f);
        e->confidencePct = (uint16_t)(p->confidence * 1000.0f);
    }

    uint16_t payloadLen = 8U + (uint16_t)tracking->numPersons
                        * (uint16_t)sizeof(UartTrackedPersonEntry_t);
    SendPacket(MSG_TYPE_TRACKING_INFO, (const uint8_t *)&pkt, payloadLen);
}

void UART_SendRangeProfile(const float *profile, uint16_t numBins, uint32_t frameNum)
{
    uint16_t idx = 0;
    uint8_t buf[4 + RADAR_NUM_RANGE_BINS * 2];

    buf[idx++] = (uint8_t)(frameNum >> 24);
    buf[idx++] = (uint8_t)(frameNum >> 16);
    buf[idx++] = (uint8_t)(frameNum >> 8);
    buf[idx++] = (uint8_t)(frameNum);

    for (uint16_t i = 0; i < numBins; i++) {
        uint16_t val = (uint16_t)(profile[i]);
        buf[idx++] = (uint8_t)(val >> 8);
        buf[idx++] = (uint8_t)(val);
    }

    SendPacket(MSG_TYPE_RANGE_PROFILE, buf, idx);
}

uint8_t UART_ProcessRxCommand(uint8_t *payloadBuf, uint16_t *payloadLen)
{
    int16_t byte;

    while ((byte = HAL_UART_ReceiveByte()) >= 0) {
        s_rxBuf[s_rxIdx++] = (uint8_t)byte;

        if (s_rxIdx >= UART_RX_BUF_SIZE) {
            s_rxIdx = 0;
        }

        /* 최소 헤더 + CRC 수신 확인 */
        if (s_rxIdx >= (UART_HEADER_SIZE + UART_CRC_SIZE)) {
            uint16_t sync = ((uint16_t)s_rxBuf[0] << 8) | s_rxBuf[1];
            if (sync != UART_SYNC_WORD) {
                /* 동기 실패 → 1바이트 씩 앞으로 밀기 */
                memmove(s_rxBuf, &s_rxBuf[1], s_rxIdx - 1);
                s_rxIdx--;
                continue;
            }

            uint8_t  msgType = s_rxBuf[2];
            uint16_t pLen    = ((uint16_t)s_rxBuf[3] << 8) | s_rxBuf[4];
            uint16_t totalLen = UART_HEADER_SIZE + pLen + UART_CRC_SIZE;

            if (s_rxIdx >= totalLen) {
                /* CRC 검증 */
                uint16_t rxCrc = ((uint16_t)s_rxBuf[totalLen - 2] << 8)
                                 | s_rxBuf[totalLen - 1];
                uint16_t calcCrc = UART_CalcCRC16(s_rxBuf, totalLen - 2);

                if (rxCrc == calcCrc) {
                    if (payloadBuf != NULL && pLen > 0) {
                        memcpy(payloadBuf, &s_rxBuf[UART_HEADER_SIZE], pLen);
                    }
                    if (payloadLen != NULL) {
                        *payloadLen = pLen;
                    }
                    s_rxIdx = 0;
                    return msgType;
                }
                s_rxIdx = 0;
            }
        }
    }
    return 0;
}

void UART_SendRawBytes(const uint8_t *data, uint16_t len)
{
    HAL_UART_Transmit(data, len);
}

void UART_SendRawBytesPolling(const uint8_t *data, uint16_t len)
{
    if (s_uartHandle != NULL && data != NULL && len > 0U) {
        (void)UART_writePolling(s_uartHandle, (uint8_t *)data, (size_t)len);
    }
}
