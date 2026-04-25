/**
 * @file    radar_config.c
 * @brief   AWR6843AOP 레이더 설정 초기화 및 하드웨어 적용
 */

#include "radar_config.h"

/* mmWave SDK 드라이버 */
#include <ti/drivers/soc/soc.h>
#include <ti/control/mmwavelink/mmwavelink.h>

void Radar_Config_Init(RadarChirpConfig_t *chirpCfg,
                       RadarFrameConfig_t *frameCfg,
                       PresenceConfig_t   *presCfg)
{
    /* Chirp 파라미터 */
    chirpCfg->startFreqGHz      = RADAR_START_FREQ_GHZ;
    chirpCfg->freqSlopeMHzPerUs = RADAR_FREQ_SLOPE_MHZ_US;
    chirpCfg->idleTimeUs        = RADAR_IDLE_TIME_US;
    chirpCfg->rampEndTimeUs     = RADAR_RAMP_END_TIME_US;
    chirpCfg->adcStartTimeUs    = RADAR_ADC_START_TIME_US;
    chirpCfg->adcSamples        = RADAR_ADC_SAMPLES;
    chirpCfg->sampleRateKsps    = RADAR_ADC_SAMPLE_RATE_KSPS;

    /* 프레임 파라미터 */
    frameCfg->chirpsPerFrame  = RADAR_CHIRPS_PER_FRAME;
    frameCfg->framePeriodMs   = RADAR_FRAME_PERIOD_MS;
    frameCfg->numTx           = RADAR_NUM_TX;
    frameCfg->numRx           = RADAR_NUM_RX;

    /* 존재 감지 파라미터 */
    presCfg->nearRangeM      = PRESENCE_NEAR_RANGE_M;
    presCfg->farRangeM       = PRESENCE_FAR_RANGE_M;
    presCfg->energyThreshold = PRESENCE_ENERGY_THRESHOLD;
    presCfg->microThreshold  = PRESENCE_MICRO_THRESHOLD;
    presCfg->macroThreshold  = PRESENCE_MACRO_THRESHOLD;
    presCfg->confirmFrames   = PRESENCE_CONFIRM_FRAMES;
    presCfg->absentFrames    = PRESENCE_ABSENT_FRAMES;
}

void Radar_Config_ApplyToHardware(const RadarChirpConfig_t *chirpCfg,
                                  const RadarFrameConfig_t *frameCfg)
{
    int32_t retVal;

    /* ── 채널 설정 (TX/RX 활성화) ── */
    rlChanCfg_t channelCfg = {0};
    channelCfg.rxChannelEn = (1U << frameCfg->numRx) - 1U;  /* 4RX: 0x0F */
    channelCfg.txChannelEn = (1U << frameCfg->numTx) - 1U;  /* 3TX: 0x07 */
    channelCfg.cascading   = 0U;
    retVal = rlSetChannelConfig(RL_DEVICE_MAP_CASCADED_1, &channelCfg);
    (void)retVal;

    /* ── ADC 출력 설정 ── */
    rlAdcOutCfg_t adcOutCfg = {0};
    adcOutCfg.fmt.b2AdcBits   = 2U;  /* 16비트 */
    adcOutCfg.fmt.b2AdcOutFmt = 1U;  /* Complex output */
    retVal = rlSetAdcOutConfig(RL_DEVICE_MAP_CASCADED_1, &adcOutCfg);
    (void)retVal;

    /* ── 프로파일 설정 ── */
    rlProfileCfg_t profileCfg = {0};
    profileCfg.profileId            = 0U;
    profileCfg.startFreqConst       = (uint32_t)(chirpCfg->startFreqGHz
                                                  * (1U << 26) / 3.6f);
    profileCfg.freqSlopeConst       = (int16_t)(chirpCfg->freqSlopeMHzPerUs
                                                 * (1U << 26) / (3.6e3f * 1e6f));
    profileCfg.idleTimeConst        = (uint32_t)(chirpCfg->idleTimeUs * 10.0f);
    profileCfg.rampEndTime          = (uint32_t)(chirpCfg->rampEndTimeUs * 10.0f);
    profileCfg.adcStartTimeConst    = (uint16_t)(chirpCfg->adcStartTimeUs * 10.0f);
    profileCfg.numAdcSamples        = chirpCfg->adcSamples;
    profileCfg.digOutSampleRate     = chirpCfg->sampleRateKsps;
    profileCfg.txOutPowerBackoffCode = 0U;
    profileCfg.hpfCornerFreq1       = 0U;   /* 175 kHz */
    profileCfg.hpfCornerFreq2       = 0U;   /* 350 kHz */
    profileCfg.rxGain               = 30U;  /* 30 dB RX gain */
    retVal = rlSetProfileConfig(RL_DEVICE_MAP_CASCADED_1, 1U, &profileCfg);
    (void)retVal;

    /* ── Chirp 설정 (TX 안테나별 TDM) ── */
    for (uint8_t tx = 0; tx < frameCfg->numTx; tx++) {
        rlChirpCfg_t chirpCfgHw = {0};
        chirpCfgHw.chirpStartIdx = tx;
        chirpCfgHw.chirpEndIdx   = tx;
        chirpCfgHw.profileId     = 0U;
        chirpCfgHw.txEnable      = (1U << tx);
        retVal = rlSetChirpConfig(RL_DEVICE_MAP_CASCADED_1, 1U, &chirpCfgHw);
        (void)retVal;
    }

    /* ── 프레임 설정 ── */
    rlFrameCfg_t frameCfgHw = {0};
    frameCfgHw.chirpStartIdx    = 0U;
    frameCfgHw.chirpEndIdx      = (uint16_t)(frameCfg->numTx - 1U);
    frameCfgHw.numLoops         = frameCfg->chirpsPerFrame / frameCfg->numTx;
    frameCfgHw.numFrames        = 0U;  /* 무한 반복 */
    frameCfgHw.framePeriodicity = (uint32_t)frameCfg->framePeriodMs * 5000U;
    frameCfgHw.frameTriggerDelay = 0U;
    retVal = rlSetFrameConfig(RL_DEVICE_MAP_CASCADED_1, &frameCfgHw);
    (void)retVal;
}
