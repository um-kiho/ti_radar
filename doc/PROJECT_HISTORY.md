# AWR6843AOP 60GHz 레이더 프로젝트 – 개발 내역

문서 버전: 1.0  
최종 갱신: 프로젝트 진행 중 (시험 단계 전)

---

## 1. 프로젝트 개요

| 항목 | 내용 |
|------|------|
| **타겟** | TI AWR6843AOP (60GHz FMCW, Antenna-on-Package) |
| **플랫폼** | 내장 ARM Cortex-R4F MCU + C674x DSP (PC 미사용) |
| **출력** | UART 921600 baud (추가: Wi‑Fi/BLE 모듈 연동 예정) |
| **개발 환경** | TI Code Composer Studio, mmWave SDK |
| **상태** | SDK 통합 완료, **CCS 빌드 → 시험 단계 전환 준비** |

---

## 2. 구현 기능 목록 (추가 순서)

| 순서 | 기능 | 설명 | 출력/명령 |
|------|------|------|-----------|
| 1 | **존재 감지** | 인체/물체 유무, 거리, 에너지 | `MSG_TYPE_PRESENCE_STATUS` |
| 2 | **생체 신호** | 비접촉 심박·호흡 (위상→BPF→FFT) | `MSG_TYPE_VITAL_SIGNS` |
| 3 | **무호흡 감지** | 설정 시간 이상 호흡 미감지 시 경보 | `MSG_TYPE_APNEA_ALERT`, `CMD_SET_APNEA` |
| 4 | **주기적 거리 전송** | 설정 주기로 감지 거리/속도 전송 | `MSG_TYPE_RANGE_REPORT`, `CMD_SET_RANGE_INTERVAL` |
| 5 | **낙상 감지** | 속도·거리 변화·부동 구간 기반 낙상 판정 | `MSG_TYPE_FALL_ALERT`, `CMD_FALL_ACK` |
| 6 | **코골이 감지** | 호흡 파형 변동·비대칭·첨도 등으로 코골이 판별 | `MSG_TYPE_SNORE_STATUS` |
| 7 | **수면 단계** | NREM(N1/N2/N3), REM, WAKE (30초 에포크) | `MSG_TYPE_SLEEP_STAGE` |

---

## 3. 파일별 변경/추가 내역

### 3.1 include/

| 파일 | 변경 내용 |
|------|-----------|
| **radar_config.h** | 존재감지·RF·ADC 파라미터 → 생체신호·무호흡·코골이·거리주기·낙상·**수면단계** 파라미터 순차 추가 (수면 단계 17개 상수) |
| **data_processing.h** | 복소수·검출점·처리결과·DSP 버퍼·파이프라인 API (기본) |
| **presence_detection.h** | 존재 감지 상태·결과·컨텍스트·API |
| **vital_signs.h** | 생체신호 결과 + 무호흡(Apnea) 상태/결과/심각도·API |
| **fall_detection.h** | (신규) 낙상 상태·결과·위치 히스토리·API |
| **snore_detection.h** | (신규) 코골이 상태·강도·결과·API |
| **sleep_staging.h** | (신규) SleepStage_t, 결과/컨텍스트 구조체, 에포크 기반 API |
| **uart_comm.h** | PRESENCE → VITAL_SIGNS, APNEA, RANGE_REPORT, FALL, SNORE, **SLEEP_STAGE** 메시지 타입·패킷 구조·전송 함수 추가 |

### 3.2 src/

| 파일 | 변경 내용 |
|------|-----------|
| **main.c** | DSP→존재감지→거리전송→낙상→생체→무호흡→코골이→**수면단계** 통합, 전역 컨텍스트/결과, CMD 처리(APNEA/RANGE_INTERVAL/FALL_ACK), 부재 시 리셋에 수면단계 포함 |
| **radar_config.c** | 레이더 설정 초기화 (주석으로 SDK 적용 예시) |
| **data_processing.c** | Hanning, Range/Doppler FFT, Power Map, CFAR, 에너지 계산 |
| **presence_detection.c** | 존재 감지 상태 머신, IIR, 최근접 거리 |
| **vital_signs.c** | 위상 추출·언래핑·DC제거·BPF·Real FFT·피크 검출·무호흡 상태 머신 |
| **fall_detection.c** | (신규) 낙상 다단계 상태 머신, 속도·거리·부동 판정 |
| **snore_detection.c** | (신규) 호흡 파형 통계(CV·비대칭·첨도 등), 코골이 상태 머신 |
| **sleep_staging.c** | (신규) 30초 에포크 특성 추출, 점수 기반 NREM/REM 분류, 상태 전이·기저값 추적 |
| **uart_comm.c** | 각 메시지 타입별 패킷 구성 및 `UART_Send*` 구현 (**UART_SendSleepStage** 포함) |

### 3.3 config/

| 파일 | 변경 내용 |
|------|-----------|
| **chirp_profile.cfg** | mmWave SDK CLI 형식 Chirp/프레임 설정 (존재 감지용) |

### 3.4 tools/

| 파일 | 변경 내용 |
|------|-----------|
| **uart_monitor.py** | 수신: PRESENCE, VITAL, APNEA, RANGE_REPORT, FALL, SNORE, **SLEEP_STAGE** 파싱·출력·CSV 로깅. 명령: 임계값, 시작/중지/리셋, APNEA 타임아웃, 거리 주기, 낙상 ACK. 수면단계 패킷 38바이트, 리틀엔디안 파싱·예외 처리 |
| **requirements.txt** | pyserial |

### 3.5 기타

| 파일 | 변경 내용 |
|------|-----------|
| **README.md** | 프로젝트 구조·하드웨어·개발환경·사용법·파이프라인·UART 요약·튜닝 (기본 문서) |
| **doc/PROJECT_HISTORY.md** | (본 문서) 전체 개발 내역 |

---

## 4. UART 프로토콜 요약

- **프레임**: `[SYNC 2B][TYPE 1B][LEN 2B][PAYLOAD][CRC16 2B]`, SYNC = 0xAA55  
- **수신(MCU→PC)**  
  - 0x01 Presence, 0x02 Point Cloud, 0x03 Range Profile, 0x04 Energy  
  - 0x05 Vital Signs, 0x06 Apnea Alert, 0x07 Range Report  
  - 0x08 Fall Alert, 0x09 Snore Status, **0x0A Sleep Stage**  
  - 0x10 System Status, 0x20 Config ACK  
- **명령(PC→MCU)**  
  - 0x80 임계값, 0x81 Start, 0x82 Stop, 0x83 Reset  
  - 0x84 Apnea 타임아웃, 0x85 거리 전송 주기, 0x86 낙상 ACK  

수면 단계 패킷(`UartSleepStagePacket_t`)은 38바이트, 리틀엔디안.  
필드: frameNum, sleepStage, confidencePct, meanHR10, hrVariability100, meanBR10, brRegularity100, brAmplitude1000, movementIndex, totalSleepSec, wake/n1/n2/n3/rem epochs, sleepEfficiencyPct, epochNumber.

---

## 5. 주요 파라미터 위치 (radar_config.h)

- **존재 감지**: PRESENCE_*  
- **생체 신호**: VITAL_*  
- **무호흡**: APNEA_*  
- **거리 전송 주기**: RANGE_REPORT_INTERVAL_MS  
- **낙상**: FALL_*  
- **코골이**: SNORE_*  
- **수면 단계**: SLEEP_EPOCH_SEC, SLEEP_MAX_EPOCH_SAMPLES, SLEEP_*_THRESH, SLEEP_HR_*, SLEEP_BR_*, SLEEP_CONFIRM_EPOCHS, SLEEP_BASELINE_WARMUP  

---

## 6. 현재 프로젝트 디렉터리 구조

```
radar_60ghz_awr6843/
├── README.md
├── radar_60ghz_awr6843.projectspec   ← CCS 프로젝트 설정
├── doc/
│   └── PROJECT_HISTORY.md     ← 본 문서
├── include/
│   ├── radar_config.h
│   ├── data_processing.h
│   ├── presence_detection.h
│   ├── vital_signs.h
│   ├── fall_detection.h
│   ├── snore_detection.h
│   ├── sleep_staging.h
│   └── uart_comm.h
├── src/
│   ├── main.c
│   ├── radar_config.c
│   ├── data_processing.c
│   ├── presence_detection.c
│   ├── vital_signs.c
│   ├── fall_detection.c
│   ├── snore_detection.c
│   ├── sleep_staging.c
│   ├── uart_comm.c
│   └── board_config.c        ← Pinmux/GPIO 보드 설정
├── config/
│   ├── chirp_profile.cfg
│   └── awr6843aop_mss.cmd    ← 링커 스크립트
└── tools/
    ├── uart_monitor.py
    └── requirements.txt
```

---

## 7. SDK 통합 내역

- mmWave SDK 헤더 활성화 (`main.c`, `radar_config.c`, `data_processing.c`, `uart_comm.c`)
- SDK API 호출 코드 활성화:
  - `SOC_init()`, `ESM_init()`, `Pinmux_config()` (시스템 초기화)
  - `GPIO_init()`, `GPIO_setConfig()`, `GPIO_write()` (LED 제어)
  - `SemaphoreP_create()`, `SemaphoreP_pend()`, `SemaphoreP_post()` (프레임 동기화)
  - `UART_init()`, `UART_open()`, `UART_write()`, `UART_readPolling()` (UART 통신)
  - `rlSetChannelConfig()`, `rlSetAdcOutConfig()`, `rlSetProfileConfig()` (레이더 설정)
  - `rlSetChirpConfig()`, `rlSetFrameConfig()`, `rlSensorStart/Stop()` (센서 제어)
- CRC16 테이블: 불완전한 const 배열 → 런타임 초기화 함수로 교체 (정확성 보장)
- CCS 프로젝트 설정: `.projectspec`, 링커 스크립트(`awr6843aop_mss.cmd`), 보드 설정(`board_config.c`) 추가

---

## 8. 현재 상태 및 다음 단계

- **현재**: SDK 통합 완료. CCS 빌드 → 시험 단계 전환 준비.
- **다음 단계**
  1. CCS에서 `.projectspec`로 프로젝트 임포트
  2. `MMWAVE_SDK_INSTALL_PATH` 환경 변수 확인 후 빌드
  3. AWR6843AOP EVM 플래시 후 UART로 `uart_monitor.py` 연결
  4. 빌드 에러 시 보드별 핀 매핑(`board_config.c`), GPIO 인덱스 조정
  5. 인체 감지 구간에서 30초 이상 유지하며 수면 단계 메시지 수신 확인
  6. 필요 시 `radar_config.h` 및 각 모듈 파라미터 튜닝

— 문서 끝 —
