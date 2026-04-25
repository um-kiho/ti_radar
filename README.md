# AWR6843AOP 60GHz 레이더 존재 감지 시스템

## 개요

AWR6843AOP (Antenna-on-Package) 60GHz FMCW 레이더를 이용한 **존재 감지(Presence Detection)** 시스템입니다.
내장 ARM Cortex-R4F MCU + C674x DSP에서 신호 처리 및 존재 판정을 수행하고, UART로 결과를 출력합니다.

## 시스템 사양

| 항목 | 값 |
|------|-----|
| 센서 | AWR6843AOP (TI) |
| 주파수 | 60 ~ 63.2 GHz |
| 대역폭 | 3.2 GHz |
| 안테나 | 3TX / 4RX (패키지 내장) |
| 거리 해상도 | ~4.7 cm |
| 최대 감지 거리 | ~5 m |
| 프레임 레이트 | 20 FPS |
| 출력 | UART (921600 baud) |
| MCU | ARM Cortex-R4F @ 200MHz |
| DSP | C674x @ 600MHz |

## 프로젝트 구조

```
radar_60ghz_awr6843/
├── README.md                      ← 이 파일
├── include/
│   ├── radar_config.h             ← Chirp/Frame/존재감지 파라미터
│   ├── data_processing.h          ← 신호 처리 파이프라인 인터페이스
│   ├── presence_detection.h       ← 존재 감지 상태 머신 인터페이스
│   └── uart_comm.h                ← UART 통신 프로토콜
├── src/
│   ├── main.c                     ← 메인 엔트리 (시스템 통합)
│   ├── radar_config.c             ← 레이더 설정 초기화
│   ├── data_processing.c          ← Range/Doppler FFT, CFAR, 에너지 계산
│   ├── presence_detection.c       ← 존재 감지 상태 머신 구현
│   └── uart_comm.c                ← UART 패킷 송수신
├── config/
│   └── chirp_profile.cfg          ← mmWave SDK CLI 형식 설정 파일
├── tools/
│   ├── uart_monitor.py            ← PC용 실시간 모니터링 도구
│   └── requirements.txt           ← Python 의존성
└── docs/
    └── (회로도, 핀맵 등 문서)
```

## 하드웨어 구성

### 필요 장비

1. **AWR6843AOP EVM (BOOST-AWR6843AOPEVM)**
   - TI 공식 평가 보드
   - USB 연결로 전원 공급 + UART 통신
   - 구매: [TI Store](https://www.ti.com/tool/BOOST-AWR6843AOPEVM)

2. **MMWAVEICBOOST (캐리어 보드)** (선택)
   - EVM과 함께 사용하는 인터페이스 보드
   - JTAG 디버깅, 추가 UART 포트 제공

3. **USB 케이블** (Micro-USB)

4. **BLE 모듈** (선택, Wi-Fi/BLE 출력 시)
   - CC2642R SimpleLink BLE 모듈 권장
   - UART로 AWR6843AOP와 연결

### EVM 점퍼/스위치 설정

```
SOP 스위치 설정 (플래싱 모드):
  SOP0 = 0, SOP1 = 0, SOP2 = 1  → 기능 모드 (정상 실행)
  SOP0 = 1, SOP1 = 0, SOP2 = 1  → 플래싱 모드 (펌웨어 다운로드)

UART 포트 (USB 연결 시 2개 COM 포트 생성):
  - 낮은 번호 COM 포트 → CLI/설정 포트
  - 높은 번호 COM 포트 → 데이터 포트
```

### 핀 연결 (BLE 모듈 연결 시)

```
AWR6843AOP          CC2642R BLE
─────────────────────────────────
UART TX (Pin XX) → UART RX
UART RX (Pin XX) ← UART TX
GND              ── GND
3.3V             → VCC (3.3V)
```

## 개발 환경 설정

### 1. 소프트웨어 설치

| 소프트웨어 | 버전 | 용도 |
|-----------|------|-----|
| [Code Composer Studio (CCS)](https://www.ti.com/tool/CCSTUDIO) | 12.x+ | IDE / 디버거 |
| [mmWave SDK](https://www.ti.com/tool/MMWAVE-SDK) | 3.6+ | 레이더 드라이버/라이브러리 |
| [mmWave Industrial Toolbox](https://dev.ti.com/tirex/explore/node?node=A__AEsFOkiY8g0WR6kzhDHf.A__com.ti.mmwave.industrial.toolbox) | 최신 | 존재 감지 데모 참조 |
| [UniFlash](https://www.ti.com/tool/UNIFLASH) | 최신 | 펌웨어 플래싱 |
| Python 3.8+ | 3.8+ | PC 모니터링 도구 |

### 2. mmWave SDK 설치 경로

```
기본 설치 경로: C:\ti\mmwave_sdk_<version>
환경변수 설정:
  MMWAVE_SDK_INSTALL_PATH = C:\ti\mmwave_sdk_03_06_xx_xx
  TI_PRODUCTS_DIR = C:\ti
```

### 3. CCS 프로젝트 생성

```
1) CCS 실행 → File → New → CCS Project
2) Target: AWR6843
3) Connection: Texas Instruments XDS110 USB Debug Probe
4) Project Type: Empty Project (with main.c)
5) Include paths 추가:
     ${MMWAVE_SDK_INSTALL_PATH}/packages
     ${PROJECT_ROOT}/include
6) Library paths 추가:
     ${MMWAVE_SDK_INSTALL_PATH}/packages/ti/drivers/lib
     ${MMWAVE_SDK_INSTALL_PATH}/packages/ti/control/mmwavelink/lib
7) 링크할 라이브러리:
     libmmwavelink_xwr68xx.aer4f
     libmmwave_xwr68xx.aer4f
     libdrivers_xwr68xx.aer4f
     libdsplib.ae674
```

### 4. 빌드 및 플래싱

```bash
# CCS에서 빌드 후 .bin 파일 생성됨

# UniFlash로 플래싱:
# 1) SOP 스위치를 플래싱 모드로 변경
# 2) UniFlash 실행 → AWR6843 선택
# 3) .bin 파일 로드 → Program 클릭
# 4) SOP 스위치를 기능 모드로 복원
# 5) 리셋
```

## 사용법

### 펌웨어 실행

1. EVM을 PC에 USB로 연결
2. 펌웨어 플래싱 (최초 1회)
3. SOP을 기능 모드로 설정 후 리셋
4. 자동으로 레이더 동작 시작

### PC 모니터링

```bash
# Python 의존성 설치
cd tools
pip install -r requirements.txt

# 실시간 모니터링 시작
python uart_monitor.py --port COM5 --baud 921600

# CSV 로깅 포함
python uart_monitor.py --port COM5 --baud 921600 --log presence_log.csv
```

출력 예시:
```
============================================================
  AWR6843AOP 레이더 존재 감지 모니터
  포트: COM5  보레이트: 921600
  종료: Ctrl+C
============================================================
[14:23:01.234] ● Frame:   102 상태:PRESENT    신뢰도: 87.5% 거리: 152cm macro: 3200 micro:  850
[14:23:01.284] ● Frame:   103 상태:PRESENT    신뢰도: 85.2% 거리: 155cm macro: 3100 micro:  820
[14:23:01.334] ○ Frame:   104 상태:LEAVING    신뢰도: 42.1% 거리: 280cm macro: 1200 micro:  300
```

## 신호 처리 파이프라인

```
ADC Raw Data (256 samples × 64 chirps × 4 RX)
       │
       ▼
┌─────────────────┐
│  Hanning Window  │
└───────┬─────────┘
        ▼
┌─────────────────┐
│   Range FFT      │  → 256-point FFT per chirp
│   (1D FFT)       │
└───────┬─────────┘
        ▼
┌─────────────────┐
│  Doppler FFT     │  → 64-point FFT per range bin
│  (2D FFT)        │
└───────┬─────────┘
        ▼
┌─────────────────┐
│  Power Map       │  → |FFT|² 합산 (Non-coherent integration)
└───────┬─────────┘
        ▼
┌─────────────────┐
│  CA-CFAR         │  → 적응적 임계값 검출
│  Detection       │
└───────┬─────────┘
        ▼
┌─────────────────┐
│  Energy Calc     │  → Macro/Micro 에너지 계산
└───────┬─────────┘
        ▼
┌─────────────────────────┐
│  Presence State Machine  │  → ABSENT/DETECTING/PRESENT/LEAVING
└───────┬─────────────────┘
        ▼
    UART Output → PC / BLE Module
```

## 파라미터 튜닝 가이드

`include/radar_config.h`에서 주요 파라미터를 조정할 수 있습니다:

| 파라미터 | 기본값 | 설명 |
|---------|--------|-----|
| `PRESENCE_NEAR_RANGE_M` | 0.2m | 최소 감지 거리 |
| `PRESENCE_FAR_RANGE_M` | 5.0m | 최대 감지 거리 |
| `PRESENCE_MACRO_THRESHOLD` | 2000 | 대형 움직임 임계값 (↑ 감도 낮춤) |
| `PRESENCE_MICRO_THRESHOLD` | 100 | 미세 움직임 임계값 (↑ 감도 낮춤) |
| `PRESENCE_CONFIRM_FRAMES` | 3 | 존재 확정 필요 프레임 수 |
| `PRESENCE_ABSENT_FRAMES` | 30 | 부재 확정 필요 프레임 수 (30 × 50ms = 1.5초) |
| `CFAR_THRESHOLD_SCALE` | 12 dB | CFAR 검출 임계값 |

## UART 프로토콜

```
패킷 구조: [SYNC(2B)] [TYPE(1B)] [LEN(2B)] [PAYLOAD(NB)] [CRC16(2B)]

SYNC = 0xAA55 (Big-endian)
CRC  = CRC16-CCITT

메시지 타입:
  0x01 = 존재 감지 결과
  0x02 = 포인트 클라우드
  0x03 = Range Profile
  0x80 = 임계값 설정 명령
  0x81 = 센서 시작
  0x82 = 센서 중지
  0x83 = 리셋
```

## 참고 자료

- [AWR6843AOP 데이터시트](https://www.ti.com/product/AWR6843AOP)
- [mmWave SDK User Guide](https://www.ti.com/lit/ug/swru546)
- [Presence Detection Application Note](https://www.ti.com/lit/an/swra581)
- [mmWave Sensing Estimator](https://dev.ti.com/gallery/view/mmwave/mmWaveSensingEstimator/)
- [Radar Fundamentals (TI Training)](https://training.ti.com/mmwave-training-series)

## 라이선스

이 프로젝트는 MIT 라이선스를 따릅니다. TI mmWave SDK 코드는 TI 라이선스를 따릅니다.
