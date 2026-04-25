# 60GHz 레이더 안테나 / 센서 모듈 제품 참고

현재 프로젝트는 **TI AWR6843AOP(칩)** 를 사용 중이며, 아래는 **다른 제조사 60GHz 레이더 안테나·센서 제품** 참고용 목록입니다.  
(안테나 내장 모듈 또는 트랜시버 프론트엔드 위주)

---

## 1. 인피니언 (Infineon)

| 제품 | 설명 | 안테나/채널 | 비고 |
|------|------|-------------|------|
| **BGT60UTR11AIP** | 60GHz FMCW 레이더 센서 (IoT/소비재) | **1 TX, 1 RX** 내장 안테나, 3 dBi | 57.4~63 GHz, 0.2~15 m, 174 mA |
| **BGT60TR13C** | 60GHz 레이더 센서 (Antenna-in-Package) | AIP, 6.5×5.0×0.85 mm³ | 5.5 GHz BW, 데모 보드 있음 |

- 링크: [Infineon 60GHz radar sensors](https://www.infineon.com/cms/en/product/sensor/radar-sensors/radar-sensors-for-iot/60ghz-radar/bgt60utr11aip/)  
- 디키키 등에서 BGT60UTR11AIP 구매 가능

---

## 2. 실리콘 레이더 (Silicon Radar)

| 제품 | 설명 | 안테나/채널 | 비고 |
|------|------|-------------|------|
| **TR2_060_095** | 60GHz 레이더 트랜시버 프론트엔드 | **1 TX, 2 RX** (LGA64, 6×6 mm²) | 56.1~66 GHz (57~64 GHz 동작), FMCW/CW |

- 주파수: 57–64 GHz  
- 소비전력: 610 mW (연속), 단일 3.3 V  
- 용도: 드론, 공장 자동화, 산업용 센싱  
- 링크: [Silicon Radar TR2_060_095](https://siliconradar.com/products/single-product/60-ghz-radar-transceiver-tr2‑060‑095/)

---

## 3. 미스트랄 솔루션스 (Mistral Solutions) – TI IWR6843 기반

| 제품 | 설명 | 안테나 형태 | 비고 |
|------|------|-------------|------|
| **60GHz AoPCB Module** | IWR6843 ES2.0 기반 산업용 mmWave 모듈 | **Antenna-on-PCB** (Tapered 3E 또는 ODS 1E 옵션) | 60~64 GHz, 3 TX / 4 RX |
| **60GHz AoP Module** | IWR6843 기반, 패키지 위 안테나 | **Antenna-on-Package** (46.25×15.76×5 mm) | USB/UART/CAN/SPI, -40°C~85°C |

- 4 GHz 연속 대역폭, FMCW 트랜시버, DSP·FFT·CFAR 하드웨어 가속  
- 링크: [Mistral 60GHz Industrial mmWave](https://mistralsolutions.com/60ghz-industrial-mmwave-radar-module/), [60GHz AoP Module](https://www.mistralsolutions.com/product/60ghz-indl-aop-module/)

---

## 4. AIWiSe (FMCW 모듈)

| 제품 | 설명 | 안테나 | 비고 |
|------|------|--------|------|
| **AW-FMCW-EV-602 / AW-FMCW-EV-605** | 60GHz FMCW 평가 보드 | 칩 내장 온칩 안테나, 다중 안테나 | 존재 감지, 인원 계수 등 |

- 링크: [AIWiSe 60 GHz Radar Module](https://deepwise888.github.io/AIWiSeDoc/product/60g.html) (문서 기준)

---

## 5. 60GHz 안테나(연구/컴포넌트) 참고

- **패치 안테나 어레이**: 60 GHz 대역용 패치 어레이 논문/시제품 다수 (IEEE 등).  
  - 57–64 GHz 비면허 대역, 5×5 어레이 예시로 약 18.5 dBi 이득, 생체 신호(도플러) 레이더 등에 사용.
- **별도 안테나 컴포넌트**: 60 GHz용 **단독 판매 패치/어레이**는 레이더 SoC와 분리된 제품이 많지 않고, 대부분 **모듈/트랜시버에 안테나 내장** 형태로 판매됨.

---

## 요약

| 제조사 | 제품 예시 | 안테나 구성 | 용도 |
|--------|-----------|-------------|------|
| Infineon | BGT60UTR11AIP, BGT60TR13C | 1T1R 또는 AIP | IoT, 소비재, 근거리 감지 |
| Silicon Radar | TR2_060_095 | 1T2R 프론트엔드 | 산업용, 드론, FMCW/CW |
| Mistral | 60GHz AoPCB / AoP Module | 3T4R, AoPCB 또는 AoP | 산업용, TI IWR6843 기반 |
| AIWiSe | AW-FMCW-EV-60x | 온칩 다중 안테나 | 평가/존재감지·인원계수 |

**참고**: 위 제품은 “레이더 안테나가 포함된 모듈/프론트엔드” 기준입니다. 현재 프로젝트에서 사용 중인 **TI AWR6843AOP** 는 **Antenna-on-Package (AOP)** 로, 칩과 안테나가 일체형입니다.

— 문서 끝 —
