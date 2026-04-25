"""
AWR6843AOP 레이더 UART 모니터링 도구 (PC 측)

기능:
  - UART를 통해 레이더 MCU에서 전송된 존재 감지 결과 수신/표시
  - 실시간 콘솔 출력 + 선택적 CSV 로깅
  - 임계값 설정 명령 전송

사용법:
  python uart_monitor.py --port COM3 --baud 921600
  python uart_monitor.py --port /dev/ttyACM0 --baud 921600 --log output.csv

필요 패키지:
  pip install pyserial
"""

import struct
import time
import argparse
import csv
import sys
from datetime import datetime

try:
    import serial
except ImportError:
    print("pyserial이 필요합니다: pip install pyserial")
    sys.exit(1)

# ──── 프로토콜 상수 ────
SYNC_WORD = 0xAA55
HEADER_SIZE = 5
CRC_SIZE = 2

MSG_TYPE_PRESENCE_STATUS = 0x01
MSG_TYPE_POINT_CLOUD = 0x02
MSG_TYPE_RANGE_PROFILE = 0x03
MSG_TYPE_ENERGY_INFO = 0x04
MSG_TYPE_VITAL_SIGNS = 0x05
MSG_TYPE_APNEA_ALERT = 0x06
MSG_TYPE_RANGE_REPORT = 0x07
MSG_TYPE_FALL_ALERT = 0x08
MSG_TYPE_SNORE_STATUS = 0x09
MSG_TYPE_SLEEP_STAGE = 0x0A

MSG_TYPE_CMD_SET_THRESH = 0x80
MSG_TYPE_CMD_START = 0x81
MSG_TYPE_CMD_STOP = 0x82
MSG_TYPE_CMD_RESET = 0x83
MSG_TYPE_CMD_SET_APNEA = 0x84
MSG_TYPE_CMD_SET_RANGE_INTERVAL = 0x85
MSG_TYPE_CMD_FALL_ACK = 0x86

SLEEP_STAGE_NAMES = {
    0: "WAKE",
    1: "N1",
    2: "N2",
    3: "N3",
    4: "REM",
    5: "UNKNOWN",
}

SLEEP_STAGE_ICONS = {
    0: "☀",    # Wake
    1: "🌙",   # N1
    2: "🌜",   # N2
    3: "🌑",   # N3 (Deep)
    4: "💭",   # REM
    5: "?",    # Unknown
}

SNORE_STATE_NAMES = {
    0: "NONE",
    1: "SUSPECT",
    2: "SNORING",
    3: "SUBSIDING",
}

SNORE_LEVEL_NAMES = {
    0: "---",
    1: "LIGHT",
    2: "MODERATE",
    3: "HEAVY",
}

FALL_STATE_NAMES = {
    0: "NORMAL",
    1: "FALLING",
    2: "FALLEN",
    3: "ALERT",
    4: "RECOVERY",
}

APNEA_STATE_NAMES = {
    0: "NORMAL",
    1: "SUSPECT",
    2: "APNEA",
    3: "RECOVERY",
}

APNEA_SEVERITY_NAMES = {
    0: "---",
    1: "MILD",
    2: "MODERATE",
    3: "SEVERE",
}

PRESENCE_STATE_NAMES = {
    0: "INIT",
    1: "ABSENT",
    2: "DETECTING",
    3: "PRESENT",
    4: "LEAVING",
}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ 0x1021
            else:
                crc <<= 1
            crc &= 0xFFFF
    return crc


def build_packet(msg_type: int, payload: bytes) -> bytes:
    header = struct.pack(">HBH", SYNC_WORD, msg_type, len(payload))
    data = header + payload
    crc = crc16_ccitt(data)
    return data + struct.pack(">H", crc)


def parse_presence_packet(payload: bytes) -> dict:
    if len(payload) < 14:
        return None
    frame_num, state, is_present, confidence, range_cm, macro_e, micro_e = \
        struct.unpack(">IBBHhHH", payload[:14])
    return {
        "frame": frame_num,
        "state": PRESENCE_STATE_NAMES.get(state, f"UNKNOWN({state})"),
        "present": bool(is_present),
        "confidence": confidence / 10.0,
        "range_cm": range_cm,
        "macro_energy": macro_e,
        "micro_energy": micro_e,
    }


def parse_vital_signs_packet(payload: bytes) -> dict:
    if len(payload) < 19:
        return None
    (frame_num, hr_bpm10, br_bpm10, hr_conf, br_conf,
     hr_wave, br_wave, target_cm, is_valid) = \
        struct.unpack(">IHHHHhhhB", payload[:19])
    return {
        "frame": frame_num,
        "heart_rate": hr_bpm10 / 10.0,
        "breath_rate": br_bpm10 / 10.0,
        "heart_conf": hr_conf / 10.0,
        "breath_conf": br_conf / 10.0,
        "heart_wave": hr_wave / 100.0,
        "breath_wave": br_wave / 100.0,
        "target_cm": target_cm,
        "valid": bool(is_valid),
    }


def parse_apnea_packet(payload: bytes) -> dict:
    if len(payload) < 20:
        return None
    (frame_num, state, severity, is_apnea, _reserved,
     no_breath_s10, breath_amp100, event_count, total_dur_s) = \
        struct.unpack(">IBBBBHHII", payload[:20])
    return {
        "frame": frame_num,
        "state": APNEA_STATE_NAMES.get(state, f"UNKNOWN({state})"),
        "severity": APNEA_SEVERITY_NAMES.get(severity, f"?({severity})"),
        "is_apnea": bool(is_apnea),
        "no_breath_sec": no_breath_s10 / 10.0,
        "breath_amp": breath_amp100 / 100.0,
        "event_count": event_count,
        "total_apnea_sec": total_dur_s,
    }


def parse_snore_packet(payload: bytes) -> dict:
    if len(payload) < 22:
        return None
    (frame_num, state, level, is_snoring, conf_pct,
     amp_cv100, asym100, kurt100, dur_s,
     event_count, total_s) = \
        struct.unpack(">IBBBBHHHH II", payload[:22])
    return {
        "frame": frame_num,
        "state": SNORE_STATE_NAMES.get(state, f"UNKNOWN({state})"),
        "level": SNORE_LEVEL_NAMES.get(level, f"?({level})"),
        "is_snoring": bool(is_snoring),
        "confidence": conf_pct,
        "amp_cv": amp_cv100 / 100.0,
        "asym_ratio": asym100 / 100.0,
        "kurtosis": kurt100 / 100.0,
        "duration_sec": dur_s,
        "event_count": event_count,
        "total_sec": total_s,
    }


def parse_sleep_stage_packet(payload: bytes) -> dict:
    # C UartSleepStagePacket_t #pragma pack(1): 38 bytes, MCU는 보통 리틀엔디안
    if len(payload) < 38:
        return None
    try:
        (frame_num, stage, conf_pct, mean_hr10, hrv100,
         mean_br10, br_reg100, br_amp1000, move_idx,
         total_sleep_sec, wake_ep, n1_ep, n2_ep, n3_ep, rem_ep,
         sleep_eff, epoch_num) = \
            struct.unpack("<IBBHHHHHIHHHHHHI", payload[:38])
    except struct.error:
        return None
    return {
        "frame": frame_num,
        "stage": SLEEP_STAGE_NAMES.get(stage, f"UNKNOWN({stage})"),
        "stage_icon": SLEEP_STAGE_ICONS.get(stage, "?"),
        "stage_id": stage,
        "confidence": conf_pct,
        "mean_hr": mean_hr10 / 10.0,
        "hrv": hrv100 / 100.0,
        "mean_br": mean_br10 / 10.0,
        "br_regularity": br_reg100 / 100.0,
        "br_amplitude": br_amp1000 / 1000.0,
        "movement": move_idx,
        "total_sleep_sec": total_sleep_sec,
        "wake_epochs": wake_ep,
        "n1_epochs": n1_ep,
        "n2_epochs": n2_ep,
        "n3_epochs": n3_ep,
        "rem_epochs": rem_ep,
        "sleep_efficiency": sleep_eff,
        "epoch": epoch_num,
    }


def parse_range_report_packet(payload: bytes) -> dict:
    if len(payload) < 12:
        return None
    frame_num, range_cm, vel_cmps, num_targets, energy = \
        struct.unpack(">IhhHH", payload[:12])
    return {
        "frame": frame_num,
        "range_cm": range_cm,
        "velocity_cmps": vel_cmps,
        "num_targets": num_targets,
        "energy": energy,
    }


def parse_fall_packet(payload: bytes) -> dict:
    if len(payload) < 20:
        return None
    (frame_num, state, is_fall, cur_range_cm, fall_vel_cmps,
     range_change_cm, post_energy, fall_dur_s10, event_count) = \
        struct.unpack(">IBBhhhHHI", payload[:20])
    return {
        "frame": frame_num,
        "state": FALL_STATE_NAMES.get(state, f"UNKNOWN({state})"),
        "is_fall": bool(is_fall),
        "range_cm": cur_range_cm,
        "fall_velocity_cmps": fall_vel_cmps,
        "range_change_cm": range_change_cm,
        "post_energy": post_energy,
        "fall_duration_sec": fall_dur_s10 / 10.0,
        "event_count": event_count,
    }


def parse_point_cloud(payload: bytes) -> dict:
    if len(payload) < 4:
        return None
    frame_num = struct.unpack(">I", payload[:4])[0]
    points = []
    idx = 4
    while idx + 8 <= len(payload):
        r_cm, vel_cmps, snr10, power = struct.unpack(">hhhH", payload[idx:idx+8])
        points.append({
            "range_m": r_cm / 100.0,
            "velocity_mps": vel_cmps / 100.0,
            "snr_db": snr10 / 10.0,
            "power": power,
        })
        idx += 8
    return {"frame": frame_num, "points": points}


class RadarMonitor:
    def __init__(self, port: str, baud: int, log_file: str = None):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.buf = bytearray()
        self.csv_writer = None
        self.csv_file = None

        if log_file:
            self.csv_file = open(log_file, "w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "timestamp", "type", "frame", "state", "present",
                "confidence_pct", "range_cm", "macro_energy", "micro_energy",
                "heart_rate", "breath_rate", "heart_conf", "breath_conf"
            ])

    def close(self):
        self.ser.close()
        if self.csv_file:
            self.csv_file.close()

    def send_command(self, msg_type: int, payload: bytes = b""):
        pkt = build_packet(msg_type, payload)
        self.ser.write(pkt)

    def set_thresholds(self, macro_thresh: float, micro_thresh: float):
        payload = struct.pack("<ff", macro_thresh, micro_thresh)
        self.send_command(MSG_TYPE_CMD_SET_THRESH, payload)
        print(f"[CMD] 임계값 설정: macro={macro_thresh}, micro={micro_thresh}")

    def start_sensor(self):
        self.send_command(MSG_TYPE_CMD_START)
        print("[CMD] 센서 시작")

    def stop_sensor(self):
        self.send_command(MSG_TYPE_CMD_STOP)
        print("[CMD] 센서 중지")

    def set_range_interval(self, interval_ms: int):
        payload = struct.pack("<I", interval_ms)
        self.send_command(MSG_TYPE_CMD_SET_RANGE_INTERVAL, payload)
        print(f"[CMD] 거리 전송 주기 설정: {interval_ms}ms")

    def acknowledge_fall(self):
        self.send_command(MSG_TYPE_CMD_FALL_ACK)
        print("[CMD] 낙상 경보 해제")

    def set_apnea_timeout(self, timeout_sec: int):
        payload = struct.pack("<I", timeout_sec)
        self.send_command(MSG_TYPE_CMD_SET_APNEA, payload)
        print(f"[CMD] 무호흡 판정 시간 설정: {timeout_sec}초")

    def _read_packet(self):
        data = self.ser.read(1024)
        if data:
            self.buf.extend(data)

        while len(self.buf) >= HEADER_SIZE + CRC_SIZE:
            sync_pos = -1
            for i in range(len(self.buf) - 1):
                if self.buf[i] == 0xAA and self.buf[i+1] == 0x55:
                    sync_pos = i
                    break

            if sync_pos < 0:
                self.buf.clear()
                return None

            if sync_pos > 0:
                del self.buf[:sync_pos]

            if len(self.buf) < HEADER_SIZE:
                return None

            msg_type = self.buf[2]
            payload_len = (self.buf[3] << 8) | self.buf[4]
            total_len = HEADER_SIZE + payload_len + CRC_SIZE

            if len(self.buf) < total_len:
                return None

            pkt = bytes(self.buf[:total_len])
            rx_crc = (pkt[-2] << 8) | pkt[-1]
            calc_crc = crc16_ccitt(pkt[:-2])

            del self.buf[:total_len]

            if rx_crc != calc_crc:
                print("[WARN] CRC 오류, 패킷 폐기")
                continue

            payload = pkt[HEADER_SIZE:HEADER_SIZE + payload_len]
            return msg_type, payload

        return None

    def run(self):
        print("=" * 70)
        print("  AWR6843AOP 60GHz 레이더 모니터")
        print("  [존재 감지 + 거리 + 낙상 + 생체 신호 + 무호흡 + 코골이 + 수면 단계]")
        print(f"  포트: {self.ser.port}  보레이트: {self.ser.baudrate}")
        print("  종료: Ctrl+C")
        print("=" * 70)

        try:
            while True:
                result = self._read_packet()
                if result is None:
                    continue

                msg_type, payload = result
                ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]

                if msg_type == MSG_TYPE_PRESENCE_STATUS:
                    info = parse_presence_packet(payload)
                    if info:
                        icon = "●" if info["present"] else "○"
                        print(f"[{ts}] {icon} Frame:{info['frame']:>6d} "
                              f"상태:{info['state']:<10s} "
                              f"신뢰도:{info['confidence']:5.1f}% "
                              f"거리:{info['range_cm']:>4d}cm "
                              f"macro:{info['macro_energy']:>5d} "
                              f"micro:{info['micro_energy']:>5d}")

                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "PRESENCE", info["frame"], info["state"],
                                info["present"], info["confidence"],
                                info["range_cm"], info["macro_energy"],
                                info["micro_energy"], "", "", "", ""
                            ])

                elif msg_type == MSG_TYPE_VITAL_SIGNS:
                    vs = parse_vital_signs_packet(payload)
                    if vs and vs["valid"]:
                        print(f"[{ts}] ♥ Frame:{vs['frame']:>6d} "
                              f"심박:{vs['heart_rate']:5.1f}bpm "
                              f"({vs['heart_conf']:4.1f}%) "
                              f"호흡:{vs['breath_rate']:5.1f}bpm "
                              f"({vs['breath_conf']:4.1f}%) "
                              f"거리:{vs['target_cm']:>4d}cm")

                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "VITAL", vs["frame"], "", "",
                                "", vs["target_cm"], "", "",
                                vs["heart_rate"], vs["breath_rate"],
                                vs["heart_conf"], vs["breath_conf"]
                            ])

                elif msg_type == MSG_TYPE_RANGE_REPORT:
                    rr = parse_range_report_packet(payload)
                    if rr:
                        print(f"[{ts}] -> Frame:{rr['frame']:>6d} "
                              f"거리:{rr['range_cm']:>4d}cm "
                              f"속도:{rr['velocity_cmps']:>5d}cm/s "
                              f"대상:{rr['num_targets']}개 "
                              f"에너지:{rr['energy']:>5d}")

                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "RANGE", rr["frame"], "", "",
                                "", rr["range_cm"], rr["energy"], "",
                                "", "", "", ""
                            ])

                elif msg_type == MSG_TYPE_FALL_ALERT:
                    fa = parse_fall_packet(payload)
                    if fa:
                        if fa["is_fall"]:
                            print(f"\n[{ts}] !! FALL DETECTED !! "
                                  f"Frame:{fa['frame']:>6d} "
                                  f"상태:{fa['state']:<10s} "
                                  f"거리:{fa['range_cm']}cm "
                                  f"낙하속도:{fa['fall_velocity_cmps']}cm/s "
                                  f"거리변화:{fa['range_change_cm']}cm "
                                  f"지속:{fa['fall_duration_sec']:.1f}초 "
                                  f"누적:{fa['event_count']}회\n")
                        elif fa["state"] == "NORMAL":
                            print(f"[{ts}] >> 낙상 복귀 확인 "
                                  f"Frame:{fa['frame']:>6d} "
                                  f"누적:{fa['event_count']}회")

                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "FALL", fa["frame"],
                                fa["state"], fa["is_fall"],
                                "", fa["range_cm"], fa["post_energy"], "",
                                "", "", fa["fall_duration_sec"], ""
                            ])

                elif msg_type == MSG_TYPE_SNORE_STATUS:
                    sn = parse_snore_packet(payload)
                    if sn and sn["is_snoring"]:
                        lv = sn["level"]
                        print(f"[{ts}] Zzz Frame:{sn['frame']:>6d} "
                              f"코골이:{sn['state']:<10s} "
                              f"강도:{lv:<10s} "
                              f"신뢰도:{sn['confidence']:>3d}% "
                              f"CV:{sn['amp_cv']:.2f} "
                              f"비대칭:{sn['asym_ratio']:.2f} "
                              f"첨도:{sn['kurtosis']:.1f} "
                              f"지속:{sn['duration_sec']}초 "
                              f"누적:{sn['event_count']}회")

                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "SNORE", sn["frame"],
                                sn["state"], sn["is_snoring"],
                                sn["confidence"], "", "", "",
                                "", "", sn["duration_sec"],
                                sn["level"]
                            ])

                elif msg_type == MSG_TYPE_APNEA_ALERT:
                    ap = parse_apnea_packet(payload)
                    if ap:
                        if ap["is_apnea"]:
                            sev = ap["severity"]
                            print(f"\n[{ts}] !! APNEA ALERT !! "
                                  f"Frame:{ap['frame']:>6d} "
                                  f"상태:{ap['state']:<10s} "
                                  f"심각도:{sev:<10s} "
                                  f"미감지:{ap['no_breath_sec']:5.1f}초 "
                                  f"누적:{ap['event_count']}회 "
                                  f"총:{ap['total_apnea_sec']}초\n")
                        elif ap["state"] == "RECOVERY" or ap["state"] == "NORMAL":
                            print(f"[{ts}] >> 호흡 복귀 "
                                  f"Frame:{ap['frame']:>6d} "
                                  f"무호흡 지속:{ap['no_breath_sec']:5.1f}초 "
                                  f"누적:{ap['event_count']}회")

                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "APNEA", ap["frame"],
                                ap["state"], ap["is_apnea"],
                                "", "", "", "",
                                "", "", ap["no_breath_sec"],
                                ap["severity"]
                            ])

                elif msg_type == MSG_TYPE_SLEEP_STAGE:
                    sl = parse_sleep_stage_packet(payload)
                    if sl:
                        try:
                            icon = sl.get("stage_icon") or "?"
                            epoch = sl.get("epoch", 0)
                            stage_name = sl.get("stage", "?")
                            conf = sl.get("confidence", 0)
                            mean_hr = sl.get("mean_hr") or 0.0
                            hrv = sl.get("hrv") or 0.0
                            mean_br = sl.get("mean_br") or 0.0
                            br_reg = sl.get("br_regularity") or 0.0
                            move = sl.get("movement", 0)
                            total_sec = sl.get("total_sleep_sec", 0)
                            eff = sl.get("sleep_efficiency", 0)
                            mins = total_sec // 60
                            secs = total_sec % 60
                            w, n1, n2, n3, r = (
                                sl.get("wake_epochs", 0),
                                sl.get("n1_epochs", 0),
                                sl.get("n2_epochs", 0),
                                sl.get("n3_epochs", 0),
                                sl.get("rem_epochs", 0),
                            )
                            print(
                                f"[{ts}] {icon} Epoch:{epoch:>4d} "
                                f"수면단계:{stage_name:<7s} 신뢰도:{conf:>3d}% "
                                f"HR:{mean_hr:5.1f} HRV:{hrv:.2f} BR:{mean_br:5.1f} "
                                f"규칙성:{br_reg:.2f} 움직임:{move:>5d} "
                                f"수면:{mins:02d}:{secs:02d} 효율:{eff}% "
                                f"[W:{w}/N1:{n1}/N2:{n2}/N3:{n3}/R:{r}]"
                            )
                        except (TypeError, ValueError, KeyError) as e:
                            print(f"[{ts}] [SLEEP] 파싱/출력 오류: {e} | raw stage_id={sl.get('stage_id')}")
                        if self.csv_writer:
                            self.csv_writer.writerow([
                                ts, "SLEEP", sl.get("frame", 0),
                                sl.get("stage", ""), "", sl.get("confidence", 0),
                                "", sl.get("movement", 0), "",
                                sl.get("mean_hr", 0), sl.get("mean_br", 0),
                                sl.get("hrv", 0), sl.get("br_regularity", 0)
                            ])

                elif msg_type == MSG_TYPE_POINT_CLOUD:
                    pc = parse_point_cloud(payload)
                    if pc:
                        print(f"[{ts}] 포인트 클라우드: {len(pc['points'])} points")
                        for p in pc["points"][:5]:
                            print(f"         R:{p['range_m']:.2f}m "
                                  f"V:{p['velocity_mps']:.2f}m/s "
                                  f"SNR:{p['snr_db']:.1f}dB")

        except KeyboardInterrupt:
            print("\n모니터링 종료.")
        finally:
            self.close()


def main():
    parser = argparse.ArgumentParser(description="AWR6843AOP 레이더 모니터")
    parser.add_argument("--port", required=True, help="시리얼 포트 (예: COM3)")
    parser.add_argument("--baud", type=int, default=921600, help="보레이트 (기본: 921600)")
    parser.add_argument("--log", default=None, help="CSV 로그 파일 경로")
    args = parser.parse_args()

    monitor = RadarMonitor(args.port, args.baud, args.log)
    monitor.run()


if __name__ == "__main__":
    main()
