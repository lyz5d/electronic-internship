import json
import sys
import time
import serial
import serial.tools.list_ports


def emit(obj):
    sys.stdout.write(json.dumps(obj, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def find_pyboard_port():
    for p in serial.tools.list_ports.comports():
        hwid = (p.hwid or "").upper()
        if "F055" in hwid or "PYBOARD" in (p.description or "").upper():
            return p.device
    return None


def main():
    last_status = None
    chip_name = "MPU-6500"
    while True:
        port = find_pyboard_port()
        if not port:
            if last_status != "waiting":
                emit({"_status": "waiting", "msg": "等待 STM32 主控板 (VID F055) 插入 USB..."})
                last_status = "waiting"
            time.sleep(0.6)
            continue

        try:
            with serial.Serial(port, 115200, timeout=0.1) as ser:
                ser.reset_input_buffer()
                emit({"_status": "connected", "port": port})
                last_status = "connected"
                buf = b""
                while True:
                    # 一次性读光当前串口缓冲，绝不积压旧帧造成卡顿
                    n = ser.in_waiting
                    chunk = ser.read(n if n > 0 else 1)
                    if not chunk:
                        continue
                    buf += chunk
                    if b"\n" not in buf:
                        continue
                    lines = buf.split(b"\n")
                    buf = lines[-1]
                    # 只处理最近最多 3 条，丢弃积压的陈旧帧保证实时跟手
                    recent = lines[:-1][-3:]
                    for raw in recent:
                        line = raw.decode("utf-8", errors="ignore").strip()
                        if not line:
                            continue
                        if line.startswith("I,"):
                            parts = line.split(",")
                            if len(parts) >= 2:
                                chip_name = parts[1]
                        elif line.startswith("E,"):
                            emit({"err": line[2:], "_port": port})
                        elif line.startswith("R,"):
                            parts = line.split(",")
                            if len(parts) == 10:
                                try:
                                    emit({
                                        "chip": chip_name,
                                        "ax": float(parts[1]),
                                        "ay": float(parts[2]),
                                        "az": float(parts[3]),
                                        "gx": float(parts[4]),
                                        "gy": float(parts[5]),
                                        "gz": float(parts[6]),
                                        "t": float(parts[7]),
                                        "dt": float(parts[8]),
                                        "rst": int(parts[9]),
                                        "_port": port,
                                    })
                                except ValueError:
                                    pass
        except Exception as e:
            msg = str(e)
            if last_status != msg:
                emit({"_status": "error", "port": port, "msg": msg})
                last_status = msg
            time.sleep(0.8)


if __name__ == "__main__":
    main()
