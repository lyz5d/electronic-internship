"""
汇承（HC 系列）蓝牙模块 PC 端 AT 探针与调试工具（通过 HC-T USB 转串口 CH340）
用法：
  .venv\\Scripts\\python.exe Projects\\11_bluetooth_playground\\bt_at_tool.py
"""

import argparse
import sys
import time
import serial
import serial.tools.list_ports as lp


def find_ch340_port():
    for p in lp.comports():
        desc = (p.description or "").upper()
        hwid = (p.hwid or "").upper()
        if "CH340" in desc or "1A86:7523" in hwid:
            return p.device
    return None


def send_cmd(ser, cmd_bytes, wait=0.25):
    ser.reset_input_buffer()
    ser.write(cmd_bytes)
    time.sleep(wait)
    return ser.read_all()


def probe_module(port):
    print(f"[BT] 正在探测 {port} ...")
    for baud in (9600, 115200, 38400, 57600, 19200, 4800):
        with serial.Serial(port, baud, timeout=0.35) as ser:
            time.sleep(0.65)  # 等待 HC-T 上电输出 IM_READY
            boot = ser.read_all()
            if boot:
                print(f"[启动] @{baud} -> {boot!r}")
            for cmd in (b"AT+VERSION?", b"AT", b"AT\r\n"):
                resp = send_cmd(ser, cmd, wait=0.25)
                if resp:
                    print(f"[命中] 波特率={baud}, 指令={cmd!r} -> {resp!r}")
                    suffix = b"\r\n" if cmd.endswith(b"\r\n") else b""
                    # 只读查询指令（不带 \r\n，绝不误修改配置）
                    base_cmds = [
                        "AT+VERSION?",
                        "AT+NAME?",
                        "AT+ADDR?",
                        "AT+BAUD?",
                        "AT+BTMODE?",
                        "AT+LED?",
                        "AT+AINT?",
                    ]
                    for c in base_cmds:
                        r = send_cmd(ser, c.encode("ascii") + suffix, wait=0.22)
                        if r:
                            txt = r.decode("utf-8", "replace").strip().replace("\r\n", " | ")
                            print(f"  {c:<12s} => {txt}")
                    return baud, suffix
    print("[结果] 常用波特率均未收到 AT 回包。")
    print("  常见排查：")
    print("  1. 蓝牙模块是否插在 HC-T 靠芯片的内排（正面丝印 3.3V/GND/TXD/RXD/KEY/STA）？")
    print("  2. 模块上的指示灯是否亮起/闪烁？")
    print("  3. 若蓝牙已与手机/电脑配对连上，处于透传态时不响应 AT，需断开或按住红键进 AT。")
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=None)
    ap.add_argument("--cmd", default=None, help="发送单条自定义 AT 指令")
    ap.add_argument("--crlf", action="store_true", help="指令末尾附加 \\r\\n")
    args = ap.parse_args()

    port = args.port or find_ch340_port()
    if not port:
        print("未检测到 CH340 (HC-T) 串口！当前串口列表：")
        for p in lp.comports():
            print(" ", p.device, p.description)
        sys.exit(1)

    if args.cmd:
        baud = args.baud or 9600
        with serial.Serial(port, baud, timeout=0.5) as ser:
            suffix = b"\r\n" if args.crlf else b""
            r = send_cmd(ser, args.cmd.encode("ascii") + suffix, wait=0.35)
            print(f"[{port}@{baud}] {args.cmd} => {r.decode('utf-8', 'replace').strip()!r}")
    else:
        probe_module(port)


if __name__ == "__main__":
    main()
