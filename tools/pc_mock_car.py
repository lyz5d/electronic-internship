"""
PC 端模拟小车测试台（插着从机蓝牙 YSU_CAR / COM3，与真实手柄无线联调全功能！）
用法：
  E:\\EE_Practice\\.venv\\Scripts\\python.exe Projects\\12_remote_controller\\pc_mock_car.py

键盘交互快捷键（测试手柄 OLED 监视显示 & 报警联动 & 模式同步）：
  0 : 平路正常状态 (Pitch=+0.5, Roll=-0.2, Dist=85cm, SAFE)
  1 : 模拟【情况1 过桥直行俯仰角超限】 (Pitch=+24.5, ALARM=PITCH)
  2 : 模拟【情况2 单边桥翻滚角超限】   (Roll=+22.0,  ALARM=ROLL)
  3 : 模拟【前方障碍物过近停车掉头】   (Dist=12cm,   ALARM=OBST)
  4 : 模拟【前方 25cm 物体移动跟随】   (Dist=25cm,   SAFE/FOLW)
  p : 模拟【手机蓝牙发指令切到 PHONE 模式】验证手柄同步互斥
  j : 模拟【手机蓝牙切回 JOY 模式】
  q : 退出
"""

import argparse
import msvcrt
import sys
import time
import serial


def mix_wheels(thr, steer):
    """计算左右轮模拟 PWM 占空比 (0..100%) 与动作文字"""
    if thr == 0 and abs(steer) < 10:
        return 0, 0, "停止 STOP"
    if thr == 0:
        # 原地转向
        mag = max(35, abs(steer))
        if steer < 0:
            return 0, mag, "原地左转 LEFT"
        return mag, 0, "原地右转 RIGHT"
    # 行进间平滑差速
    s = steer / 100.0
    if s < 0:
        l_pwm = int(thr * (1.0 - 0.85 * abs(s)))
        r_pwm = thr
        act = "左转前进" if abs(s) > 0.2 else "前进 FWD"
    elif s > 0:
        l_pwm = thr
        r_pwm = int(thr * (1.0 - 0.85 * s))
        act = "右转前进" if s > 0.2 else "前进 FWD"
    else:
        l_pwm = r_pwm = thr
        act = "直行前进 FWD"
    return max(0, l_pwm), max(0, r_pwm), act


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM3", help="从机蓝牙 YSU_CAR 所在串口（默认 COM3）")
    ap.add_argument("--baud", type=int, default=9600)
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.02)
    time.sleep(0.5)
    ser.reset_input_buffer()

    # 确保从机处于广播态，随时接受手柄和手机双连
    ser.write(b"AT+ADV=1")
    time.sleep(0.25)
    ser.read_all()

    print("=" * 68)
    print(f"  🚗 PC 模拟小车测试台已启动 (监听 {args.port} / YSU_CAR 14260000026E)")
    print("  快捷键: [0]平路正常 [1]过桥俯仰报警 [2]单边桥翻滚报警 [3]障碍掉头报警")
    print("          [4]25cm物体 [p]模拟手机切PHONE [j]切回JOY [q]退出")
    print("=" * 68)

    handles = set()
    ctrl_handle = None
    buf = b""

    # 虚拟小车状态
    car = {
        "mode": "J",
        "thr": 0,
        "str": 0,
        "gear": 2,
        "flw": 0,
        "pitch": 0.5,
        "roll": -0.2,
        "dist": 85,
        "alarm": "SAFE",
    }

    last_tel = 0.0
    last_stat = 0.0
    pkt_count = 0

    try:
        while True:
            now = time.time()

            # 1. 处理键盘场景切换
            if msvcrt.kbhit():
                ch = msvcrt.getwch().lower()
                if ch == "q":
                    break
                elif ch == "0":
                    car.update(pitch=0.5, roll=-0.2, dist=85, alarm="SAFE")
                    print("\n[场景] 0 -> 恢复平路正常 SAFE (P=+0.5, R=-0.2, D=85cm)")
                elif ch == "1":
                    car.update(pitch=24.5, roll=-0.4, dist=75, alarm="PITCH")
                    print("\n[场景] 1 -> 过桥直行俯仰超限 !PITCH (P=+24.5°)")
                elif ch == "2":
                    car.update(pitch=3.2, roll=22.0, dist=68, alarm="ROLL")
                    print("\n[场景] 2 -> 单边桥翻滚超限 !ROLL (R=+22.0°)")
                elif ch == "3":
                    car.update(pitch=0.3, roll=0.1, dist=12, alarm="OBST")
                    print("\n[场景] 3 -> 前方障碍物 12cm 停车掉头 !OBST")
                elif ch == "4":
                    car.update(pitch=0.4, roll=0.0, dist=25, alarm="SAFE")
                    print("\n[场景] 4 -> 前方 25cm 物体移动（可测跟随）")
                elif ch in ("p", "j"):
                    nm = "P" if ch == "p" else "J"
                    car["mode"] = nm
                    print(f"\n[场景] 模拟手机侧下发模式同步 -> M:{nm}")
                    for h in list(handles):
                        msg = f"M:{nm}"
                        ser.write(f"AT+SEND={h},{len(msg)},{msg}".encode())
                        time.sleep(0.05)

            # 2. 接收蓝牙数据与连接事件
            n = ser.in_waiting
            if n:
                buf += ser.read(n)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.strip().decode("utf-8", "ignore")
                if not s:
                    continue
                if s.startswith("IM_CONN:"):
                    h = s.split(":", 1)[1].strip()[:4]
                    handles.add(h)
                    print(f"\n[BT] 新设备接入 handle={h} (当前在线: {sorted(handles)})，保持广播 AT+ADV=1")
                    ser.write(b"AT+ADV=1")
                elif s.startswith("IM_DISC:"):
                    h = s.split(":", 1)[1].strip()[:4]
                    handles.discard(h)
                    if ctrl_handle == h:
                        ctrl_handle = None
                    print(f"\n[BT] 设备断开 handle={h} (剩余在线: {sorted(handles)})，重启广播 AT+ADV=1")
                    ser.write(b"AT+ADV=1")
                elif s.startswith("DATA:"):
                    parts = s.split(",", 2)
                    if len(parts) == 3:
                        h = parts[0].split(":", 1)[1].strip()[:4]
                        payload = parts[2].strip()
                        handles.add(h)
                        if payload.startswith("H:"):
                            ctrl_handle = h
                            pkt_count += 1
                            if payload.startswith("H:C,"):
                                f = payload[4:].split(",")
                                if len(f) >= 5:
                                    m, t, st_v, g, flw = f[0], int(f[1]), int(f[2]), int(f[3]), int(f[4])
                                    car["mode"] = m
                                    car["gear"] = g
                                    car["flw"] = flw
                                    if m in ("J", "I"):
                                        car["thr"] = t
                                        car["str"] = st_v
                                    else:
                                        car["thr"] = 0
                                        car["str"] = 0
                            elif payload.startswith("H:M,"):
                                car["mode"] = payload[4:5]
                                print(f"\n[手柄事件] 模式切换 -> {car['mode']}")
                            elif payload == "H:E":
                                car["thr"] = 0
                                car["str"] = 0
                                print("\n[手柄事件] ⚠️ 收到一键急停 / 鸣笛 H:E！")
                        else:
                            print(f"\n[通道 {h} 手机/外部消息] {payload!r}")

            # 3. 定时向手柄回传小车遥测 (4 Hz)
            if handles and now - last_tel >= 0.25:
                last_tel = now
                l_pwm, r_pwm, _ = mix_wheels(car["thr"], car["str"])
                spd = (l_pwm + r_pwm) // 2
                tel = f"T:{car['mode']},{car['pitch']:+.1f},{car['roll']:+.1f},{spd},{car['dist']},{car['alarm']},{car['flw']}"
                for h in list(handles):
                    ser.write(f"AT+SEND={h},{len(tel)},{tel}".encode())

            # 4. 终端实时刷新驾驶台 (3 Hz)
            if now - last_stat >= 0.33:
                last_stat = now
                l_pwm, r_pwm, act = mix_wheels(car["thr"], car["str"])
                m_map = {"J": "JOY摇杆", "I": "IMU体感", "P": "PHONE手机"}
                line_out = (
                    f"\r[RX#{pkt_count:04d}] 模式:{m_map.get(car['mode'], car['mode'])} "
                    f"| G{car['gear']} 油门:{car['thr']:3d}% 转向:{car['str']:+4d}% "
                    f"| 左轮:{l_pwm:3d}% 右轮:{r_pwm:3d}% ({act}) "
                    f"| 跟随:{car['flw']} 车态:P{car['pitch']:+.1f}/R{car['roll']:+.1f}/{car['dist']}cm/{car['alarm']}   "
                )
                sys.stdout.write(line_out)
                sys.stdout.flush()

            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        print("\n[EXIT] 模拟小车测试台已关闭。")
        ser.close()


if __name__ == "__main__":
    main()
