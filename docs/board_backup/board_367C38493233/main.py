# ============================================================
# 小车端代码 (包含 180 度避障掉头)
# ============================================================
from machine import UART, Pin, PWM, time_pulse_us
import time

# ================= 1. 硬件初始化 =================
left_motor1  = PWM(Pin('A1'), freq=1000, duty_u16=0)
left_motor2  = PWM(Pin('A5'), freq=1000, duty_u16=0)
right_motor1 = PWM(Pin('A6'), freq=1000, duty_u16=0)
right_motor2 = PWM(Pin('A7'), freq=1000, duty_u16=0)

trig = Pin('B0', Pin.OUT)
echo = Pin('B1', Pin.IN)
buzzer = Pin('A0', Pin.OUT, value=1)

u2 = UART(2, 9600)

# ================= 2. 参数配置 =================
TURN_TIME_MS = 2000

# ================= 3. 工具函数 =================
def set_motor_duty(motor, duty_float):
    duty_float = max(0.0, min(duty_float, 1.0))
    motor.duty_u16(int(duty_float * 65535))

def get_distance():
    trig.value(0); time.sleep_us(2)
    trig.value(1); time.sleep_us(10); trig.value(0)
    try:
        pulse_time = time_pulse_us(echo, 1, 30000)
    except OSError:
        return -1
    if pulse_time < 0: return -1
    return (pulse_time * 0.034) / 2

print("从机已就绪...")
buzzer.value(1)

buf = ""
last_measure_time = time.ticks_ms()
current_distance = 999

# 掉头状态变量
is_turning = False
turn_start_time = 0

# ================= 4. 主循环 =================
while True:
    # --- A. 测距 ---
    if time.ticks_diff(time.ticks_ms(), last_measure_time) > 50:
        current_distance = get_distance()
        last_measure_time = time.ticks_ms()
        if not is_turning:
            buzzer.value(0 if (current_distance != -1 and current_distance <= 30) else 1)

    # --- B. 接收并解析数据 ---
    if u2.any():
        try:
            buf += u2.read().decode('utf-8', 'ignore')
        except Exception:
            pass

        while '\n' in buf:
            line, buf = buf.split('\n', 1)
            line = line.strip().replace('\r', '')
            if not line: continue

            if 'TWO:' in line:
                content = line.split('TWO:', 1)[1]

                # 检查是不是手机发来的强制掉头指令
                if content == 'U':
                    if not is_turning:
                        is_turning = True
                        turn_start_time = time.ticks_ms()
                        print("收到手机指令 -> 强制掉头")
                    continue

                # 解析左右轮速度
                parts = [p.strip() for p in content.split(',') if p.strip() != '']
                try:
                    if len(parts) >= 2:
                        left_duty  = float(parts[-2]) / 1000.0
                        right_duty = float(parts[-1]) / 1000.0

                        # 避障触发
                        if not is_turning and current_distance != -1 and current_distance <= 30 and (left_duty > 0 or right_duty > 0):
                            is_turning = True
                            turn_start_time = time.ticks_ms()
                            print("⚠️ 避障触发 -> 掉头")

                        # 如果没有在掉头，执行电机
                        if not is_turning:
                            set_motor_duty(left_motor1,  left_duty)
                            set_motor_duty(left_motor2,  left_duty)
                            set_motor_duty(right_motor1, right_duty)
                            set_motor_duty(right_motor2, right_duty)
                except Exception:
                    pass

    # --- C. 强制掉头执行 ---
    if is_turning:
        buzzer.value(0)
        # 差速打转（左转右停）
        set_motor_duty(left_motor1,  0.6)
        set_motor_duty(left_motor2,  0.6)
        set_motor_duty(right_motor1, 0.0)
        set_motor_duty(right_motor2, 0.0)

        if time.ticks_diff(time.ticks_ms(), turn_start_time) > TURN_TIME_MS:
            is_turning = False
            buzzer.value(1)
            # 刹车
            set_motor_duty(left_motor1, 0); set_motor_duty(left_motor2, 0)
            set_motor_duty(right_motor1, 0); set_motor_duty(right_motor2, 0)
            print("✅ 掉头完成")
            time.sleep_ms(100)

    time.sleep_ms(10)