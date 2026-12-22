import machine, math, time

class accel:
    def __init__(self, i2c, addr=0x68):
        self.iic = i2c
        self.addr = addr
        self.iic.writeto(addr, bytearray([107, 0]))

        # 互补滤波核心参数
        self.angle_pitch = 0.0  # 俯仰
        self.angle_roll = 0.0   # 滚转
        self.last_time = time.ticks_ms()

    def bytes_toint(self, firstbyte, secondbyte):
        if not firstbyte & 0x80:
            return firstbyte << 8 | secondbyte
        return -(((firstbyte ^ 255) << 8) | (secondbyte ^ 255) + 1)

    # ======================
    # 互补滤波角度计算（高精度）
    # ======================
    def get_angle(self):
        raw = self.iic.readfrom_mem(self.addr, 0x3B, 14)

        # 1. 读取加速度 → 转换 g
        ax = self.bytes_toint(raw[0], raw[1]) / 16384.0#16384约等于1g
        ay = self.bytes_toint(raw[2], raw[3]) / 16384.0
        az = self.bytes_toint(raw[4], raw[5]) / 16384.0

        # 2. 读取陀螺仪 → 转换 °/s
        gx = self.bytes_toint(raw[8], raw[9]) / 131.0
        gy = self.bytes_toint(raw[10], raw[11]) / 131.0
        gz = self.bytes_toint(raw[12], raw[13]) / 131.0

        # 3. 温度
        temp = self.bytes_toint(raw[6], raw[7]) / 340.0 + 36.53

        # 4. 加速度计算倾角（参考值，不稳）
        pitch_acc = math.atan2(ay, math.sqrt(ax*ax + az*az)) * 57.2958
        roll_acc = math.atan2(-ax, az) * 57.2958

        # 5. 时间差（滤波必须）
        now = time.ticks_ms()
        dt = (now - self.last_time) / 1000.0
        self.last_time = now

        # 6. ✅ 互补滤波（核心！加速度+陀螺仪融合）
        self.angle_pitch = 0.96 * (self.angle_pitch + gy * dt) + 0.04 * pitch_acc
        self.angle_roll = 0.96 * (self.angle_roll + gx * dt) + 0.04 * roll_acc

        return self.angle_pitch, self.angle_roll, gx, gy, gz, temp
