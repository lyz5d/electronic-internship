# 智能小车 V3.7 双端通信诊断无电机联调版（仅模拟电机输出）
# 配套V3.7手柄（协议保持V3.4兼容）；禁止将此测试版作为正式电机程序使用。
# 两端共用协议（已内嵌在各自的 main.py，无需另传库）
import time
from machine import UART

def elapsed(now, old):
    return time.ticks_diff(now, old)

def clamp(x, lo, hi):
    return max(lo, min(hi, x))

def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc

def frame(kind, *values):
    body = kind + ',' + ','.join(str(v) for v in values)
    return body + '*%02X' % crc8(body.encode())

def parse_frame(msg, kind, count):
    try:
        body, check = msg.split('*')
        if len(check) != 2 or crc8(body.encode()) != int(check, 16):
            return None
        fields = body.split(',')
        if fields[0] != kind or len(fields) != count + 1:
            return None
        return tuple(int(v) for v in fields[1:])
    except (ValueError, TypeError):
        return None

# HC-03: 按实测 DATA:0000,001,1\r\n 解析；发送内容用 ASCII 字符串。
# 连接指令和发送指令结束符需在本机固件验证；默认沿用串口助手显示的格式。
AT_END = b''
SEND_END = b''

class Link:
    def __init__(self):
        self.uart = UART(2, 9600)
        try:
            self.uart.init(9600, bits=8, parity=None, stop=1, rxbuf=512)
        except (TypeError, ValueError):
            self.uart.init(9600, bits=8, parity=None, stop=1)
        self.buf = b''
        self.channels = set()
        self.last_tx = time.ticks_ms()
        self.last_error_log = time.ticks_add(self.last_tx,-1000)
        self.error_count = 0
        self.error_last = ""
        # Diagnostics: UART writes are local, not an acknowledgement by peer.
        self.tx_try = self.tx_ok = self.tx_fail = 0
        self.rx_bytes = self.rx_data = self.rx_bad = self.rx_overflow = 0
        self.ble_errors = 0

    def connect(self, address):
        self.uart.write(('AT+CONNECT=0,' + address).encode() + AT_END)
        self.last_tx = time.ticks_ms()

    def send(self, ch, text):
        payload = text.encode()
        cmd = ('AT+SEND=%s,%d,' % (ch, len(payload))).encode() + payload + SEND_END
        self.tx_try += 1
        try:
            n = self.uart.write(cmd)
        except OSError:
            n = None
        self.last_tx = time.ticks_ms()
        if n == len(cmd):
            self.tx_ok += 1
            return True
        self.tx_fail += 1
        return False

    def poll(self):
        result = []
        if self.uart.any():
            chunk = self.uart.read()
            if chunk:
                self.rx_bytes += len(chunk)
                self.buf += chunk
        if len(self.buf) > 1024:
            self.rx_overflow += 1
            self.buf = b''
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            raw = raw.rstrip(b'\r')
            try:
                line = raw.decode()
            except Exception:
                self.rx_bad += 1
                continue
            if line.startswith('DATA:'):
                p = line[5:].split(',', 2)
                if len(p) == 3:
                    ch, n, msg = p
                    try:
                        if len(ch) == 4 and ch.isdigit() and int(n) == len(msg.encode()):
                            self.rx_data += 1
                            result.append(('data', ch, msg))
                        else:
                            self.rx_bad += 1
                    except ValueError:
                        self.rx_bad += 1
                else:
                    self.rx_bad += 1
            elif line.startswith('IM_CONN:') or line.startswith('IM_DISC:'):
                tag, ch = line.split(':', 1)
                ch = ch.strip()
                if len(ch) != 4 or not ch.isdigit():
                    continue
                print(line)
                if tag == 'IM_CONN':
                    self.channels.add(ch)
                    result.append(('conn', ch, ''))
                else:
                    self.channels.discard(ch)
                    result.append(('disc', ch, ''))
            elif line == 'IM_READY':
                print(line)
                self.channels.clear()
                result.append(('reset', '', ''))
            elif line.startswith('ERROR') or line.startswith('IM_CTO'):
                self.error_count += 1
                self.ble_errors += 1
                self.error_last = line
        now = time.ticks_ms()
        if self.error_count and elapsed(now,self.last_error_log)>=1000:
            # BLE错误仍累计计数，不再逐秒刷屏。
            self.error_count=0; self.last_error_log=now
        return result

class Button:
    def __init__(self, pin, active_low=True):
        from machine import Pin
        self.pin = Pin(pin, Pin.IN, Pin.PULL_UP if active_low else Pin.PULL_DOWN)
        self.active = 0 if active_low else 1
        self.raw = self.stable = self.pin.value() == self.active
        self.changed = self.down = time.ticks_ms()
        self.fired = self.stable

    def poll(self, now):
        raw = self.pin.value() == self.active
        if raw != self.raw:
            self.raw = raw
            self.changed = now
        if raw != self.stable and elapsed(now, self.changed) >= 25:
            self.stable = raw
            if raw:
                self.down = now
                self.fired = False
            elif not self.fired:
                return 'short'
        if self.stable and not self.fired and elapsed(now, self.down) >= 700:
            self.fired = True
            return 'long'
        return None

# 车载端：四轮差速、串口超声波、报警、避障/跟随安全仲裁
from machine import Pin, PWM
LINK_TIMEOUT=900  # 300ms发送周期；连续超时仍强制停车
SIM_DISTANCE_CM=None  # V4.3: 真实超声波；电机仍为模拟输出
BRAKE_START=10
BRAKE_STOP=50
TELEM_MS=300
PRINT_MS=1000  # 状态日志1Hz，不影响控制或遥测
# 测试时架空；确认左右对应和方向后才落地
MOTOR_SWAP=False
LEFT_INVERT=False
RIGHT_INVERT=False
LEFT_TRIM=100
RIGHT_TRIM=100
MOTOR_MAX=100  # 逻辑PWM上限；实车初次架空试验可临时改为40
TURN_PWM=45
FOLLOW_PWM=45
SONAR_TIMEOUT=120
SONAR_PERIOD=80
# 单个固定超声波不能辨别目标左右位置。默认丢目标停车，不盲目搜索。

class Drive:
    def __init__(self):
        # 无电机联调：四个驱动输入始终为低，不产生电机PWM。
        self.pins = [Pin(p, Pin.OUT, value=0) for p in ('A6','A7','B0','B1')]
        self.left=self.right=0
        self.last=time.ticks_ms()
        self.l_float=self.r_float=0.0
    def write(self,l,r):
        # 与正式车端相同的限幅，记录逻辑输出但不驱动引脚。
        self.left=int(clamp(l,0,MOTOR_MAX))
        self.right=int(clamp(r,0,MOTOR_MAX))
    def stop(self):
        self.write(0,0)
        self.l_float=self.r_float=0.0
        self.last=time.ticks_ms()
    def run(self,l,r,now):
        # 只缓启动，降低速度与安全停车立即执行
        step=max(1,min(20,elapsed(now,self.last))*0.30)
        self.last=now
        l=clamp(l*LEFT_TRIM/100,0,MOTOR_MAX)
        r=clamp(r*RIGHT_TRIM/100,0,MOTOR_MAX)
        self.l_float=min(l,self.l_float+step)
        self.r_float=min(r,self.r_float+step)
        self.write(self.l_float,self.r_float)

def mix(t,s):
    # 右转 s>0，左轮更快；左转反之。水平摇杆也允许单侧前转。
    base=max(t,abs(s))*MOTOR_MAX/100
    inner=t*(100-abs(s))*MOTOR_MAX/10000
    return (base,inner) if s>=0 else (inner,base)

class Sonar:
    def __init__(self):
        self.uart=UART(1,9600)
        self.uart.init(9600,bits=8,parity=None,stop=1)
        self.pending=False
        self.last=time.ticks_add(time.ticks_ms(),-SONAR_PERIOD)
        self.dist=None
        self.buf=b''
        self.status='WAIT'
        self.good=self.bad=self.timeout=0
        self.raw='--'
    def poll(self,now):
        try:
            return self._poll(now)
        except OSError:
            self.pending=False
            self.dist=None
            self.status='UART_ERR'
            self.bad+=1
            self.last=now
            return None
    def _poll(self,now):
        if self.pending:
            if self.uart.any(): self.buf+=self.uart.read() or b''
            if len(self.buf)>=2:
                # 此课堂模块的响应为两个字节，高字节在前，单位mm
                mm=self.buf[0]*256+self.buf[1]
                self.raw=''.join('%02X'%b for b in self.buf[:8])
                if len(self.buf)!=2:
                    self.dist=None; self.status='BAD_LEN'; self.bad+=1
                elif not 0<mm<=4000:
                    self.dist=None; self.status='RANGE'; self.bad+=1
                else:
                    self.dist=mm/10; self.status='OK'; self.good+=1
                self.pending=False
            elif elapsed(now,self.last)>=SONAR_TIMEOUT:
                self.raw=''.join('%02X'%b for b in self.buf[:8]) or '--'
                self.pending=False; self.dist=None
                self.status='TIMEOUT'; self.timeout+=1
        if not self.pending and elapsed(now,self.last)>=SONAR_PERIOD:
            if self.uart.any(): self.uart.read()
            self.buf=b''
            self.uart.write(b'\x55')
            self.pending=True; self.last=now
        return self.dist

class Safety:
    def __init__(self):
        self.mode=None
        self.armed=False
        self.phase=0
        self.since=0
        self.turn=1
        self.attempts=0
        self.following=False
        self.braking=False
        self.brake_left=self.brake_right=0
        self.brake_factor=0.0
    def reset(self):
        self.armed=False; self.phase=0; self.attempts=0; self.following=False
        self.braking=False; self.brake_left=self.brake_right=0; self.brake_factor=0.0
    def decide(self,cmd,d,valid,estop,now,actual_l=0,actual_r=0):
        # 状态码 0停车/等待，1驾驶，2避障，3失联/无效，4跟随，5急停
        m,t,s,en=cmd
        if estop or not valid or not en or d is None:
            self.reset()
            return 0,0,5 if estop else (3 if not valid or d is None else 0)
        if m!=self.mode:
            self.reset(); self.mode=m
        if not self.armed:
            if t==0 and s==0:
                self.armed=True
            return 0,0,0
        if m==3:
            if d<=30 or d>40: self.following=False
            elif d>=37: self.following=True
            elif d<=34: self.following=False
            return (FOLLOW_PWM,FOLLOW_PWM,4) if self.following else (0,0,4)
        # 负油门只代表制动，绝不产生倒车信号。
        # 进入制动时保存当前模拟PWM，逐步降低；制动松浅也不自动加速。
        if m in (0,1) and t<0:
            self.phase=0; self.attempts=0
            if not self.braking:
                self.braking=True
                self.brake_left,self.brake_right=actual_l,actual_r
                self.brake_factor=1.0
            if t<=-BRAKE_STOP or d<=30:
                self.brake_factor=0.0
            else:
                factor=clamp((BRAKE_STOP-abs(t))/(BRAKE_STOP-BRAKE_START),0,1)
                self.brake_factor=min(self.brake_factor,factor)
            l=min(actual_l,self.brake_left*self.brake_factor)
            r=min(actual_r,self.brake_right*self.brake_factor)
            return l,r,1 if l or r else 0
        self.braking=False
        # 不主动运动：手柄回中立即停，不因为附近有墙而起步
        if t==0 and s==0:
            self.phase=0; self.attempts=0
            return 0,0,2 if d<=30 else 0
        # 近距离不允许继续试探；只能等待重新获得安全空间
        if d<18:
            self.reset()
            return 0,0,2
        if self.phase==0 and d<=30:
            self.phase=1; self.since=now; self.attempts=0
            self.turn=1 if s>=0 else -1
            return 0,0,2
        if self.phase==1:
            if elapsed(now,self.since)<180: return 0,0,2
            if d>35:
                self.reset(); return 0,0,2
            if self.attempts>=3:
                self.reset(); return 0,0,2
            self.phase=2; self.since=now; self.attempts+=1
        if self.phase==2:
            if d>35 or elapsed(now,self.since)>=260:
                self.phase=1; self.since=now; self.turn=-self.turn
                return 0,0,2
            return (TURN_PWM,0,2) if self.turn>0 else (0,TURN_PWM,2)
        l,r=mix(t,s)
        return l,r,1

def main():
    drive=Drive()
    try:
        buz=Pin('B8',Pin.OUT,value=1)  # MH-FMD低电平触发，1静音
        btn=Button('A0')
        led=Pin('C13',Pin.OUT,value=1)
        sonar=Sonar() if SIM_DISTANCE_CM is None else None
        bt=Link()
        safe=Safety()
        ch=None
        cmd=(0,0,0,0)
        last_telem=time.ticks_ms()
        last_cmd=time.ticks_add(last_telem,-LINK_TIMEOUT-1)
        estop=btn.stable
        modes=('JOY','GYR','PHN','FOL')
        states=('STOP','DRIVE','AVOID','INVALID','FOLLOW','ESTOP')
        last_log=time.ticks_add(time.ticks_ms(),-PRINT_MS)
        count=0
        rejected=0
        last_frame='--'
        prev_count=0
        last_rx_diag=None
        changes=0
        previous_data=None
        wrong_channel=0
        telem_ok=telem_fail=0
        print('无电机联调启动：四路电机输入保持低电平')
        print('V4.3 真实测距与蜂鸣器测试；等待手柄连接，先回中')
        print('SIM_DISTANCE_CM:', SIM_DISTANCE_CM, '（None为真实测距）')
        while True:
            now=time.ticks_ms()
            for event,c,msg in bt.poll():
                if event=='reset' or (event=='disc' and c==ch):
                    ch=None; cmd=(0,0,0,0); safe.reset(); drive.stop()
                    last_cmd=time.ticks_add(now,-LINK_TIMEOUT-1)
                elif event=='conn' and ch is None:
                    ch=c; cmd=(0,0,0,0); safe.reset(); drive.stop()
                    last_cmd=time.ticks_add(now,-LINK_TIMEOUT-1)
                    print('车端通道:',ch)
                elif event=='data':
                    # 无运动握手：重启程序时即使错过连接通知也能恢复。
                    if parse_frame(msg,'H',1)==(1,) and (ch is None or c==ch):
                        ch=c; cmd=(0,0,0,0); safe.reset(); drive.stop()
                        last_cmd=time.ticks_add(now,-LINK_TIMEOUT-1)
                        print('握手成功，通道:',ch)
                        continue
                    if c!=ch:
                        wrong_channel+=1
                        continue
                    f=parse_frame(msg,'C',4)
                    if f and 0<=f[0]<=3 and -100<=f[1]<=100 and -100<=f[2]<=100 and f[3] in (0,1) and (f[1]>=0 or (f[0] in (0,1) and f[2]==0)):
                        if not f[3] or f[0]!=cmd[0] or elapsed(now,last_cmd)>LINK_TIMEOUT:
                            safe.reset(); drive.stop()
                        cmd=f; last_cmd=now
                        count+=1
                        last_rx_diag=now
                        if previous_data is None or f!=previous_data:
                            changes+=1
                        previous_data=f
                        last_frame=msg
                    else:
                        rejected+=1
            # 车端PA0按下沿触发/解除本地急停，避免长按重复触发。
            old=btn.stable; btn.poll(now)
            if btn.stable and not old:
                estop=not estop; safe.reset(); drive.stop()
                print('车端急停:',estop)
            d=SIM_DISTANCE_CM if sonar is None else sonar.poll(now)
            valid=ch is not None and elapsed(now,last_cmd)<=LINK_TIMEOUT
            l,r,state=safe.decide(cmd,d,valid,estop,now,drive.left,drive.right)
            if l==r==0: drive.stop()
            else: drive.run(l,r,now)
            # 障碍/传感器异常/急停报警；按周期鸣叫，不阻塞循环
            alarm=(d is not None and d<=30) or estop or (d is None and valid)
            buz_level=0 if alarm and now%400<200 else 1
            buz.value(buz_level)
            led.value(0 if valid else 1)
            if ch is not None and elapsed(now,last_telem)>=TELEM_MS:
                if bt.send(ch,frame('T',-1 if d is None else int(d),drive.left,drive.right,state,cmd[0])):
                    telem_ok+=1
                else:
                    telem_fail+=1
                last_telem=now
            # 状态统一每1000ms打印，连接等事件仍单独即时打印。
            # L/R 是正式车端会执行的逻辑PWM比例，不是实测转速。
            actual_l,actual_r=drive.left,drive.right
            if actual_l==actual_r==0: action='STOP'
            elif actual_l<actual_r: action='LEFT'
            elif actual_l>actual_r: action='RIGHT'
            else: action='FWD'
            if estop: reason='LOCAL_ESTOP'
            elif not valid: reason='NO_LINK_OR_TIMEOUT'
            elif d is None: reason='SONAR_INVALID'
            elif not cmd[3]: reason='DISABLED'
            elif not safe.armed: reason='WAIT_NEUTRAL'
            elif cmd[0] in (0,1) and cmd[1]<0: reason='BRAKE' if cmd[1]>-BRAKE_STOP and (actual_l or actual_r) else 'BRAKE_STOP'
            else: reason=states[state]
            if elapsed(now,last_log)>=PRINT_MS:
                display_cmd=cmd if valid else (cmd[0],0,0,0)
                delta=count-prev_count
                age=-1 if last_rx_diag is None else elapsed(now,last_rx_diag)
                ds='--' if d is None else '%.1f'%d
                ss='SIM' if sonar is None else sonar.status
                diag='--' if sonar is None else '%d/%d/%d'%(sonar.good,sonar.bad,sonar.timeout)
                raw='--' if sonar is None else sonar.raw
                print('%s | D=%scm US=%s RAW=%s OK/BAD/TO=%s | BUZ=%s IO=%d | 指令=%d/%d EN=%d | PWM=%d/%d | %s | RX+%d 总=%d AGE=%dms | %s' % (
                    modes[display_cmd[0]],ds,ss,raw,diag,'ALARM' if alarm else 'OFF',buz_level,display_cmd[1],display_cmd[2],display_cmd[3],actual_l,actual_r,reason,delta,count,age,'OK' if valid else 'OFF'))
                prev_count=count; changes=0
                last_log=now
            time.sleep_ms(5)
    finally:
        drive.stop()
        try: buz.value(1)
        except Exception: pass

if __name__=='__main__':
    main()
