"""
PC 本机蓝牙 (BLE) <== 2.4GHz 无线 ==> 汇承 YSU_BT <== UART ==> COM4 (HC-T)
实时双向无线透传、GATT 特征探测、空口 RTT 延迟测速脚本！
"""

import asyncio
import time
import serial
import serial.tools.list_ports as lp
from bleak import BleakClient, BleakScanner

TARGET_NAME = "YSU_BT"
TARGET_MAC_SUFFIX = "02:6E"


def find_ch340_port():
    for p in lp.comports():
        if "CH340" in (p.description or "").upper() or "1A86:7523" in (p.hwid or "").upper():
            return p.device
    return None


async def run_wireless_test():
    port = find_ch340_port()
    if not port:
        raise RuntimeError("未找到 HC-T (CH340) 串口")

    print(f"[1/4] 使用本机蓝牙扫描 {TARGET_NAME} ...")
    devs = await BleakScanner.discover(timeout=5.0, return_adv=True)
    target = None
    target_adv = None
    for addr, (d, adv) in devs.items():
        name = (d.name or adv.local_name or "").upper()
        if TARGET_NAME in name or TARGET_MAC_SUFFIX in addr.upper():
            target, target_adv = d, adv
            break

    if not target:
        raise RuntimeError(f"未在空中扫到 {TARGET_NAME}，请确认模块供电灯亮且未被手机占用。")

    print(f"      找到目标! 名称={target.name!r}, MAC={target.address}, RSSI={target_adv.rssi} dBm")

    # 打开 HC-T 串口（等待模块上电稳定）
    ser = serial.Serial(port, 9600, timeout=0.05)
    time.sleep(0.6)
    ser.reset_input_buffer()

    print(f"[2/4] PC 本机蓝牙正在直连 {target.address} ...")
    async with BleakClient(target.address, timeout=10.0) as client:
        print(f"      连接成功! MTU={getattr(client, 'mtu_size', 'N/A')}")
        time.sleep(0.4)
        # 打印 HC-T 侧收到的连接提示（如有）
        conn_evt = ser.read_all()
        if conn_evt:
            print(f"      [COM4 收到事件] {conn_evt!r}")

        # 枚举 GATT 服务与特征，自动寻找汇承透传特征（常见 FFE1 / FFF1 / FFF2）
        notify_char = None
        write_char = None
        print("[3/4] 枚举 GATT 服务与特征：")
        for svc in client.services:
            print(f"  Service {svc.uuid} ({svc.description})")
            for ch in svc.characteristics:
                props = ",".join(ch.properties)
                print(f"    Char  {ch.uuid} [{props}]")
                u = ch.uuid.lower()
                if u.startswith("0000ffe1") or u.startswith("0000fff1") or u.startswith("0000fff2"):
                    if "notify" in ch.properties and notify_char is None:
                        notify_char = ch
                    if ("write" in ch.properties or "write-without-response" in ch.properties) and write_char is None:
                        write_char = ch

        # 若不是标准 FFE1/FFF1，则自动选第一个自定义服务的可通知+可写特征
        if not notify_char or not write_char:
            for svc in client.services:
                if svc.uuid.lower().startswith("0000180"):
                    continue
                for ch in svc.characteristics:
                    if "notify" in ch.properties and notify_char is None:
                        notify_char = ch
                    if ("write" in ch.properties or "write-without-response" in ch.properties) and write_char is None:
                        write_char = ch

        if not notify_char or not write_char:
            ser.close()
            raise RuntimeError("未找到可用的透传 Notify/Write 特征！")

        print(f"      选定透传特征: Write={write_char.uuid}, Notify={notify_char.uuid}")

        ble_rx_queue = asyncio.Queue()

        def on_notify(_sender, data: bytearray):
            ble_rx_queue.put_nowait((time.perf_counter(), bytes(data)))

        await client.start_notify(notify_char.uuid, on_notify)
        await asyncio.sleep(0.2)
        ser.reset_input_buffer()

        print("[4/4] 开始双向无线空口实测（PC BLE <-> 2.4GHz <-> YSU_BT <-> COM4）...")

        # 测试 A: PC 本机蓝牙 -> 无线 -> COM4 (HC-T)
        test_msgs = [
            b"HELLO_YSU_BLE!\r\n",
            b"TAFFY_$$$_12345\r\n",
            b"PING_FROM_LAPTOP\r\n",
        ]
        for msg in test_msgs:
            t0 = time.perf_counter()
            use_resp = "write-without-response" not in write_char.properties
            await client.write_gatt_char(write_char.uuid, msg, response=use_resp)
            got = b""
            deadline = time.perf_counter() + 1.5
            while time.perf_counter() < deadline:
                chunk = ser.read_all()
                if chunk:
                    got += chunk
                    if msg.strip() in got:
                        break
                await asyncio.sleep(0.005)
            dt_ms = (time.perf_counter() - t0) * 1000
            print(f"  [BLE -> COM4] 发={msg.strip()!r} | 收={got.strip()!r} | 单程耗时={dt_ms:.1f} ms")

        # 测试 B: COM4 (HC-T) -> 无线 -> PC 本机蓝牙（BTMODE=0 使用 AT+SEND=0000,<len>,<data>）
        for i in range(3):
            payload = f"ACK_FROM_COM4_#{i+1}".encode()
            frame = f"AT+SEND=0000,{len(payload)},".encode() + payload
            t0 = time.perf_counter()
            ser.reset_input_buffer()
            ser.write(frame)
            got = b""
            deadline = time.perf_counter() + 1.5
            while time.perf_counter() < deadline:
                try:
                    t_rx, chunk = await asyncio.wait_for(ble_rx_queue.get(), timeout=0.2)
                    got += chunk
                    if payload in got:
                        dt_ms = (t_rx - t0) * 1000
                        print(f"  [COM4 -> BLE] 发={payload!r} | 收={got!r} | 单程耗时={dt_ms:.1f} ms")
                        break
                except asyncio.TimeoutError:
                    pass
            else:
                print(f"  [COM4 -> BLE] 发={payload!r} | 收={got!r} (超时)")

        await client.stop_notify(notify_char.uuid)
    ser.close()
    print("双向无线实测完成！")


if __name__ == "__main__":
    asyncio.run(run_wireless_test())
