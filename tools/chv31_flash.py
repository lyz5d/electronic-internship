#!/usr/bin/env python3
"""Cross-platform diagnostic & UART flasher for CHV31 / CHV30 voice chips.

Supports Linux and Windows via pyserial. Implements the 115200 8N1 binary
framing protocol (0x7E ... 0xEF):
  - probe: non-destructive connection check & TX-RX short/loopback detection
  - flash: download .f1a audio files + config.txt into CHV31 internal flash

Hardware reminder (green V6 downloader):
  - Flash mode : DIP 1,2,3 ON (right), 4 OFF (left); remove 5V-STC_5V jumper
  - Test mode  : DIP 1,2,3,4 OFF (left); yellow jumper on IO+High for config 0301
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Iterable

import serial
from serial.tools import list_ports

CHUNK_SIZE = 256
MAX_TOTAL_BYTES = 416 * 1024  # CHV31 safe usable flash capacity (416 KB)


def fmt_hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data) if data else "(empty)"


def detect_ch340_port() -> str | None:
    """Auto-detect CH340 USB-UART adapter (VID 0x1A86, PID 0x7523)."""
    ports = list(list_ports.comports())
    for p in ports:
        if (p.vid == 0x1A86 and p.pid == 0x7523) or "CH340" in (p.description or "").upper():
            return p.device
    for p in ports:
        if "ttyUSB" in p.device or p.device.upper().startswith("COM"):
            return p.device
    return None


def make_frame(payload: bytes) -> bytes:
    return b"\x7e" + payload + b"\xef"


def read_frame(ser: serial.Serial, timeout_s: float = 3.0) -> bytes:
    """Read one 0x7E ... 0xEF frame (or whatever raw bytes arrive before timeout)."""
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    in_frame = False
    while time.monotonic() < deadline:
        n = ser.in_waiting
        chunk = ser.read(n if n > 0 else 1)
        if not chunk:
            continue
        for b in chunk:
            if not in_frame:
                buf.append(b)
                if b == 0x7E:
                    in_frame = True
                    # Keep bytes from 0x7E onwards if stray leading bytes occurred
                    buf = bytearray([0x7E])
            else:
                buf.append(b)
                if b == 0xEF:
                    return bytes(buf)
    return bytes(buf)


def send_and_wait(
    ser: serial.Serial,
    frame: bytes,
    timeout_s: float = 3.0,
    retries: int = 3,
    expect_prefix: bytes | None = None,
    verbose: bool = False,
) -> bytes:
    last_rx = b""
    for attempt in range(1, retries + 1):
        ser.reset_input_buffer()
        ser.write(frame)
        ser.flush()
        rx = read_frame(ser, timeout_s=timeout_s)
        last_rx = rx
        if verbose:
            tx_preview = fmt_hex(frame[:16]) + (" ..." if len(frame) > 16 else "")
            print(f"    [try {attempt}] TX({len(frame)}): {tx_preview} -> RX({len(rx)}): {fmt_hex(rx)}")
        if rx and (expect_prefix is None or rx.startswith(expect_prefix)):
            return rx
        if attempt < retries:
            time.sleep(0.1)
    raise TimeoutError(
        f"Communication timeout / unexpected reply after {retries} attempts "
        f"(last RX: {fmt_hex(last_rx)})"
    )


def cmd_probe(port: str, baud: int) -> int:
    print(f"Probing CHV31 on {port} @ {baud} 8N1 ...")
    with serial.Serial(port, baud, timeout=0.05, rtscts=False, dsrdtr=False) as ser:
        # 1. Loopback / TX-RX short sanity check with invalid opcode 0x99
        ser.reset_input_buffer()
        loop_tx = make_frame(bytes([0x99, 0x11, 0x22, 0x33, 0x44]))
        ser.write(loop_tx)
        ser.flush()
        time.sleep(0.2)
        loop_rx = ser.read(ser.in_waiting or 64)
        print(f"  [Loopback check 0x99] RX({len(loop_rx)}): {fmt_hex(loop_rx)}")
        if loop_rx:
            print("  WARNING: Unexpected reply/echo to invalid opcode 0x99 (possible TX-RX short!).")

        # 2. Standard non-destructive queries & reset
        checks = [
            ("Query 0x3F", make_frame(bytes([0x3F, 0x00, 0x02, 0x00, 0x00])), b"\x7e\x3f"),
            ("Query 0x42", make_frame(bytes([0x42, 0x00, 0x02, 0x00, 0x00])), b"\x7e\x42"),
            ("Reset 0x0C", make_frame(bytes([0x0C, 0x00, 0x02, 0x00, 0x00])), b"\x7e\x41\xef"),
        ]
        ok = True
        for name, frame, expected in checks:
            ser.reset_input_buffer()
            ser.write(frame)
            ser.flush()
            rx = read_frame(ser, timeout_s=0.6)
            matched = rx.startswith(expected)
            print(f"  [{name:10s}] RX({len(rx)}): {fmt_hex(rx)}  {'OK' if matched else 'FAIL'}")
            if not matched:
                ok = False

    if ok and not loop_rx:
        print("RESULT: CHV31 ONLINE AND HEALTHY")
        return 0
    print("RESULT: PROBE FAILED")
    return 1


def build_a0_frame(file_idx: int, total_packs: int, file_size: int) -> bytes:
    payload = bytes([
        0xA0,
        0x00,
        0x07,
        file_idx & 0xFF,
        (total_packs >> 8) & 0xFF,
        total_packs & 0xFF,
        (file_size >> 24) & 0xFF,
        (file_size >> 16) & 0xFF,
        (file_size >> 8) & 0xFF,
        file_size & 0xFF,
    ])
    return make_frame(payload)


def build_a1_frame(pack_idx: int, chunk: bytes) -> bytes:
    if len(chunk) < CHUNK_SIZE:
        chunk = chunk + b"\x00" * (CHUNK_SIZE - len(chunk))
    elif len(chunk) > CHUNK_SIZE:
        raise ValueError(f"Chunk size {len(chunk)} exceeds {CHUNK_SIZE}")
    payload = bytes([0xA1, (pack_idx >> 8) & 0xFF, pack_idx & 0xFF]) + chunk
    return make_frame(payload)


def build_a3_frame(file_idx: int) -> bytes:
    payload = bytes([0xA3, 0x00, 0x02, (file_idx >> 8) & 0xFF, file_idx & 0xFF])
    return make_frame(payload)


def cmd_flash(
    port: str,
    baud: int,
    files: Iterable[Path],
    allow_no_config: bool = False,
    verbose: bool = False,
) -> int:
    file_list = [Path(f) for f in files]
    if not file_list:
        print("Error: no input files provided.", file=sys.stderr)
        return 2

    loaded: list[tuple[Path, bytes]] = []
    total_bytes = 0
    for p in file_list:
        if not p.is_file():
            print(f"Error: file not found: {p}", file=sys.stderr)
            return 2
        raw = p.read_bytes()
        if not raw:
            print(f"Error: empty file: {p}", file=sys.stderr)
            return 2
        loaded.append((p, raw))
        total_bytes += len(raw)

    if total_bytes > MAX_TOTAL_BYTES:
        print(
            f"Error: total size {total_bytes} B exceeds CHV31 limit ({MAX_TOTAL_BYTES} B / 416 KB).",
            file=sys.stderr,
        )
        return 2

    if not allow_no_config and loaded[-1][0].suffix.lower() != ".txt":
        print(
            "Warning: CHV31 requires config.txt as the LAST file. "
            "Pass --allow-no-config if flashing CHV30 or intentionally omitting config.txt.",
            file=sys.stderr,
        )
        return 2

    print(f"Flashing {len(loaded)} file(s) ({total_bytes} B total) to {port} @ {baud} ...")
    for idx, (p, raw) in enumerate(loaded, 1):
        packs = math.ceil(len(raw) / CHUNK_SIZE)
        print(f"  [{idx}] {p.name} ({len(raw)} B, {packs} pack(s))")

    t_start = time.monotonic()
    with serial.Serial(port, baud, timeout=0.05, rtscts=False, dsrdtr=False) as ser:
        # Quick pre-check before erasing flash (also catches pure TX-RX echo / wrong DIP mode)
        ser.reset_input_buffer()
        probe_tx = make_frame(bytes([0x0C, 0x00, 0x02, 0x00, 0x00]))
        ser.write(probe_tx)
        ser.flush()
        pre_rx = read_frame(ser, timeout_s=0.6)
        if pre_rx == probe_tx:
            print(
                "Error: detected exact TX->RX loopback echo instead of CHV31 reply! "
                "Please check DIP switches: 1,2,3 MUST be RIGHT (download) and 4 LEFT.",
                file=sys.stderr,
            )
            return 1
        if pre_rx != b"\x7e\x41\xef":
            print(
                f"Error: pre-check 0x0C failed (RX: {fmt_hex(pre_rx)}, expected 7E 41 EF). "
                "Check module seating, DIP switches (1,2,3 right, 4 left), and 5V-STC_5V jumper.",
                file=sys.stderr,
            )
            return 1

        for file_idx, (p, raw) in enumerate(loaded, 1):
            file_size = len(raw)
            total_packs = math.ceil(file_size / CHUNK_SIZE)
            print(f"\n--> File {file_idx}/{len(loaded)}: {p.name} ({file_size} B, {total_packs} packs)")

            # 1. File handshake (0xA0) - file 1 also triggers flash erase so allow 5s
            a0 = build_a0_frame(file_idx, total_packs, file_size)
            rx = send_and_wait(
                ser,
                a0,
                timeout_s=5.0 if file_idx == 1 else 3.0,
                retries=3,
                expect_prefix=b"\x7e\xa0",
                verbose=verbose,
            )
            if verbose:
                print(f"    A0 ACK: {fmt_hex(rx)}")

            # 2. Data packets (0xA1, 1-based)
            for pack_idx in range(1, total_packs + 1):
                offset = (pack_idx - 1) * CHUNK_SIZE
                chunk = raw[offset : offset + CHUNK_SIZE]
                a1 = build_a1_frame(pack_idx, chunk)
                rx = send_and_wait(
                    ser,
                    a1,
                    timeout_s=3.0,
                    retries=3,
                    expect_prefix=b"\x7e\x41\xef",
                    verbose=verbose,
                )
                if not verbose:
                    sys.stdout.write(f"\r    Progress: {pack_idx}/{total_packs} packs")
                    sys.stdout.flush()
            if not verbose:
                print()

            # 3. End of single file (0xA3 <fileIdx>)
            a3_file = build_a3_frame(file_idx)
            rx = send_and_wait(
                ser,
                a3_file,
                timeout_s=3.0,
                retries=3,
                expect_prefix=b"\x7e\xa3",
                verbose=verbose,
            )
            print(f"    File {file_idx} done (ACK: {fmt_hex(rx)})")

        # 4. End of all files (0xA3 00 02 00 00) -> chip replies 7E 3F 00 02 00 <N> EF
        print("\n--> Finalizing download (0xA3 0000) ...")
        a3_all = build_a3_frame(0)
        rx = send_and_wait(
            ser,
            a3_all,
            timeout_s=5.0,
            retries=3,
            expect_prefix=b"\x7e\x3f",
            verbose=verbose,
        )
        elapsed = time.monotonic() - t_start
        reported_files = rx[5] if len(rx) >= 7 else -1
        print(f"    Finalize ACK: {fmt_hex(rx)} (chip reports {reported_files} file(s))")
        print(f"\nSUCCESS: All {len(loaded)} file(s) flashed in {elapsed:.2f}s!")

    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Cross-platform diagnostic & flasher for CHV31 voice chips."
    )
    parser.add_argument(
        "-p", "--port", help="Serial port (e.g. /dev/ttyUSB0 or COM3). Auto-detected if omitted."
    )
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)")

    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("probe", help="Run non-destructive connection & loopback test")

    p_flash = sub.add_parser("flash", help="Flash .f1a files and config.txt (last) to CHV31")
    p_flash.add_argument("files", nargs="+", type=Path, help="Ordered files: audio1.f1a ... config.txt")
    p_flash.add_argument(
        "--allow-no-config",
        action="store_true",
        help="Allow flashing without a trailing .txt config file (e.g. CHV30)",
    )
    p_flash.add_argument("-v", "--verbose", action="store_true", help="Print every TX/RX frame")

    args = parser.parse_args()
    port = args.port or detect_ch340_port()
    if not port:
        print("Error: could not auto-detect serial port; specify with --port.", file=sys.stderr)
        return 2

    try:
        if args.cmd == "probe":
            return cmd_probe(port, args.baud)
        if args.cmd == "flash":
            return cmd_flash(
                port,
                args.baud,
                args.files,
                allow_no_config=args.allow_no_config,
                verbose=args.verbose,
            )
    except (serial.SerialException, TimeoutError) as e:
        print(f"\nERROR: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
