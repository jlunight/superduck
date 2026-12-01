import argparse
import time
from typing import Iterable

import serial


def checksum(parts: Iterable[int]) -> int:
    return (~(sum(parts) & 0xFF)) & 0xFF


def build_ping_packet(servo_id: int) -> bytes:
    length = 2
    instruction = 0x01  # PING
    body = [servo_id, length, instruction]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


def find_frame(data: bytes) -> bytes | None:
    for i in range(len(data) - 3):
        if data[i] == 0xFF and data[i + 1] == 0xFF:
            frame_len = data[i + 3] + 4
            if i + frame_len <= len(data):
                return data[i : i + frame_len]
    return None


def probe(port: str, baud: int, servo_id: int, timeout: float) -> bytes | None:
    packet = build_ping_packet(servo_id)
    with serial.Serial(
        port=port,
        baudrate=baud,
        timeout=timeout,
        write_timeout=timeout,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
    ) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        ser.write(packet)
        ser.flush()
        time.sleep(0.02)
        data = ser.read(32)
    return find_frame(data) or (data if data else None)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--ids", default="1-20")
    parser.add_argument("--bauds", default="1000000,115200,1500000")
    parser.add_argument("--timeout", type=float, default=0.05)
    args = parser.parse_args()

    if "-" in args.ids:
        start, end = [int(x) for x in args.ids.split("-", 1)]
        ids = list(range(start, end + 1))
    else:
        ids = [int(x) for x in args.ids.split(",") if x.strip()]

    bauds = [int(x) for x in args.bauds.split(",") if x.strip()]

    print(f"Scanning port={args.port} bauds={bauds} ids={ids[0]}..{ids[-1]}")
    for baud in bauds:
        print(f"\n[BAUD {baud}]")
        found = False
        for servo_id in ids:
            try:
                response = probe(args.port, baud, servo_id, args.timeout)
            except Exception as exc:
                print(f"  id={servo_id:>3} error: {exc}")
                continue
            if response:
                found = True
                print(f"  id={servo_id:>3} response: {' '.join(f'{b:02X}' for b in response)}")
        if not found:
            print("  no response")


if __name__ == "__main__":
    main()
