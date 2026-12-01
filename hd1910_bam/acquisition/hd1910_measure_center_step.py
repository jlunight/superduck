import argparse
import statistics
import time
from typing import Iterable

import serial


ADDR_PRESENT_POSITION = 56


def checksum(parts: Iterable[int]) -> int:
    return (~(sum(parts) & 0xFF)) & 0xFF


def build_read_packet(servo_id: int, address: int, size: int) -> bytes:
    body = [servo_id, 4, 0x02, address, size]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


def parse_status(packet: bytes) -> dict:
    recv_checksum = packet[-1]
    calc_checksum = checksum(packet[2:-1])
    return {
        "id": packet[2],
        "length": packet[3],
        "error": packet[4],
        "params": list(packet[5:-1]),
        "checksum_ok": recv_checksum == calc_checksum,
    }


def read_packet(ser: serial.Serial) -> bytes:
    header = ser.read(2)
    if header != b"\xFF\xFF":
        rest = ser.read(32)
        raise TimeoutError(f"Invalid header: {(header + rest).hex(' ')}")
    meta = ser.read(3)
    if len(meta) != 3:
        raise TimeoutError("Short meta")
    length = meta[1]
    payload = ser.read(length - 1)
    if len(payload) != length - 1:
        raise TimeoutError("Short payload")
    return header + meta + payload


def read_u16(ser: serial.Serial, servo_id: int, address: int) -> int:
    ser.reset_input_buffer()
    ser.write(build_read_packet(servo_id, address, 2))
    ser.flush()
    status = parse_status(read_packet(ser))
    if status["error"] != 0 or not status["checksum_ok"] or len(status["params"]) != 2:
        raise RuntimeError(f"Read failed: {status}")
    return status["params"][0] | (status["params"][1] << 8)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--id", type=int, default=1)
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--interval", type=float, default=0.1)
    args = parser.parse_args()

    values: list[int] = []
    with serial.Serial(
        port=args.port,
        baudrate=args.baud,
        timeout=0.1,
        write_timeout=0.1,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
    ) as ser:
        for i in range(args.samples):
            value = read_u16(ser, args.id, ADDR_PRESENT_POSITION)
            values.append(value)
            print(f"sample_{i+1}={value}")
            time.sleep(args.interval)

    avg = statistics.mean(values)
    print(f"mean={avg:.2f}")
    print(f"rounded_center_step={round(avg)}")
    print(f"min={min(values)} max={max(values)} span={max(values)-min(values)}")


if __name__ == "__main__":
    main()
