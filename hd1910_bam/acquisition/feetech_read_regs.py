import argparse
from typing import Iterable

import serial


def checksum(parts: Iterable[int]) -> int:
    return (~(sum(parts) & 0xFF)) & 0xFF


def build_read_packet(servo_id: int, address: int, length: int) -> bytes:
    instruction = 0x02  # READ DATA
    body = [servo_id, 4, instruction, address, length]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


def parse_status_packet(packet: bytes) -> dict:
    if len(packet) < 6 or packet[0] != 0xFF or packet[1] != 0xFF:
        raise ValueError(f"Invalid packet: {packet.hex(' ')}")
    servo_id = packet[2]
    length = packet[3]
    error = packet[4]
    params = list(packet[5:-1])
    recv_checksum = packet[-1]
    calc_checksum = checksum(packet[2:-1])
    return {
        "id": servo_id,
        "length": length,
        "error": error,
        "params": params,
        "checksum_ok": recv_checksum == calc_checksum,
        "raw": packet,
    }


def read_packet(ser: serial.Serial) -> bytes:
    header = ser.read(2)
    if header != b"\xFF\xFF":
        rest = ser.read(32)
        raise TimeoutError(f"No valid header, got: {(header + rest).hex(' ')}")
    meta = ser.read(3)
    if len(meta) != 3:
        raise TimeoutError("Short meta packet")
    length = meta[1]
    remaining = ser.read(length - 1)
    if len(remaining) != length - 1:
        raise TimeoutError("Short payload packet")
    return header + meta + remaining


def le_u16(params: list[int]) -> int:
    if len(params) != 2:
        raise ValueError(f"Expected 2 bytes, got {params}")
    return params[0] | (params[1] << 8)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--id", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=0.1)
    args = parser.parse_args()

    # Common Feetech STS/HLS present-state addresses seen in public protocol tables.
    regs = [
        ("present_position", 56, 2),
        ("present_speed", 58, 2),
        ("present_load", 60, 2),
        ("present_voltage", 62, 1),
        ("present_temperature", 63, 1),
    ]

    with serial.Serial(
        port=args.port,
        baudrate=args.baud,
        timeout=args.timeout,
        write_timeout=args.timeout,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
    ) as ser:
        for name, address, size in regs:
            packet = build_read_packet(args.id, address, size)
            ser.reset_input_buffer()
            ser.write(packet)
            ser.flush()
            try:
                status = parse_status_packet(read_packet(ser))
            except Exception as exc:
                print(f"{name:>20} addr={address:>3} read failed: {exc}")
                continue

            params = status["params"]
            raw_hex = " ".join(f"{b:02X}" for b in status["raw"])
            if size == 2 and len(params) == 2:
                value = le_u16(params)
                print(
                    f"{name:>20} addr={address:>3} raw={raw_hex} "
                    f"value_u16={value} error={status['error']} checksum_ok={status['checksum_ok']}"
                )
            elif size == 1 and len(params) == 1:
                value = params[0]
                print(
                    f"{name:>20} addr={address:>3} raw={raw_hex} "
                    f"value_u8={value} error={status['error']} checksum_ok={status['checksum_ok']}"
                )
            else:
                print(
                    f"{name:>20} addr={address:>3} raw={raw_hex} "
                    f"params={params} error={status['error']} checksum_ok={status['checksum_ok']}"
                )


if __name__ == "__main__":
    main()
