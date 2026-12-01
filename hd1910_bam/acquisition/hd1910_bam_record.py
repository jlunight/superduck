import argparse
import json
import math
import os
import time
from datetime import datetime
from typing import Iterable

import serial


POSITION_SCALE = 2.0 * math.pi / 4096.0
SPEED_SCALE = 50.0 * POSITION_SCALE

ADDR_P_COEFF = 21
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_POSITION = 42
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_SPEED = 58
ADDR_PRESENT_LOAD = 60
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_PRESENT_CURRENT = 69


def checksum(parts: Iterable[int]) -> int:
    return (~(sum(parts) & 0xFF)) & 0xFF


def build_read_packet(servo_id: int, address: int, size: int) -> bytes:
    body = [servo_id, 4, 0x02, address, size]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


def build_write_packet(servo_id: int, address: int, params: list[int]) -> bytes:
    length = 3 + len(params)
    body = [servo_id, length, 0x03, address, *params]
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
        "raw": packet,
    }


def read_packet(ser: serial.Serial) -> bytes:
    header = ser.read(2)
    if header != b"\xFF\xFF":
        rest = ser.read(64)
        raise TimeoutError(f"Invalid header: {(header + rest).hex(' ')}")
    meta = ser.read(3)
    if len(meta) != 3:
        raise TimeoutError("Short meta")
    length = meta[1]
    payload = ser.read(length - 1)
    if len(payload) != length - 1:
        raise TimeoutError("Short payload")
    return header + meta + payload


def read_reg(ser: serial.Serial, servo_id: int, address: int, size: int) -> list[int]:
    ser.reset_input_buffer()
    ser.write(build_read_packet(servo_id, address, size))
    ser.flush()
    status = parse_status(read_packet(ser))
    if status["error"] != 0 or not status["checksum_ok"]:
        raise RuntimeError(f"Read failed addr={address}: {status}")
    return status["params"]


def write_reg(ser: serial.Serial, servo_id: int, address: int, params: list[int]) -> None:
    ser.reset_input_buffer()
    ser.write(build_write_packet(servo_id, address, params))
    ser.flush()
    status = parse_status(read_packet(ser))
    if status["error"] != 0 or not status["checksum_ok"]:
        raise RuntimeError(f"Write failed addr={address}: {status}")


def le_u16(raw: list[int]) -> int:
    return raw[0] | (raw[1] << 8)


def u16le(value: int) -> list[int]:
    return [value & 0xFF, (value >> 8) & 0xFF]


def decode_signed_magnitude_u16(raw: int, sign_bit: int = 15) -> int:
    sign_mask = 1 << sign_bit
    magnitude = raw & (sign_mask - 1)
    return -magnitude if (raw & sign_mask) else magnitude


def raw_to_rad(raw: int, center_step: int) -> float:
    return (raw - center_step) * POSITION_SCALE


def rad_to_raw(angle_rad: float, center_step: int) -> int:
    return int(round(center_step + angle_rad / POSITION_SCALE))


def clamp(value: int, low: int, high: int) -> int:
    return max(low, min(high, value))


def cubic_interpolate(keyframes: list[list[float]], t: float) -> float:
    if t < keyframes[0][0]:
        return keyframes[0][1]
    if t > keyframes[-1][0]:
        return keyframes[-1][1]
    for i in range(len(keyframes) - 1):
        if keyframes[i][0] <= t <= keyframes[i + 1][0]:
            t0, x0, x0p = keyframes[i]
            t1, x1, x1p = keyframes[i + 1]
            a = [
                [1, t0, t0**2, t0**3],
                [0, 1, 2 * t0, 3 * t0**2],
                [1, t1, t1**2, t1**3],
                [0, 1, 2 * t1, 3 * t1**2],
            ]
            b = [x0, x0p, x1, x1p]
            w0, w1, w2, w3 = _solve_4x4(a, b)
            return w0 + w1 * t + w2 * t * t + w3 * t * t * t
    return keyframes[-1][1]


def _solve_4x4(a: list[list[float]], b: list[float]) -> list[float]:
    m = [row[:] + [rhs] for row, rhs in zip(a, b)]
    n = 4
    for i in range(n):
        pivot = max(range(i, n), key=lambda r: abs(m[r][i]))
        m[i], m[pivot] = m[pivot], m[i]
        div = m[i][i]
        for j in range(i, n + 1):
            m[i][j] /= div
        for r in range(n):
            if r == i:
                continue
            factor = m[r][i]
            for c in range(i, n + 1):
                m[r][c] -= factor * m[i][c]
    return [m[i][n] for i in range(n)]


def trajectory(name: str, t: float) -> tuple[float, bool]:
    if name == "lift_and_drop":
        angle = cubic_interpolate([[0.0, 0.0, 0.0], [2.0, -math.pi / 2.0, 0.0]], t)
        return angle, t < 2.0
    if name == "sin_time_square":
        return math.sin(t * t), True
    if name == "up_and_down":
        angle = cubic_interpolate(
            [
                [0.0, 0.0, 0.0],
                [3.0, math.pi / 2.0, 0.0],
                [6.0, 0.8 * math.pi / 2.0, 0.0],
            ],
            t,
        )
        return angle, True
    if name == "sin_sin":
        angle = math.sin(t) * math.pi / 2.0 + math.sin(5.0 * t) * 0.5 * math.sin(2.0 * t)
        return angle, True
    if name == "half_sine":
        return math.sin(t / 2.0) * math.pi / 2.0, True
    if name == "steps":
        stages = [(0.0, 0.0), (1.0, 0.75), (2.5, 1.55), (4.0, 0.75), (5.0, 0.0), (6.0, 0.0)]
        for i in range(len(stages) - 1):
            if stages[i][0] <= t <= stages[i + 1][0]:
                return stages[i][1], True
        return stages[-1][1], True
    if name == "nothing":
        return 0.0, False
    raise ValueError(f"Unknown trajectory: {name}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--id", type=int, default=1)
    parser.add_argument("--trajectory", required=True)
    parser.add_argument("--trajectory-scale", type=float, default=1.0)
    parser.add_argument("--sample-dt", type=float, default=0.02)
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--kp", type=int, required=True)
    parser.add_argument("--mass", type=float, required=True)
    parser.add_argument("--arm-mass", type=float, required=True)
    parser.add_argument("--length", type=float, required=True)
    parser.add_argument("--vin", type=float, required=True)
    parser.add_argument("--logdir", required=True)
    parser.add_argument("--center-step", type=int, default=None, help="physical zero raw encoder step; default uses current position")
    parser.add_argument("--settle", type=float, default=0.5)
    args = parser.parse_args()

    os.makedirs(args.logdir, exist_ok=True)

    with serial.Serial(
        port=args.port,
        baudrate=args.baud,
        timeout=0.1,
        write_timeout=0.1,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
    ) as ser:
        original_kp = read_reg(ser, args.id, ADDR_P_COEFF, 1)[0]
        current_position_raw = le_u16(read_reg(ser, args.id, ADDR_PRESENT_POSITION, 2))
        center_step = current_position_raw if args.center_step is None else args.center_step
        torque_enable = read_reg(ser, args.id, ADDR_TORQUE_ENABLE, 1)[0]

        if torque_enable != 1:
            write_reg(ser, args.id, ADDR_TORQUE_ENABLE, [1])
            time.sleep(0.05)

        if original_kp != args.kp:
            write_reg(ser, args.id, ADDR_P_COEFF, [args.kp])
            time.sleep(0.05)

        center_raw = clamp(center_step, 0, 4095)
        write_reg(ser, args.id, ADDR_GOAL_POSITION, u16le(center_raw))
        time.sleep(args.settle)

        data = {
            "mass": args.mass,
            "arm_mass": args.arm_mass,
            "length": args.length,
            "kp": args.kp,
            "vin": args.vin,
            "motor": "hd1910",
            "trajectory": args.trajectory,
            "entries": [],
            "meta": {
                "port": args.port,
                "baud": args.baud,
                "id": args.id,
                "center_step": center_step,
                "trajectory_scale": args.trajectory_scale,
                "position_scale_rad_per_step": POSITION_SCALE,
                "speed_scale_rad_per_s_per_unit": SPEED_SCALE,
                "original_kp": original_kp,
            },
        }

        start = time.perf_counter()
        while True:
            t = time.perf_counter() - start
            if t > args.duration:
                break

            goal_rad, torque_on = trajectory(args.trajectory, t)
            goal_rad *= args.trajectory_scale
            goal_raw = clamp(rad_to_raw(goal_rad, center_step), 0, 4095)

            if torque_on:
                write_reg(ser, args.id, ADDR_TORQUE_ENABLE, [1])
                write_reg(ser, args.id, ADDR_GOAL_POSITION, u16le(goal_raw))
            else:
                write_reg(ser, args.id, ADDR_TORQUE_ENABLE, [0])

            pos_raw = le_u16(read_reg(ser, args.id, ADDR_PRESENT_POSITION, 2))
            speed_raw = le_u16(read_reg(ser, args.id, ADDR_PRESENT_SPEED, 2))
            load_raw = le_u16(read_reg(ser, args.id, ADDR_PRESENT_LOAD, 2))
            voltage_raw = read_reg(ser, args.id, ADDR_PRESENT_VOLTAGE, 1)[0]
            temp_raw = read_reg(ser, args.id, ADDR_PRESENT_TEMPERATURE, 1)[0]

            current_value = None
            try:
                current_raw = le_u16(read_reg(ser, args.id, ADDR_PRESENT_CURRENT, 2))
                current_value = decode_signed_magnitude_u16(current_raw)
            except Exception:
                pass

            entry = {
                "timestamp": round(t, 6),
                "position": raw_to_rad(pos_raw, center_step),
                "speed": decode_signed_magnitude_u16(speed_raw) * SPEED_SCALE,
                "load": float(decode_signed_magnitude_u16(load_raw)),
                "input_volts": voltage_raw * 0.1,
                "goal_position": goal_rad,
                "torque_enable": torque_on,
                "temp": temp_raw,
                "position_raw": pos_raw,
                "speed_raw": speed_raw,
                "load_raw": load_raw,
            }
            if current_value is not None:
                entry["current_raw"] = current_value

            data["entries"].append(entry)
            time.sleep(args.sample_dt)

        write_reg(ser, args.id, ADDR_TORQUE_ENABLE, [1])
        write_reg(ser, args.id, ADDR_GOAL_POSITION, u16le(center_raw))
        time.sleep(args.settle)

        if original_kp != args.kp:
            write_reg(ser, args.id, ADDR_P_COEFF, [original_kp])

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    filename = f"{timestamp}_{args.trajectory}_kp{args.kp}.json"
    output_path = os.path.abspath(os.path.join(args.logdir, filename))
    with open(output_path, "w", encoding="ascii") as f:
        json.dump(data, f, indent=2)

    print(f"center_step={center_step}")
    print(f"samples={len(data['entries'])}")
    print(f"output={output_path}")


if __name__ == "__main__":
    main()
