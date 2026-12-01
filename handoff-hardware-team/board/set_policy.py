#!/usr/bin/env python3
from __future__ import annotations

import argparse
import hashlib
import re
import subprocess
import sys
import time
from pathlib import Path

SLOTS = (
    "stand",
    "walk",
    "sitstand",
    "ground_pick",
    "kick_left",
    "kick_right",
    "roulade",
)
HASH_SLOTS = {"stand": "STAND", "walk": "WALK"}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def replace_once(text: str, pattern: str, repl: str, label: str) -> str:
    new_text, count = re.subn(pattern, repl, text, count=1, flags=re.MULTILINE)
    if count != 1:
        raise RuntimeError(f"未找到唯一的 {label} 替换位置")
    return new_text


def wait_robotd_exit(timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        res = subprocess.run(
            ["pgrep", "-x", "robotd"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if res.returncode != 0:
            return
        time.sleep(0.2)
    raise RuntimeError("robotd 在超时后仍未退出，请手动检查进程")


def restart_service(base: Path) -> None:
    socket_path = Path("/tmp/robotd.sock")
    robotctl = base / "robotctl"
    subprocess.run(
        [str(robotctl), "--robot-socket", str(socket_path), "robot", "relax", "--yes"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    subprocess.run(["pkill", "-x", "guard.sh"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-x", "robotd"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    wait_robotd_exit()
    socket_path.unlink(missing_ok=True)
    subprocess.run(["sh", str(base / "run.sh"), "stand-walk"], cwd=base, check=True)
    last_result = None
    for attempt in range(4):
        if attempt:
            time.sleep(1.0)
        result = subprocess.run(
            [sys.executable, str(base / "stand_walk.py"), "--check"],
            cwd=base,
            capture_output=True,
            text=True,
        )
        if result.returncode == 0:
            if result.stdout:
                print(result.stdout, end="")
            if result.stderr:
                print(result.stderr, end="", file=sys.stderr)
            return
        last_result = result
    if last_result is not None:
        if last_result.stdout:
            print(last_result.stdout, end="")
        if last_result.stderr:
            print(last_result.stderr, end="", file=sys.stderr)
    raise subprocess.CalledProcessError(
        last_result.returncode if last_result is not None else 1,
        [sys.executable, str(base / "stand_walk.py"), "--check"],
    )


def resolve_policy_path(base: Path, policy_dir: Path, model: str, slot: str) -> tuple[str, Path | None]:
    if model == "none":
        if slot in HASH_SLOTS:
            raise RuntimeError(f"{slot} 槽位不能设置为 none")
        return "none", None

    model_arg = Path(model)
    if model_arg.is_absolute():
        policy_path = model_arg
    elif len(model_arg.parts) == 1:
        policy_path = policy_dir / model_arg.name
    else:
        policy_path = (base / model_arg).resolve()

    if not policy_path.is_file():
        raise RuntimeError(f"策略文件不存在: {policy_path}")
    if policy_path.parent.resolve() != policy_dir.resolve():
        raise RuntimeError(f"策略文件必须位于 {policy_dir}")
    return str(policy_path), policy_path


def update_config(config_path: Path, slot: str, policy_value: str) -> None:
    config_text = config_path.read_text()
    config_text = replace_once(
        config_text,
        rf'^{slot}\s*=\s*"[^"\n]*"$',
        f'{slot} = "{policy_value}"',
        f"{config_path.name} 的 {slot} 路径",
    )
    config_path.write_text(config_text)


def update_hash_slot(script_path: Path, slot: str, model_name: str, model_hash: str) -> None:
    symbol = HASH_SLOTS[slot]
    script_text = script_path.read_text()
    script_text = replace_once(
        script_text,
        rf"^{symbol} = '.*'$",
        f"{symbol} = '{model_name}'",
        f"stand_walk.py 的 {symbol} 常量",
    )
    script_text = replace_once(
        script_text,
        rf"^\s*{symbol}: '.*',$",
        f"    {symbol}: '{model_hash}',",
        f"stand_walk.py 的 HASHES[{symbol}]",
    )
    script_path.write_text(script_text)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="替换 ~/robot 的策略模型；stand/walk 会同步更新 stand_walk.py 的 hash 校验。"
    )
    ap.add_argument("slot", choices=SLOTS, help="要替换的策略槽位")
    ap.add_argument("model", help='新策略文件名，或相对/绝对路径；可用 "none" 清空可选动作槽位')
    ap.add_argument("--robot-dir", default=".", help="robot 目录，默认当前目录")
    ap.add_argument("--restart", action="store_true", help="替换后自动重启 robotd 并执行 --check")
    args = ap.parse_args(argv)

    base = Path(args.robot_dir).resolve()
    policy_dir = base / "policies"
    config_path = base / "robotd-stand-walk.toml"
    script_path = base / "stand_walk.py"

    if not config_path.is_file() or not script_path.is_file() or not policy_dir.is_dir():
        raise RuntimeError(f"{base} 不是有效的 robot 目录")

    policy_value, policy_path = resolve_policy_path(base, policy_dir, args.model, args.slot)
    update_config(config_path, args.slot, policy_value)

    if policy_path is not None and args.slot in HASH_SLOTS:
        update_hash_slot(script_path, args.slot, policy_path.name, sha256(policy_path))

    subprocess.run([sys.executable, "-m", "py_compile", str(script_path)], check=True)
    subprocess.run([sys.executable, "-m", "py_compile", str(Path(__file__))], check=True)

    print(f"已更新 {args.slot} 策略: {policy_value}")
    if policy_path is not None:
        print(f"sha256: {sha256(policy_path)}")

    if args.restart:
        try:
            restart_service(base)
        except subprocess.CalledProcessError as e:
            raise RuntimeError(
                "策略文件已更新，但 robotd 重启失败。常见原因是舵机未上电、总线未接通，"
                "或串口被其它程序占用；可查看 ~/robot/robotd.log"
            ) from e
        print("robotd 已重启，--check 已通过。")
    else:
        print("未重启 robotd。需要生效时可执行:")
        print("  sh run.sh stand-walk")
        print("  python3 stand_walk.py --check")

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as e:
        print(f"错误: {e}", file=sys.stderr)
        raise SystemExit(1)
