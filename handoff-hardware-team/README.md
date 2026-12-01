# Microduck 复刻机（HD-1910M 舵机，Orange Pi / Radxa）：站立与行走套件

先读 QUICKSTART.md。默认使用 `robotd-stand-walk.toml`（六槽位：walk/stand/sitstand/ground_pick/kick_right/roulade），舵机增益 100。不要调高增益。

```
QUICKSTART.md             五个步骤，两人操作
install.sh <board-ip>     把 board/ 复制到机器人板的 ~/robot 并校验
board/                    robotd、robotctl、lib/libonnxruntime.so（1.28.0 aarch64）、calibration.toml、
                          robotd-stand-walk.toml、robotd-walk-p3.toml、set_policy.py、policies/*.onnx、运行脚本
docs/radxa-armbianEnv.txt     写入 /boot/armbianEnv.txt 的 UART4 overlay 行
source/                   源码快照：microduck 2f87ace、microbox 723331e、microduck_rl 299239e
```

`board/calibration.toml` 是这台机器（10.31.0.102）的实测标定（2026-11-09），安装时会覆盖板端同名文件；换机器或重新标定后需同步更新。

接线：电池 -> FE-URT-1（V+/GND），电池 -> 5 V 稳压板 -> Radxa 排针 5 V/GND。URT-1 总线线缆 -> 头部偏航舵机（ID 32）。
URT-1 TXD <- Radxa 第 18 脚，RXD -> 第 16 脚，共地，电平开关拨到 3V3，不插 USB。
舵机 ID：右腿 10-14，左腿 20-24（依次为髋偏航、髋滚转、髋俯仰、膝、踝），头部 30-34。波特率 1 Mbps。
板端：Orange Pi Jammy（Ubuntu 22.04，RK3576），用户 orangepi / 密码 orangepi，overlays=rk3568-uart4-m1 -> /dev/ttyS4。
Radxa 板可用 `install.sh <ip> kp admin` 显式传入账号。
重新编译：在 microduck 目录执行 `cargo board --bin robotd --bin robotctl`（cargo-zigbuild，目标 aarch64-unknown-linux-gnu.2.31）。
