# 回到已校准的模型零位

`zero_pose.py` 读取同目录 `calibration.toml` 中的 `[joints]`，将各关节缓慢移动到自己的 `zero` 编码器位置。它使用已有零位，不重新校准。`robot init` 仍然回 HOME，模型与 HOME 定义均保持原样。

要记录新的实物零位，使用 `calibrate_zero.py`，参见 [CALIBRATE_ZERO.md](CALIBRATE_ZERO.md)。

## 使用

先支撑白色躯干、减轻腿部承重。退出其他动作脚本和串口监测，工作台需断开并释放串口。如果 `robotd` / `guard.sh` 在运行，先在支撑状态下停止；本脚本不会自动停止服务。

```sh
cd ~/robot
# 仅当相应进程仍运行时执行；停止可能卸力，先支撑机身。
pkill -x guard.sh || true
pkill -x robotd || true

# 第一步：只读预览当前位置、零位目标、移动角度和原有增益。
python3 zero_pose.py

# 第二步：执行归零，默认上限 10°/s；到位后一直保持。
python3 zero_pose.py --execute

# 自定义速度（1..60°/s），例如 20°/s。
python3 zero_pose.py --execute --speed 20
```

到位后按 **Ctrl+C**：脚本卸力，逐颗回读确认，再恢复原速度/加速度并释放串口。请保持支撑。不会自动启动 `robotd` 或运行模型。`SIGTERM` / SSH 挂断的 `SIGHUP` 也会走卸力清理；断电、系统崩溃或 `kill -9` 无法保证软件清理执行。

只保持有限时间可用：

```sh
python3 zero_pose.py --execute --speed 10 --hold-seconds 15
```

这里 15 秒从实际反馈确认到位后开始计时，时间到自动卸力。默认 `--hold-seconds 0` 一直保持。默认到位容差 3°，末段到位等待最多 8 秒；可分别用 `--tolerance-deg` / `--settle-seconds` 指定。

不同串口或校准文件：

```sh
python3 zero_pose.py --port /dev/ttyS0 --calibration /home/orangepi/robot/calibration.toml
```

## 重要行为

- **默认只发送读取指令**，加 `--execute` 才会上力/移动。执行前有 3 秒取消时间。
- 不读取 IMU，不运行模型，不写校准文件、EEPROM、舵机 P/D/I。当前 P/D/I 会显示在预览中，并在清理时回读核对。
- 正式接管前重新读取当前位置，先将目标设为当时的位置，再缓慢过渡到零位。
- 支持 HD1910 型号号 7946、位置模式 0/4、单圈 raw 0..4095。拒绝未知型号、无效位置、缺失的腿/头校准和越出舵机自身限位的目标。
- 不套用 HOME±24°。零位目标严格取每颗的 `zero`，不是统一 2048；路径速度按各舵机 phase 换算，软件目标为平滑过渡。
- 嘴部 `mouth` 可选：文件没有该条目时，ID 34 完全不参与，不猜零位，也不改变它的力矩状态。其余 14 个关节必须完整配置。
- 校准采用交接包格式：每关节一行 `name = { zero = 整数, sign = ±1 }`，兼容板上 Python 3.9/3.10，无需安装 TOML 库。
- 运动及保持时读取反馈：连续 3 次无应答、持续落后目标、异常状态、电流/温度/电压异常会停止并尝试卸力。偶发低于 5.8 V 的读数采用持续时间和样本数确认；≤5.0 V、>8.4 V、≥60℃、单颗≥10 A 直接停止。
- 发生通信中断时可能无法确认卸力，脚本会明确列出未确认 ID；不要把提示误认为已经全部停止。
- 执行日志在 `zero-logs/`，记录校准 SHA256、原参数、目标、反馈及卸力结果；预览不生成动作日志。

实机机械限位和校准仍需人确认。这个脚本不保证零位姿态能够独立站立，请用支架或手支撑。

## 部署

父目录 `install.sh` 已加入 `zero_pose.py` 和本说明。完整安装仍会复制校准文件。

仅添加此功能可只上传 `zero_pose.py`、`ZERO_POSE.md`，并保留板上原校准。它依赖同目录已经修复的 `scan_bus.py`。

## 本地验证

```sh
python3 -B -m unittest discover -s tests -p test_zero_pose.py -v
```

测试通过 PTY 模拟舵机运行真实命令，覆盖只读预览、杂字节/回显/分包、到位确认、退出卸力和参数恢复、信号中断、反馈缺失、限位拒绝、无 IMU、可选嘴部。模拟测试不会接触实物舵机，不替代实机动作验收。
