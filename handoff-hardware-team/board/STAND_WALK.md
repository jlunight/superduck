# 倒地起身与行走模型

## 本次接入

新增配置 `robotd-stand-walk.toml`：

- `stand`：`policies/2026-10-26_21-53-17_microduck_stand.onnx`。
- `walk`：`policies/2026-11-20_15-44-12_velocity_swizzle.onnx`（旧版 `walk_p3.onnx` 仍保留在包内，可用 `run.sh walk-p3` 回退）。
- 两者均为 `obs [1,61] -> actions [1,14]`，关节顺序、HOME、动作倍率元数据一致。使用者确认新站立模型包含趴着/仰躺起身训练。
- 原生 `robotd` 根据速度指令选择策略：速度向量模长 ≤0.05 用 stand，否则用 walk。起身期间保持零速度。
- 保留 `gain=100`、`standing_gain_ratio=1.0`、两个 action_scale=1.0。
- 开启原生 `limp_fall=true`；专门把恢复时的 `limp_fall_pose_gain` 从原生默认160设为100，遵守此硬件的增益上限。未修改固件 EEPROM。
- `robotd-walk-p3.toml`、`calibration.toml`、IMU mount 和旧脚本均保留。
- 配置已补齐 `sitstand`、`ground_pick`、`kick_right`、`roulade` 四个槽位；`ground_pick` 使用周期 5.0s、结束相位 0.7 的相位策略，`roulade` 走 `[[policy.skill]]` 链路（duration 2.5、action_scale/gain_ratio 0.9）。

**接口兼容及训练内容确认不等于这台实物已通过起身测试。** 机械结构、零位、供电和训练时的执行器参数仍影响起身结果。

## 一条命令运行（推荐）

```sh
sh ~/robot/stand-walk.sh
```

自动启动缺失的服务、等待传感器就绪、核对模型、起身并稳定后，以0.3的前进指令走20秒，然后返回HOME保持。无需另行检查或init。

只起身：`sh ~/robot/stand-walk.sh --stand-only`。

自定义行走：`sh ~/robot/stand-walk.sh --vx 0.3 --walk-seconds 10`。

已有正确配置的服务会直接复用。已有空闲的旧配置时，提示3秒倒计时，先请求卸力、确认旧服务日志报告卸力，再退出该进程并启动新配置，随后继续起身/行走。旧配置文件保持原样，本次日志保存其副本。正在执行动作、串口被校准网页占用或由systemd服务管理时会报错，不抢占控制。`--check`仍然只读取已运行的服务，不自动启动或切换。

以下保留分步命令，供需要单独检查时使用。

## 使用（在开发板上）

先退出校准网页的串口连接和其他动作程序。使用平坦地面及模型训练支持的趴/仰躺姿势，旁边有人防止碰撞；不要悬空运行。

如果旧 robotd 还在运行，先支撑机器人，再卸力和退出旧服务：

```sh
cd ~/robot
./robotctl --robot-socket /tmp/robotd.sock robot relax --yes
pkill -x guard.sh
pkill -x robotd
```

启动新配置（此命令只启动服务，不执行 init 或启用模型）：

```sh
cd ~/robot
sh run.sh stand-walk
python3 stand_walk.py --check
```

首次先只测试起身：

```sh
python3 stand_walk.py
```

起身成功后，再测试“起身/站稳 → 向前走5秒”：

```sh
python3 stand_walk.py --walk-seconds 5 --vx 0.3
```

可加 `--vy` 左右速度、`--vyaw` 转向速度；正值分别向左/左转，单位 m/s 和 rad/s。不是保证实机达到该速度。

不需要提前执行 init。当前若已卸力，原生 robotd 启用模型时仍会先用约2秒把关节移动到 HOME 预备姿态，之后由 stand 模型完成身体起身；**HOME 关节动作本身不是倒地起身模型**。

## 运行规则

1. 检查实际加载的两个模型路径/哈希、健康状态和新鲜 IMU 数据。
2. 零速度启用模型。躯干倾角≤15°、角速度≤0.5 rad/s、stand 策略运行并连续稳定2秒，才发送行走指令。这是 IMU 直立判据，不代表有脚底接触传感器。
3. 每次起身默认最多15秒（含HOME预备动作），可用 `--rise-timeout 20` 调整。
4. 行走期间检测原生跌倒标志或 limp_fall/limp_pose，立即停发前进指令，让原生恢复流程和 stand 接管；恢复直立后才继续剩余行走时间。默认最多再恢复1次，可用 `--max-recoveries 0` 禁止行走中重试，或1..3限定重试次数。
5. 结束时零速度站2秒，关闭策略，返回 HOME 保持，并启动原有600秒 guard。guard到期不会自动卸力。
6. Ctrl+C、起身超时、状态流中断、模型/通信/传感器异常会请求卸力。健康检查沿用现有保护：电压低于guard的5.6V、舵机温度>55℃、连续总线错误>10、IMU持续陈旧达到25帧等停止。没有取消这些保护。
7. 日志自动写入 `~/robot/exp/stand-walk-时间戳/trace.jsonl`，含状态、健康、阶段切换，以及当时的配置和校准副本。每次保存独立目录。

紧急停止（另一个终端）：

```sh
~/robot/robotctl --robot-socket /tmp/robotd.sock robot relax --yes
```

脚本只能确认 IPC 接受请求，不能在总线故障时保证每个舵机已卸力；实物未停止时断开舵机供电。不要同时运行 `walk_run.py`、`stand_test.sh` 或其他发送运动指令的客户端。

## 恢复原版本

支撑、卸力并停止 robotd 后，运行 `sh run.sh walk-p3` 即回到原来的两个槽位都使用 walk_p3 的配置。

新机手工部署只需复制 `robotd-stand-walk.toml`、`stand_walk.py`、`stand-walk.sh`、`set_policy.py`、本文，以及配置引用的 6 个 ONNX 至相同目录；交付包内的 `calibration.toml` 即本机实测标定，换机器需重新标定。
