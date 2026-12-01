# SuperDuck

SuperDuck 是一套面向 MicroDuck 复刻机的完整工作区，覆盖 **电机模型标定 → 强化学习训练 → 实机部署** 三条链路。目录内统一使用 `superduck` 命名；上游开源项目（Pollen Robotics MicroDuck）的署名与仓库地址在各自 LICENSE / 文档中保留。

## 目录结构

```
superduck/
├── superduck_rl/           强化学习训练（mjlab + MuJoCo Warp + rsl_rl）
├── handoff-hardware-team/   实机部署包（板端 robotd / robotctl / 策略 / 标定）
└── hd1910_bam/              HD1910 舵机 BAM 参数标定工作区
```

数据流：

```
hd1910_bam ──(摩擦/负载参数)──> superduck_rl ──(ONNX)──> handoff-hardware-team ──> 板端 ~/robot
```

## 1. superduck_rl（训练）

基于 mjlab 的 MicroDuck 复刻机 RL 训练工程，Python 3.12 + uv 管理。

- 共 33 个环境，任务名统一为 `Mjlab-<任务>-<Flat|Rough>-SuperDuck`，覆盖：
  - `Velocity`（行走，含 `Swizzle` 轮滑、`-Rollers` 轮滑变体）
  - `StandUp` / `VelStand` / `SitStand` / `GroundPick` / `BallKick`
  - `Roulade`（翻滚）/ `Spin` / `RollerCrouch` / `RollerSlope` / `RollerStandUp`
  - 部分任务带 `Backlash` 变体（齿隙建模）
- 常用命令：

```bash
cd superduck_rl
uv sync
uv run list-envs

# 训练（示例：翻滚）
WANDB_MODE=offline uv run train Mjlab-Roulade-Flat-SuperDuck \
  --env.scene.num-envs 4096 --agent.max_iterations 15000

# 仿真回放
uv run play Mjlab-Roulade-Flat-SuperDuck \
  --checkpoint-file logs/rsl_rl/superduck_roulade/<run>/model_XXXX.pt --num-envs 1

# 导出 ONNX
uv run python scripts/export.py Mjlab-Roulade-Flat-SuperDuck \
  --checkpoint-file <model.pt>

# 测试
uv run pytest -q
```

- 产物：`logs/rsl_rl/superduck_<task>/<时间>_<run>/` 下的 `model_*.pt` 与 `.onnx`
- 默认闭源离线记录：`WANDB_MODE=offline`（wandb 目录含历史软链，移动目录后需重定向）
- 环境变量：`SUPERDUCK_WARM_START` 指定 warm-start checkpoint
- 训练经验与坑位记录：[superduck鸭工作详情.txt](superduck_rl/superduck鸭工作详情.txt)、`AGENTS.md`

## 2. handoff-hardware-team（部署）

面向实机的交付包，目标机为 Orange Pi Zero 3W（RK3576，Ubuntu 22.04），HD-1910M 舵机，串口 `/dev/ttyS4`、1 Mbps。

- 板端运行目录 `~/robot`：`robotd`、`robotctl`、`lib/libonnxruntime.so`、`policies/`、`calibration.toml`
- 策略槽位（6 个，配置见 `robotd-stand-walk.toml`）：

| 槽位 | 用途 |
|---|---|
| `walk` | 行走（含轮滑） |
| `stand` | 站立保持 |
| `sitstand` | 坐下/起立 |
| `ground_pick` | 蹲滑 / 拾取动作（相位扫描） |
| `kick_right` | 踢球 |
| `roulade` | 翻滚 |

- 安装：

```bash
cd handoff-hardware-team
./install.sh 10.31.0.102          # 默认 orangepi/orangepi
./install.sh <radxa-ip> kp admin  # Radxa 板用 kp/admin
```

- 常用运维：

```bash
~/robot/stand-walk.sh          # 站立 + 行走（默认 20s）
~/robot/set_policy.py roulade <onnx文件> --restart
```

- 电池保护阈值 5.6 V；`guard.sh`、`stand_walk.py` 均有低电检查
- 注意：`board/calibration.toml` 为 10.31.0.102 这台机器的实测标定（2026-11-09 更新），`install.sh` 会覆盖板端同名文件；换机器需重新标定
- 详细文档：`handoff-hardware-team/README.md`、`QUICKSTART.md`、`board/STAND_WALK.md`

## 3. hd1910_bam（电机标定）

HD1910 舵机的 BAM（Better Actuator Models）参数标定工作区，独立 `.venv`，内置 `vendor/bam` 源码副本。

- 目录职责：

| 目录 | 内容 |
|---|---|
| `acquisition/` | 串口采集脚本（零位测量、单条/批量 BAM 采集） |
| `data_raw_hd1910/` | 原始数据，按「臂长 + 负载」分目录 |
| `raw_flat/` | 平铺副本，供 `bam.process` 使用 |
| `processed/` | 标准化日志 |
| `params/` | 拟合得到的 `m1 ~ m6` 参数 |
| `studies/` | 拟合日志（optuna/cmaes） |
| `compare_plots/` | 真值与拟合对比图 |
| `remote_bam_hook/` | HD1910 适配与辅助脚本 |

- 环境初始化：

```bash
cd hd1910_bam
python3.12 -m venv .venv
.venv/bin/pip install -U pip setuptools wheel
.venv/bin/pip install -e vendor/bam optuna cmaes wandb matplotlib pyserial
```

- 采集通常在实际连接串口的机器上执行，例如：

```bash
.venv/bin/python acquisition/hd1910_measure_center_step.py --port COM5 --baud 1000000 --id 1 --samples 10
.venv/bin/python acquisition/hd1910_bam_record.py --port COM5 --baud 1000000 --id 1 --trajectory half_sine --trajectory-scale 0.15 --duration 6 --sample-dt 0.02
```

- 标定结果用于修正训练侧执行器模型的摩擦/负载参数，使仿真行为贴近实机
- 详细说明：`hd1910_bam/hd1910_bam_workspace_guide.md`、`hd1910_bam_dataset_summary.md`

## 环境要求

- 训练机：Ubuntu + NVIDIA GPU（当前 24G 级），Python 3.12、[uv](https://github.com/astral-sh/uv)、MuJoCo Warp
- 板端：aarch64，预编译 `robotd` / `robotctl` 与 `libonnxruntime.so`（均在部署包内）

## 注意事项

- 板端以 `~/robot` 实际状态为准，本部署包已对齐 2026-11-20 的配置；不要用旧快照反向覆盖
- 板端磁盘空间紧张（系统盘曾占用 85%），上传新策略前先确认余量
- 修改训练配置后需重启训练进程才能生效（进程启动时读取配置）
- 实机可部署的前提是训练与部署接口 1:1 对齐（观测顺序、执行器模型、时序、命令槽语义），参考 `superduck_rl/AGENTS.md`
- `hd1910_bam` 与 `superduck_rl` 各自维护独立虚拟环境，移动目录后需修复 venv 内绝对路径
