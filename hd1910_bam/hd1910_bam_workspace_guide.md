# HD1910 BAM 工作区说明

这个目录约定把 `HD1910` 的采集、数据整理、拟合和结果查看放在一个工作空间里。

## 推荐目录结构

- `acquisition/`
  - 采集脚本和采集侧文档
- `vendor/bam/`
  - BAM 源码副本，作为本工作区内置依赖
- `.venv/`
  - 本工作区自己的 Python 虚拟环境
- `data_raw_hd1910/`
  - 原始采集数据，按 `臂长 + 负载` 分目录保存
- `raw_flat/`
  - 从原始数据平铺出的副本，供 `bam.process` 使用
- `processed/`
  - BAM 处理后的标准化日志
- `params/`
  - 拟合得到的 `m1 ~ m6` 参数文件
- `studies/`
  - 拟合日志
- `compare_plots/`
  - 真值与拟合对比图
- `remote_bam_hook/`
  - BAM 的 `HD1910` 适配和辅助脚本

## 采集侧脚本

这些脚本虽然放在远程工作区里统一管理，但实际采集通常还是在接着串口的机器上运行：

- `feetech_ping_scan.py`
- `feetech_read_regs.py`
- `hd1910_measure_center_step.py`
- `hd1910_bam_record.py`
- `hd1910_bam_all_record.py`

## 常用命令

### 0. 初始化本地环境

```bash
python3.12 -m venv .venv
.venv/bin/pip install -U pip setuptools wheel
.venv/bin/pip install -e vendor/bam optuna cmaes wandb matplotlib pyserial
```

### 1. 测零位

```bash
.venv/bin/python acquisition/hd1910_measure_center_step.py --port COM5 --baud 1000000 --id 1 --samples 10 --interval 0.1
```

### 2. 单条测试采集

```bash
.venv/bin/python acquisition/hd1910_bam_record.py \
  --port COM5 --baud 1000000 --id 1 \
  --trajectory half_sine --trajectory-scale 0.15 \
  --duration 6 --sample-dt 0.02 \
  --kp 32 \
  --mass 0.05 --arm-mass 0.0117 --length 0.14 --vin 4.9 \
  --center-step 2075 \
  --logdir data_raw_hd1910/l140_m50
```

### 3. 批量采集

```bash
.venv/bin/python acquisition/hd1910_bam_all_record.py \
  --port COM5 --baud 1000000 --id 1 \
  --kps 8,16,32,64 \
  --mass 0.05 --arm-mass 0.0117 --length 0.14 --vin 4.9 \
  --center-step 2075 \
  --logdir data_raw_hd1910/l140_m50
```

### 4. 平铺原始日志

```bash
.venv/bin/python remote_bam_hook/flatten_hd1910_logs.py --src data_raw_hd1910 --dst raw_flat
```

### 5. 数据处理

```bash
export PYTHONPATH=/home/orangepi/wdm/superduck/hd1910_bam/remote_bam_hook
.venv/bin/python -m bam.process --logdir raw_flat --output processed
```

### 6. 拟合 m6

```bash
export PYTHONPATH=/home/orangepi/wdm/superduck/hd1910_bam/remote_bam_hook
.venv/bin/python -m bam.fit \
  --logdir processed \
  --actuator hd1910 \
  --model m6 \
  --trials 20000 \
  --validation_kp 64 \
  --output params/hd1910_m6.json
```

### 7. 导出真值与拟合对比图

```bash
export PYTHONPATH=/home/orangepi/wdm/superduck/hd1910_bam/remote_bam_hook
.venv/bin/python remote_bam_hook/export_bam_compare.py \
  --logdir processed \
  --actuator hd1910 \
  --params params/hd1910_m5.json params/hd1910_m6.json \
  --contains l140_m50 \
  --outdir compare_plots \
  --limit 3
```

## 维护建议

- 永远保留 `data_raw_hd1910/` 作为原始真值来源。
- `raw_flat/` 可以重建，不必当成唯一副本。
- 每次手动重跑 `bam.fit` 时，建议把输出文件名和日志文件名带上后缀，避免和上一轮混淆。
- 如果后面把 `m6.json` 接入训练仓，建议复制为带时间戳的备份文件。
