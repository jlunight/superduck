# HD1910 BAM Workspace Guide

This directory is intended to keep `HD1910` data collection, preprocessing, fitting, and result inspection in a single workspace.

## Recommended Directory Layout

- `acquisition/`
  - Collection scripts and collection-side documentation
- `vendor/bam/`
  - Local copy of the BAM source code used by this workspace
- `.venv/`
  - Python virtual environment dedicated to this workspace
- `data_raw_hd1910/`
  - Raw collected data, organized by `arm length + payload`
- `raw_flat/`
  - Flattened copy of the raw logs for `bam.process`
- `processed/`
  - BAM-processed normalized logs
- `params/`
  - Fitted parameter files for `m1 ~ m6`
- `studies/`
  - Fitting logs
- `compare_plots/`
  - Ground-truth vs fitted comparison plots
- `remote_bam_hook/`
  - `HD1910` BAM adaptation hooks and helper scripts

## Collection Scripts

These scripts are stored in the workspace for consistency, but actual data collection usually runs on the machine connected to the serial bus:

- `feetech_ping_scan.py`
- `feetech_read_regs.py`
- `hd1910_measure_center_step.py`
- `hd1910_bam_record.py`
- `hd1910_bam_all_record.py`

## Common Commands

### 0. Initialize the Local Environment

```bash
python3.12 -m venv .venv
.venv/bin/pip install -U pip setuptools wheel
.venv/bin/pip install -e vendor/bam optuna cmaes wandb matplotlib pyserial
```

### 1. Measure the Mechanical Zero

```bash
.venv/bin/python acquisition/hd1910_measure_center_step.py --port COM5 --baud 1000000 --id 1 --samples 10 --interval 0.1
```

### 2. Record a Single Test Trajectory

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

### 3. Record a Full Batch

```bash
.venv/bin/python acquisition/hd1910_bam_all_record.py \
  --port COM5 --baud 1000000 --id 1 \
  --kps 8,16,32,64 \
  --mass 0.05 --arm-mass 0.0117 --length 0.14 --vin 4.9 \
  --center-step 2075 \
  --logdir data_raw_hd1910/l140_m50
```

### 4. Flatten the Raw Logs

```bash
.venv/bin/python remote_bam_hook/flatten_hd1910_logs.py --src data_raw_hd1910 --dst raw_flat
```

### 5. Run BAM Preprocessing

```bash
export PYTHONPATH=/home/orangepi/wdm/superduck/hd1910_bam/remote_bam_hook
.venv/bin/python -m bam.process --logdir raw_flat --output processed
```

### 6. Fit m6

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

### 7. Export Ground-Truth vs Fitted Comparison Plots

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

## Maintenance Notes

- Always keep `data_raw_hd1910/` as the source of truth for raw measurements.
- `raw_flat/` can be regenerated and does not need to be treated as the only copy.
- When rerunning `bam.fit` manually, use suffixed output and log filenames to avoid confusion with older runs.
- If `m6.json` is later consumed by a training repo, store a timestamped backup copy first.
