# HD1910 BAM Dataset Summary

## Current Status

- Data root directory: `data_raw_hd1910`
- Completed collection matrix: `4` arm lengths x `3` payloads = `12` groups
- Files per group: `16`
- Total file count: `192`
- Trajectories: `sin_time_square`, `sin_sin`, `up_and_down`, `lift_and_drop`
- Kp sweep: `8`, `16`, `32`, `64`
- Supply voltage: `4.9 V`

## Group Details

| Directory | File Count | Arm Length m | Payload kg | Arm Mass kg | center_step |
| --- | ---: | ---: | ---: | ---: | ---: |
| `l100_m30` | 16 | 0.10 | 0.0305 | 0.0101 | 2044 |
| `l100_m50` | 16 | 0.10 | 0.0503 | 0.0101 | 2042 |
| `l100_m80` | 16 | 0.10 | 0.0804 | 0.0101 | 2043 |
| `l120_m30` | 16 | 0.12 | 0.0305 | 0.0106 | 2041 |
| `l120_m50` | 16 | 0.12 | 0.0503 | 0.0106 | 2040 |
| `l120_m80` | 16 | 0.12 | 0.0804 | 0.0106 | 2041 |
| `l140_m30` | 16 | 0.14 | 0.0305 | 0.0116 | 2020 |
| `l140_m50` | 16 | 0.14 | 0.0503 | 0.0116 | 2019 |
| `l140_m80` | 16 | 0.14 | 0.0804 | 0.0116 | 2020 |
| `l150_m30` | 16 | 0.15 | 0.0305 | 0.0117 | 2044 |
| `l150_m50` | 16 | 0.15 | 0.0503 | 0.0117 | 2043 |
| `l150_m80` | 16 | 0.15 | 0.0804 | 0.0117 | 2041 |

## Log Structure

Top-level fields in each JSON file:

- `mass`
- `arm_mass`
- `length`
- `kp`
- `vin`
- `motor`
- `trajectory`
- `meta`
- `entries`

Fields inside `meta`:

- `port`
- `baud`
- `id`
- `center_step`
- `original_kp`
- `trajectory_scale`
- `position_scale_rad_per_step`
- `speed_scale_rad_per_s_per_unit`

Fields inside each sample of `entries`:

- `timestamp`
- `position`
- `speed`
- `load`
- `input_volts`
- `goal_position`
- `torque_enable`
- `temp`
- `position_raw`
- `speed_raw`
- `load_raw`
- `current_raw`

## Spot Check Conclusions

- Directory coverage is complete, with no missing groups
- Each group has the correct file count: `16`
- Spot-checked files contain about `257-258` samples each
- Spot-checked trajectory ranges are normal; both `goal_position` and `position` stay close to `[-1, 1] rad`
- Metadata is complete and ready for downstream conversion and fitting

## Suggested Next Steps

1. Freeze the current raw data and avoid overwriting existing group directories
2. Clone or prepare the `bam` repository
3. Add an `HD1910` import/adaptation layer so the current JSON logs can enter the BAM pipeline
4. Run one round of data conversion and visualization checks
5. Start `M1-M6` fitting
