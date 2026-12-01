#!/bin/sh
# install.sh <board-ip> [用户名] [密码]
# 把 board/ 复制到机器人板的 ~/robot，并用 md5 校验每个文件。
# 默认账号 orangepi/orangepi（Orange Pi 板）；Radxa 板请显式传入 kp admin。
# 电脑上需要 sshpass。更新程序时运行；安装前需停止 robotd 和 guard.sh。
set -e
IP="${1:?usage: install.sh <radxa-ip> [user] [password]}"
USER="${2:-orangepi}"; PASS="${3:-orangepi}"
HERE="$(cd "$(dirname "$0")" && pwd)"
SSH="sshpass -p $PASS ssh -o PubkeyAuthentication=no -o IdentitiesOnly=yes -o IdentityAgent=none -o ConnectTimeout=10"
# OpenSSH 9+ scp 默认使用 SFTP；部分板端 SSH 服务未启用该子系统。
# -O 使用远端已有的 scp 命令，文件、目录上传都不依赖 SFTP。
SCP="sshpass -p $PASS scp -O -o PubkeyAuthentication=no -o IdentitiesOnly=yes -o IdentityAgent=none"

$SSH "$USER@$IP" '
set -eu
if pgrep -x robotd >/dev/null || pgrep -x guard.sh >/dev/null || pgrep -f "[c]alibration_web.py" >/dev/null; then
    echo "请先扶稳机器人，停止动作程序、网页校准服务、robotd 和 guard.sh，再重新安装。" >&2
    exit 1
fi
if [ -d "$HOME/robot" ]; then
    saved="$HOME/robot-backup-$(date +%Y%m%d-%H%M%S)-$$"
    cp -a "$HOME/robot" "$saved"
    echo "安装前备份：$saved"
fi
mkdir -p "$HOME/robot/lib" "$HOME/robot/policies" "$HOME/robot/exp"
'
cd "$HERE/board"
$SCP robotd robotctl calibration.toml robotd-walk-p3.toml run.sh guard.sh stand_test.sh stand_run.py robot_ready.py walk_run.py watch.py rpc.py scan_bus.py zero_pose.py ZERO_POSE.md calibrate_zero.py calibrate_control.py CALIBRATE_ZERO.md walk_record.py WALK_RECORD.md imu_direction_check.py calibrate_imu.py IMU_CALIBRATION.md calibration_web.py calibrate-web.sh CALIBRATION_WEB.md STAND_WALK.md stand_walk.py stand-walk.sh robotd-stand-walk.toml set_policy.py record_joint_ranges.py roulade_capture.py "$USER@$IP:~/robot/"
$SCP -r calibration-web "$USER@$IP:~/robot/"
$SCP lib/libonnxruntime.so.1.28.0 "$USER@$IP:~/robot/lib/"
$SCP policies/*.onnx "$USER@$IP:~/robot/policies/"
$SSH "$USER@$IP" 'cd ~/robot && chmod +x robotd robotctl run.sh guard.sh stand_test.sh calibrate-web.sh stand-walk.sh set_policy.py record_joint_ranges.py roulade_capture.py && ln -sf libonnxruntime.so.1.28.0 lib/libonnxruntime.so && cp scan_bus.py ~/scan_bus.py && sync'

# 校验
(md5sum robotd robotctl calibration.toml robotd-walk-p3.toml run.sh guard.sh stand_test.sh stand_run.py robot_ready.py walk_run.py watch.py rpc.py scan_bus.py zero_pose.py ZERO_POSE.md calibrate_zero.py calibrate_control.py CALIBRATE_ZERO.md walk_record.py WALK_RECORD.md imu_direction_check.py calibrate_imu.py IMU_CALIBRATION.md calibration_web.py calibrate-web.sh CALIBRATION_WEB.md STAND_WALK.md stand_walk.py stand-walk.sh robotd-stand-walk.toml set_policy.py record_joint_ranges.py roulade_capture.py lib/libonnxruntime.so.1.28.0 policies/2026-10-08_21-59-58_ground_pick.onnx policies/2026-10-15_22-09-48_superduck_stand_smooth-1.onnx policies/2026-10-15_22-09-48_superduck_stand_smooth.onnx policies/2026-10-26_21-53-17_microduck_stand.onnx policies/2026-11-10_21-44-45_ball_kick_right.onnx policies/2026-11-13_15-45-55_microduck_sitstand.onnx policies/2026-11-17_10-32-34_microduck_roulade.onnx policies/2026-11-20_15-44-12_velocity_swizzle.onnx policies/2026-11-20_18-12-38_roller_crouch.onnx policies/walk_p3.onnx; find calibration-web -type f -exec md5sum {} +) | sort -k2 > /tmp/handoff-local.md5
$SSH "$USER@$IP" 'cd ~/robot && (md5sum robotd robotctl calibration.toml robotd-walk-p3.toml run.sh guard.sh stand_test.sh stand_run.py robot_ready.py walk_run.py watch.py rpc.py scan_bus.py zero_pose.py ZERO_POSE.md calibrate_zero.py calibrate_control.py CALIBRATE_ZERO.md walk_record.py WALK_RECORD.md imu_direction_check.py calibrate_imu.py IMU_CALIBRATION.md calibration_web.py calibrate-web.sh CALIBRATION_WEB.md STAND_WALK.md stand_walk.py stand-walk.sh robotd-stand-walk.toml set_policy.py record_joint_ranges.py roulade_capture.py lib/libonnxruntime.so.1.28.0 policies/2026-10-08_21-59-58_ground_pick.onnx policies/2026-10-15_22-09-48_superduck_stand_smooth-1.onnx policies/2026-10-15_22-09-48_superduck_stand_smooth.onnx policies/2026-10-26_21-53-17_microduck_stand.onnx policies/2026-11-10_21-44-45_ball_kick_right.onnx policies/2026-11-13_15-45-55_microduck_sitstand.onnx policies/2026-11-17_10-32-34_microduck_roulade.onnx policies/2026-11-20_15-44-12_velocity_swizzle.onnx policies/2026-11-20_18-12-38_roller_crouch.onnx policies/walk_p3.onnx; find calibration-web -type f -exec md5sum {} +) | sort -k2' > /tmp/handoff-board.md5
if diff -q /tmp/handoff-local.md5 /tmp/handoff-board.md5 >/dev/null; then
    echo "installed and verified: scripts, runtime and calibration web files match on $IP"
else
    echo "MISMATCH after install:"; diff /tmp/handoff-local.md5 /tmp/handoff-board.md5; exit 1
fi
$SSH "$USER@$IP" 'ls /dev/ttyS4 >/dev/null 2>&1 && echo "/dev/ttyS4 present" || echo "WARNING: /dev/ttyS4 missing - check the UART/runtime overlay mapping and reboot"'
