# 2026-10-15：stand_test 初始化失败修复

## 原因与改动

`robot init` 打印 “standing up” 只表示命令已收到。原版 `robotd` 在型号寄存器读取或后续同步读取中，遇到有效帧前的额外字节就报 `Parsing error` / `Checksum error`。旧脚本不检查总线就绪，连续发送三次 init，并只显示含 torque 的日志，掩盖了实际错误。

- `robotd`：用交接包 microduck `2f87ace` 源码重建，仅修补 rustypot 1.6.0 的 V1 接收器。按 ID、预期长度、校验和识别有效帧，跳过杂字节及完整请求回显，支持分段和乱序同步应答；整个事务有截止时间，丢包/坏校验不会被当成成功。
- `run.sh` + `robot_ready.py`：等待实际控制循环和健康总线，连续三个有效样本后才成功。启动失败打印具体错误，结束本次启动的进程。前一次日志另存。
- `stand_test.sh`：只发一次 init，等待本次日志中的归位完成事件以及新鲜的总线/IMU状态。失败不启动模型；不再拿历史 HOME 日志当成这次成功。
- `stand_run.py`：传播监测程序的失败退出码；没有站立帧时返回失败。

此次没有改变模型、舵机增益、校准、动作范围、电压阈值。物理上为什么产生额外字节仍未确认。

## 使用

完整复制本目录到板子 `~/robot` 后，原命令不变：

```sh
sh ~/robot/stand_test.sh walk-p3 S1 10
```

**本次只修复并测试本地文件，没有部署到板子。** 正式实机试运行仍需人在旁保护。通过本地初始化测试不代表机器人已经可以稳定站立或行走。

若只同步修复文件，需要同时复制：

```text
robotd
run.sh
stand_test.sh
stand_run.py
robot_ready.py
```

上一级 `install.sh` 已补齐 `robot_ready.py` 的复制和MD5校验（当前共21项，含零位动作、零位采集、行走记录脚本和说明），并在安装前要求 `robotd`、`guard.sh` 已停止，自动备份整个 `~/robot`。这是全量部署，会使用本地的校准和配置覆盖板端同名文件。

`install.sh` 在board Git仓库之外，修改保存于 `native-fix/install-ready.patch`；当前父目录已应用此补丁，原安装器另存为 `install.sh.before-startup-fix`。

默认启动等待20秒、归位等待10秒；仅调整等待时间可用 `ROBOT_START_TIMEOUT` / `ROBOT_INIT_TIMEOUT`。这不是舵机动作范围或速度限制。

## 测试依据

1. rustypot 原有及新增测试共38项：分包、连续FF、请求回显、坏校验、错误长度、多个有效帧。
2. Python诊断与就绪检查12项。
3. 实际ARM64 robotd + QEMU + 本地PTY模拟舵机：5项端到端测试。通过原 `stand_test.sh walk-p3 S1 10` 入口，覆盖正常归位、每轮注入杂字节/回显/坏帧/分包/倒序应答、完全无应答、只有坏校验帧、下游策略程序失败。
4. 同一杂字节流，原二进制初始化失败，修复版成功。
5. 用目标板的glibc 2.35运行库在本地启动修复版，验证加载兼容。

端到端测试中的舵机、IMU是模拟数据；模型执行步骤用记录调用的替身，验证的是“允许何时进入策略”，没有验证真实模型平衡能力。任何串口写指令都只进入本地PTY。

运行测试：

```sh
ROBOTD_TEST_BINARY="$PWD/robotd" python3 -B -m unittest discover -s tests -v
```

需要本地 `qemu-aarch64-static` 和ARM64运行库，默认 `/usr/aarch64-linux-gnu`。可通过 `ROBOTD_TEST_SYSROOT` 指向别的运行库根目录。未指定 `ROBOTD_TEST_BINARY` 时，5项ARM端到端测试会明确显示跳过。

## 构建与回退

源码补丁与校验在 `native-fix/`；原始源码压缩包仍在上一级 `source/`。

```sh
python3 native-fix/prepare_source.py /tmp/microduck-sts-build
sh native-fix/build.sh /tmp/microduck-sts-build/microduck
```

需要Rust 1.89.0或兼容版本，以及原项目的cargo-zigbuild和Zig。默认按原项目glibc 2.31目标编译。也可设置 `BOARD_SYSROOT_LIB`，使用aarch64-linux-gnu-gcc链接目标板库。

本次已提交二进制采用后一方式，目标glibc最低2.35，与10.31.0.162一致。不能把该二进制直接用于glibc更低的板子；需要按2.31目标重新编译。

本次链接目录取自板子的 `/usr/lib/aarch64-linux-gnu`：`libc.so.6`、`libm.so.6`、`ld-linux-aarch64.so.1`、`libc_nonshared.a`、`libpthread.so.0`、`libdl.so.2`、`librt.so.1`、`libutil.so.1`，并创建对应 `.so` 链接。`libc.so` 的链接脚本为：

```text
GROUP ( libc.so.6 libc_nonshared.a AS_NEEDED ( ld-linux-aarch64.so.1 ) )
```

修复前代码与robotd保留在Git提交 `1af895f`。可将原二进制导出为另一个文件，不覆盖当前版：

```sh
git show 1af895f:robotd > robotd.before-sts-fix
chmod +x robotd.before-sts-fix
```

`native-fix/BUILD-INFO.json` 记录源码、原版和修复版SHA256及编译信息。
