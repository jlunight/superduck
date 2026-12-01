# 快速上手：让机器人站立和行走

两人操作：一人在电脑前，一人在机器人旁保护。把 10.31.0.102 换成机器人板的实际地址。

## 开始之前

1. 电池充满：静态电压 7.6 V 以上。电池插头插到底（摔倒时容易脱落）。
2. 机器人双脚站在地面上，保护人用手轻轻扶住腋下，不要抬离地面。
3. Radxa 由排针 5 V 供电，FE-URT-1 的总线线缆接在头部偏航舵机上，串口接到第 16/18 脚。
4. 电脑上已安装 `sshpass`，并已解压本目录。

## 第 1 步：把软件装到机器人上（首次使用，以及每次断电之后）

```
./install.sh 10.31.0.102
```

等待出现 `installed and verified: scripts, runtime and calibration web files match` 和 `/dev/ttyS4 present`。
如果提示 `/dev/ttyS4 missing`，在 Radxa 的 `/boot/armbianEnv.txt` 中加入
`overlays=rk3568-uart4-m1`，重启后再运行一次安装脚本。

## 第 2 步：检查舵机是否应答（不会动）

```
ssh orangepi@10.31.0.102 python3 ~/robot/scan_bus.py /dev/ttyS4 300
```

应看到 `15/15 servos, IMU board present` 和 `missing 0/4500`。如果缺少舵机，先检查接线再继续。

## 第 3 步：站立 10 秒

先告诉保护人："上扭矩，回到初始姿态，然后站立 10 秒"。然后执行：

```
ssh orangepi@10.31.0.102 'sh ~/robot/stand_test.sh walk-p3 S1 10'
```

过程：舵机上力，机器人在 2 秒内起身到初始姿态，站立策略运行 10 秒，然后回到初始姿态并保持。

查看汇总行。正常：`target change per tick` 在 1 到 3 度之间，`trunk tilt` 小于 5 度，
`bus errors 0`，`falls detected 0`。异常：每拍 30 度以上，或腿部明显抖动。
出现异常就停下，看"出现问题时"。

之后 robotd 会继续保持初始姿态，`guard.sh` 监视温度和电池 10 分钟。让机器人松弛（掉力）：

```
ssh orangepi@10.31.0.102 '~/robot/robotctl --robot-socket /tmp/robotd.sock robot relax --yes'
```

（掉力后机器人会瘫倒，要扶住。）

## 第 4 步：行走 5 秒

机器人仍在第 3 步的初始姿态保持中。告诉保护人："向前走 5 秒"。

```
ssh orangepi@10.31.0.102 'cd ~/robot && python3 walk_run.py 0.3 5'
```

过程：先站 1 秒，然后小步快走 5 秒，停下，站 2 秒，回到初始姿态并保持。
走得慢且会转弯，这是该策略的正常表现。

要走更久，把 `5` 改成 `10`。速度保持 `0.3`。

## 第 5 步：结束

保护人承担机器人重量后执行：

```
ssh orangepi@10.31.0.102 '~/robot/robotctl --robot-socket /tmp/robotd.sock robot relax --yes'
```

舵机松弛，机器人瘫下。然后断电。

## 出现问题时

- **站立时抖动或乱动**：先松弛（第 5 步）。确认配置是 `robotd-walk-p3.toml`（gain 100）。不要用更高的增益。
- **摔倒**：松弛，检查电池插头，断电重启，重新运行 `install.sh`（断电可能损坏板上文件），从第 2 步开始。
- **`robot init` 报 "torque true on 20"**：脚本会自动重试 3 次。仍失败则检查 20 号舵机的线缆和 IMU 板的接插件。
- **ssh 连不上**：板子断电了。检查电池插头。
- **电机超过 55 °C 或电池低于 5.6 V**：守护脚本会自动让机器人松弛。等待降温，给电池充电。

## 禁止事项

- 双脚离地运行策略。每一步都会越来越大，直到撞到关节极限。
- 把配置里的增益调到 100 以上。
- robotd 运行时用其他程序打开 `/dev/ttyS4`。
