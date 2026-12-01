microduck-2f87ace.tar.gz     robotd、robotctl、duck-control、proto
microbox-723331e.tar.gz      机器人与执行器模型、训练封装、IMU 板固件
microduck_rl-299239e.tar.gz  训练任务、ROCm 兼容层
编译：在 microduck 目录执行 cargo board --bin robotd --bin robotctl。训练：train Mjlab-Velocity-Flat-Microbox ...；导出用 scripts/export.py。
