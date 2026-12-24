# 构建与测试

- python -B test_station.py 运行模拟备份、异常恢复、RTT 和三路组合测试，不连接探针。
- 在 2.Firmware/encoder_fixture 中运行 python -B build.py 依赖 Git、Arm GNU 工具链和 mingw32-make。临时导出 a014112 的 2.Firmware，应用 base.patch 和 extra 中所需的本地开发差异，再覆盖 fw 中的工装源文件。固件不加载 FlashDB，不启动 CAN 或参数任务。无需改写生产目录。保留完整 Git 历史。
- mock.c 用于 PC 端模拟寄存器、CRC、缺路、卡住、校准超时和跟转失败。
