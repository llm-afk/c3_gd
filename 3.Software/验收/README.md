# C3 开发验收

所有命令从 `3.Software/验收` 执行。使用 Windows Python 3.12、MinGW GCC、GNU Make 和 Arm GNU 工具链。Python 依赖见 requirements.txt，完整检查要求两个固件子模块、Git、可执行的 mingw32-make 或 make、arm-none-eabi-gcc 均就绪。J-Link 计划还调用本机 jlink-mcp 的 DWARF 解析模块，默认位于用户桌面。

## 离线执行

```powershell
python -m pip install -r requirements.txt
python -B run.py --full
python -B run.py --baseline results/<上一次通过的目录>
```

默认快速回归复用本地已有的两个 BIN，核对包尾提交和 CRC，跑接口测试和独立的 MCP 仿真。改过固件后用 --full 重编。完整流程还覆盖 Boot、FlashDB、界面、通信卡顿、独立台架、任务曲线和 IAP 恢复。结果按 UTC 建目录。允许工作区未提交，manifest 标记 dirty，同时记录源码摘要。Git 提交相同也要核对源码和镜像摘要。主机模型直接编译控制源码，BIN 用于 IAP，不是 MCU 指令模拟。

每步有独立进程和超时。失败即停止后续步骤，保留日志，manifest.status 记录失败。与实机无关的故障注入只在临时的模拟器及仿真上位机中进行。实际动作看 mcp_cycle.json，包含控制请求和反馈。校准和辨识期间检查实际收到的请求帧，禁止穿插 MIT 或 SDO。单项执行结果以各自日志为准，离线 PASS 不计作台架验收。

- config.json 为启动时读取的 38 个配置值，不含控制字和保存命令。
- pdo.csv 为各检查点前最多 512 行原始 PDO 的去重合集。seq 为上位机入缓存序号，不是 CAN 总线帧号。wave.svg 在窗口之间断开。
- points.csv 保存工况、反馈、编码器、扭矩、电源与各自时间戳。report.md 展示 14 个检查点。仿真检查台架与 PDO 的主机时间差不超过 100 ms，这个限值只用于排除陈旧快照。
- capture/ 为独立连续采集冒烟测试，默认一秒。metrics.json 用于再次比较，delta.csv 存本次减基线的逐点差值。不同模式、工况版本、参数或点集拒绝比较。单点变化不代表精度提升。

## 只读采集

```powershell
python -B record.py --mode simulation --pid 1234 --node 1 --seconds 10 --bench 500 --config
```

替换为已运行的上位机 PID。采集程序不启动上位机，不开 USB、SSH 或探针。允许明确指定 hardware，默认不发 SDO。--config 会逐项主动读 SDO，会刷新驱动器通信计时，不可用在断链试验。上位机正常连接后本身会发送 MIT 目标。记录程序不承担停机，结束录制也不改变电机状态。

接口由上位机 MCP 提供。session_snapshot 与 bench_snapshot 被动读取。read_parameter 需要 pid、node、mode、index。pdo_samples 首次读取最近最多 512 行，后续回传 stream、cursor。切换节点后旧游标失效，累计覆盖和链路覆盖分开报告。record.py 验证节点、模式、会话连续性和反馈新鲜度。要求台架时加 --bench，选路或仪表缺失会中止并保留不完整记录。采集目录中 firmware_verified=false，必须另核实板上版本。实机端没有使能、加载、改参数或清错入口。

现场平台通过 C3MotorBench_v1 共享内存转交快照，CH1 对应 50，CH2 对应 500。只接受平台已确认的选路。平台约每 100 ms 刷新，传感器原始采样率与镜像刷新率分开记录。bench.jsonl 里的 laptop_ns 与 PDO host_ns 采用同机单调时钟，表示接收时刻。ipc_ns 是工控机时钟，不能直接相减。WH6300 的 torque_raw 需核实量程、比例、符号和零点，不能当成 N·m。电源读数不能直接代替高速电功率测量。当前接口适合稳态检查，不用于瞬态相位、带宽或效率验收。

## J-Link 准备

```powershell
mingw32-make -C ../../2.Firmware/c3_app BUILD=build/bench_rtt PYTHON=python
python -B probe.py ../../2.Firmware/c3_app/build/bench_rtt/c3_app.elf results/probe.json
python -B probe.py capture.bin results/rtt.csv
python -B probe.py capture.csv results/hss.csv
```

probe.py 只生成请求和处理文件。默认 App 可用 HSS 计划，采集版另带 RTT 通道 1。必须用匹配在板镜像的 ELF，连接后替换 session_id，HSS 调用 J-Link MCP read，RTT 先打开通道，再用 channel capture。两种方式分别验证。计划目标 1 kHz、2 秒，吞吐、实际采样率和丢帧要看探针实测。HSS 12 个 RAM 标量跨多个地址，不保证原子快照。上位机 J-Link 图形页仍为预览。

采集版在慢环后用单写者非阻塞跳帧模式发送 C3R1。每帧 52 字节，小端，包含序号、20 kHz 快环计数、错误位图、PWM、位置、速度、力矩、母线、Iq 给定与实测和两路温度。序号空洞标 missing。允许首尾截断，帧内损坏或时钟回退中止。RTT device_us 从首条有效记录算起，HSS 保留探针 timestamp_us。若有两个独立共同事件，可加 --anchors 设备微秒1 主机纳秒1 设备微秒2 主机纳秒2，线性换算，区间外留空。不提供锚点时不推断同步。采集版需先测主任务时序裕量，默认固件不包含采集缓冲。

## T01～T16 验证顺序

实机项目均待现场确认。各阶段记录板号、电机编号、版本、夹具、传感器校准、限值、执行人和独立停机条件。先确认停机链路和量程，接入控制前核实方向。台架运动和加载需另定合适的工况及判据。异常时停止试验并按现场流程处理。不能由软件快照证明硬件实际关桥。

| 编号 | 项目 | 现有离线覆盖 | 现场条件及交付量 |
|---|---|---|---|
| T01 | 烧录启动 | 包校验、Boot 搬运、掉电恢复 | 失能，备份后记录 20 次复位、复位原因和 PWM 实测 |
| T02 | 静态采样 | 模型、采样及故障注入 | 失能，逐相均值、标准差、峰峰值、母线和温度参考 |
| T03 | 通信 | 多节点、断线、卡顿、换速率 | 独立总线，收发率、间隔分位数、重连时间、停机确认 |
| T04 | 保存 | 38 项读回、FlashDB 断电 | 失能，备份后按项改写、重启复核、恢复 |
| T05 | 校准 | 正反扫、结果、状态 | 机械脱开，重复记录电零点与误差表离散度 |
| T06 | 辨识 | 合成模型和波形 | 机械脱开，对照仪器记录 Rs、Ld、Lq、磁链及温度 |
| T07 | 标零 | 提交和重启 | 机械基准，重启前后偏差及回绕 |
| T08 | MIT | 启停、正反转、负载、制动 | 先零转矩，再受控低速，跟踪误差和残余输出 |
| T09 | 双编码器 | 回绕及不同齿比 | 统一坐标与时间，按方向报告最大误差、RMS 和错圈 |
| T10 | 摩擦 | 被动负载和摩擦模型 | 标定扭矩，区分台架空载损失和关节摩擦 |
| T11 | 电流环 | 离散模型、采样重建 | 另需快环同步采样，阶跃超调、稳定时间、扫频带宽 |
| T12 | 扭矩标定 | 插值和限幅 | 经标定传感器，双向多点拟合并留独立验证集 |
| T13 | 电角度与效率 | 角度扫描脚本 | 温度稳定、相同转速和输出力矩，实测功率和误差 |
| T14 | 温升与估阻 | 热模型、估阻 | 独立绕组温度参考，冷热启动、多工况，bit19 默认关闭 |
| T15 | 保护 | 故障注入、恢复 | 独立隔离和波形测量，核实 Break、关桥和不自启 |
| T16 | 老化 | 短时稳定性和记录 | 先完成保护验收，再定持续时间、停止门限、漂移和掉线统计 |
