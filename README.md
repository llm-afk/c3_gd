# C3 关节驱动器

N32H473CEU8（Cortex-M4F @200 MHz）驱动器工程：双编码器（KTH7115）采样、20 kHz 电流环采样链路、FDCAN 通信与 FlashDB 参数存储。

## 目录

| 目录 | 内容 | 仓库 |
|---|---|---|
| `1.Hardware` | Altium 工程、原理图、PCB 图 | 本仓库 |
| `2.Firmware/c3_app` | 应用固件（FreeRTOS + 电机控制） | submodule → `llm-afk/c3_app` |
| `2.Firmware/c3_boot` | Boot 启动固件（完整 App 校验与暂存搬运） | submodule → `llm-afk/c3_boot` |
| `2.Firmware/tools` | 固件打包、镜像检查和离线回归 | 本仓库 |
| `3.Software` | [电机测试软件](3.Software/电机测试软件/README.md)与 [C3 台架仿真](3.Software/C3仿真/README.md) | 本仓库 |
| [4.Doc](4.Doc/README.md) | 硬件资料、架构评审与测试记录 | 本仓库 |

## 获取代码

```powershell
git clone --recurse-submodules git@github.com:llm-afk/c3.git
```

已 clone 后补充子模块：

```powershell
git submodule update --init --recursive  # 使用主仓库记录的固件版本
```

## 工具链

| 组件 | 版本 | 用途 |
|---|---|---|
| Arm GNU Toolchain (`arm-none-eabi-*`) | 15.3.rel1 | 交叉编译 |
| GNU Make | 4.x | 构建 |
| Python | 3.x | `2.Firmware/tools/package_bin.py` 生成固件尾包 |
| SEGGER J-Link 软件 | 9.42+ | 烧录与调试（`JLink.exe` / `JLink_x64.dll`） |

## 构建

在仓库根目录执行以下命令。两个 Makefile 均通过 `../tools/package_bin.py` 打包，请将 tools 与 c3_app、c3_boot 放在同一级目录。Windows 下可用 mingw32-make 替代 make。离线回归还需要主机 GCC。

```powershell
make -C 2.Firmware/c3_boot
make -C 2.Firmware/c3_app
python 2.Firmware/tools/inspect_bin.py 2.Firmware/c3_boot/build/c3_boot.bin
python 2.Firmware/tools/inspect_bin.py 2.Firmware/c3_app/build/c3_app.bin
```

`.bin` 尾部追加 39 字节：构建时间、Git SHA-1、8 字节包类型标记、CRC32。用 `2.Firmware/tools/inspect_bin.py` 可读出。

## Flash 分区（512 KiB，8 KiB 页）

| 地址范围 | 大小 | 角色 |
|---|---|---|
| `0x08000000-0x08008000` | 32 KiB | Boot |
| `0x08008000-0x08014000` | 48 KiB | 预留 |
| `0x08014000-0x08016000` | 8 KiB | 搬运请求页 |
| `0x08016000-0x08040000` | 168 KiB | App 运行区 |
| `0x08040000-0x0806A000` | 168 KiB | App 缓冲区 |
| `0x0806A000-0x08080000` | 88 KiB | `params`（FlashDB KV） |

## 烧录

通过 J-Link 写入各工程 `build` 目录中的 BIN，Boot 起始地址为 `0x08000000`，App 为 `0x08016000`。更新 App 时只写运行区，保留参数区。原 1.0.2 Boot 检查栈顶与复位向量后直接跳转。新版 Boot 每次启动都会检查完整 App 包及 CRC32，直接烧录须使用带尾包的 App BIN。新版 Boot 提供暂存搬运，具体兼容性及异常处理见 [Boot 说明](2.Firmware/c3_boot/README.md)。实板保留原 Boot，尚未完成搬运的硬件验证。

当前 [App](2.Firmware/c3_app/README.md) 上电后启动采样，功率桥保持关闭。主任务负责请求调度，Axis 负责快慢环计算。可在项目根目录运行 `python 2.Firmware/c3_app/tests/run.py` 做主机回归。

### 交互和验收

- [CAN 交互](2.Firmware/c3_app/README.md#can-交互) 说明临时 MC PDO5 和 SDO 使能、失能控制字。以下原台架验收记录对应旧固件。
- 在根目录运行 `python -B 2.Firmware/tools/verify_c3.py --compact` 构建 Boot 和 App，校验镜像、模拟升级并执行主机回归。输出在各工程的 `build/compact`。

- [系统验收记录](4.Doc/03_测试记录/C3_系统验收_20261215.md) 分开记录板上测量、恢复参数和离线回归。[实机回放](4.Doc/03_测试记录/C3_实机回放_20261215.html) 可在浏览器离线打开。
- 本工程包含两个固件子仓库。Boot 和 App 各自维护 `app/c3_image.c` 和 `app/c3_image.h`。修改升级格式后应运行跨工程搬运测试。工作区未提交的版本以实际 BIN 的 CRC32 和 SHA-256 识别，包尾 Git 哈希只标识构建时的 HEAD。

## 开发验收

[离线回归、只读采集及 T01～T16 台架清单](3.Software/验收/README.md)。在 `3.Software/验收` 执行 `python -B run.py --full`。

## 版本

三个仓库均在 `main` 开发。复现某次联调时，请检出主仓库对应提交后运行 `git submodule update --init --recursive`，恢复该次记录的 App 和 Boot。
