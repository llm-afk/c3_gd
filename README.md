# C3 GD32C103CBT6 中空关节

本地单仓库，App、Boot 和 GD32 平台库一起提交。初始版本取自 C3 的 e1ef1cd、App 38af6cc 和 Boot 3e51c5a。原 N32 工程独立维护。

## 编译和验证

安装 Arm GNU Toolchain 15.3.Rel1、MinGW GCC、mingw32-make、Python 3 和 Git 并加入 PATH。在工程根目录执行下方命令。

```powershell
python -B 2.Firmware/gd/verify.py
```

也可在 c3_app 或 c3_boot 目录单独运行 mingw32-make。详见 [GD32 构建、诊断和分区](2.Firmware/gd/README.md)。

| 镜像 | 地址 | 文件 |
|---|---|---|
| Boot | 0x08000000 | 2.Firmware/c3_boot/build/gd/gd_boot.bin |
| App | 0x08002000 | 2.Firmware/c3_app/build/gd/gd_app.bin |

当前仅支持失能诊断，主轴磁环和双离轴融合待确认。不得混用 N32 的固件或升级包。3.Software 的通用仿真不能验证 GD32 板级时序，旧版仿真升级用例依赖 N32 测试镜像。

## 板级资料

[驱动器](1.Hardware/c3_drive_gd_v100.pdf) · [编码器底板](1.Hardware/c3-encoder-bottom-v100.pdf) · [编码器顶板](1.Hardware/c3-encoder-top-v100.pdf)

原 C3 仓库中保留的 N32 图纸、测试记录和工具仅用于对照。
