# C3 电流环联合仿真

从 3.Software/C3仿真 目录执行。控制器 DLL 只链接正式 axis_current_loop.c、axis_misc.c 和 axis_defaults.c，未包含上层状态机、硬件保护和真实 CAN。仅供离线仿真。单进程只允许一个实例，每个工况重新初始化 PI。

## 本机已运行的 motulator 后端
使用 Python 3.12 和本机 MinGW UCRT64。专用环境位于 build/physics。重新安装用 python -m venv build/physics 和 build/physics/Scripts/python -m pip install -r cosim/requirements.txt。

```powershell
python cosim/build.py
./build/physics/Scripts/python.exe cosim/motor.py
./build/physics/Scripts/python.exe cosim/motor.py --match
python cosim/test_rpc.py
```

每次正式源码更新后应重编 DLL。结果在 results/motulator.csv 和 results/motulator_matched.csv。前者固定指令 ±40 A，后者以模型真实转子转矩为反馈在前 45 ms 调整给定，随后保持，验收误差 0.001 N·m。仿真 75 ms，最后 25 ms 采用梯形积分算平均功率。符号为估计电角度减真实电角度。正反转同时改变转矩方向。机械速度按理想 24:1 反推转子 ±360 rpm。电流环 20 kHz、48 V、平均逆变器、恒速外拖、线性 PMSM，理想传感器。物理参数固定取自当前默认值，未随 DLL 热更新。16 极对、45.8 mΩ、46.7/48.5 µH、磁链 0.00525 Wb。

电机效率 = 转子机械功率均值 / 电机交流输入功率均值。铜耗 = 1.5 Rs × mean(Id²+Iq²)。仅铜耗模型，未建铁耗、机械损耗、器件损耗和齿轮箱。5.04 N·m 是模型电机转子转矩，不能当作减速器输出转矩。不得将结果与原仿真暂定的 1 N·m/A 映射混用。模型依据为线性磁链和电感，需实测后校正。正式固件零点未修改。

## PLECS Standalone 后端（待本体联调）

当前没有 .plecs 工程或授权运行环境。DLL 根据 [公开 DLL 接口](https://docs.plexim.com/plecs/latest/components-by-category/dll/) 编译。安装后可传 include/plecs 目录给 build.py 以使用厂商 DllHeader.h 重编。模型连接约定如下。

1. 建立 48 V 直流源、三相逆变器、PMSM、恒速机械源、直流侧电流和电压测量。参数如上，转子速度变量 rotor_rad_s。定义模型变量 iq_ref、bias_deg、rotor_rad_s，初值 40、0、37.69911184。
2. DLL 模块指定 build/c3_foc.dll，离散周期 50e-6 秒，参数向量 [bias_deg]。8 路输入按 ia、ib、ic（A，流入电机为正）、Vdc（V）、转子电角度（rad）、电角速度（rad/s）、Id 给定 0、Iq 给定 iq_ref 排列。5 路输出为三相上桥占空比、估计坐标系 Id 和 Iq。采用一拍延迟驱动平均逆变器，避免代数环。每个采样时间点只调用一次。
3. 顶层四个标量输出依次为转子电磁转矩 N·m、转子机械角速度 rad/s、直流电压 V、直流输入电流 A。仿真至少 75 ms。启用本机 [RPC](https://docs.plexim.com/plecs/latest/scripting/)，运行 python cosim/plecs_rpc.py 模型路径.plecs --port 1080。模型名与文件名一致，逐次运行 14 点并输出 results/plecs.csv。脚本不会关闭未保存的模型。
4. test_rpc.py 仅验证本机 XML-RPC 调用及功率统计，未替代 PLECS。drive_pct 为直流到转子的效率，含建模的逆变器损耗时不能直接等同于 motor_pct。
