# B 编码器校准研究

本目录对应 codex/encoder-research。正式应用在 main，芯片内部校准工装在 codex/encoder-fixture。三者共用 Git 对象库。不要单独删除主目录的 .git。

## 离线回放

在本目录执行 python -B replay.py，需要 GCC、NumPy 和 Matplotlib。脚本编译 b_lut.c，分别回放 128 点单圈表和 128×16 二维表，再验证反转跳变记录并生成 scores.csv、B-compare.png 和 reverse-stop.png。不会访问调试器。records 是本机数据副本，不提交到 Git。换机时从工装 records 中复制 FixedB10_242、FixedB20_242、FixedB30_242、FixedB20rev_484 各自的 raw.bin 和 status.bin，保留子目录名。

## 试验边界

B 的芯片补偿开启，参考角来自强拖指令，包含跟转误差。每档正向 600 rpm，定角对齐后采集 242 圈，前 121 圈建表，后 121 圈验证。二维表使用从定角位置起算的累计 B 转角和 30.25 减速比，跨上电相位尚未解决。算法只用于研究，未接入正式换相。

反向 20 A 的历史记录在加速期因 B 连续跳数停机，未取得反向恒速数据。Rev 源码是之后将单步跳变改为仅记录的实验版本，仅做过编译和回放。整圈跟转、连续缺帧及电气保护仍在。不可把该版本当作已通过实机验证的程序。
