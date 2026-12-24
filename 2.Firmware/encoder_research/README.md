# 固定补偿采集固件

执行 python build_profile.py 20 只编译独立镜像。需要 GNU Arm、mingw32-make 和 Git。输出位于当前目录的 build/20，不自动下载或运行。请勿直接执行子目录的 build.py。

base 保存 20 A 正向版。profiles 中 10、30 和 Rev 只包含相对 base 改动的文件，由构建脚本在临时目录叠加。各版本基于 a014112 和 base.patch 构建，正式分支的新修改不会自动进入研究固件。host 保存采集用的协议源码和当时的镜像清单。重编会改变时间戳、提交号和镜像哈希，实际以本次构建输出的配套 image.json 为准。此目录不提供自动试转入口。

正向三个版本是固定芯片补偿的采集程序。反向 Rev 为跳变仅记录版，未上板。实验边界和离线验证见 3.Software/编码器研究/README.md。
