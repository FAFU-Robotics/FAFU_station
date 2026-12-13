# FAFU_station · 重构预览版

本仓库在客户 PC 上运行本机网页和运动进程，通过 USB 串口连接六轴机械臂及 M7 夹爪。[robot_station](robot_station/README.md) 包含仿真、手动控制、示教、轨迹和程序工作台。[fafu_arm_sdk](fafu_arm_sdk/README.md) 是独立 Git 子模块，提供原生协议、C++ 控制器、Python 绑定及 SDK。

[下载重构预览版 v2.0.0-refactor.1](https://github.com/FAFU-Robotics/FAFU_station/releases/tag/v2.0.0-refactor.1) · [下载主线稳定版 v1.7.2](https://github.com/FAFU-Robotics/FAFU_station/releases/tag/v1.7.2)

此分支供离线仿真与评估。重构后的控制链尚未通过真机台架验收。网页、运动进程、Python SDK 与原生扩展需要配套使用。

| 系统 | 预览版文件 |
| --- | --- |
| Windows x64 | [FAFU_station-refactor.exe](https://github.com/FAFU-Robotics/FAFU_station/releases/download/v2.0.0-refactor.1/FAFU_station-refactor.exe) |
| Ubuntu x86_64 | [FAFU_station-refactor-x86_64.AppImage](https://github.com/FAFU-Robotics/FAFU_station/releases/download/v2.0.0-refactor.1/FAFU_station-refactor-x86_64.AppImage) |

预览版使用独立的安装和数据目录，不会自动导入稳定版录制。请先退出已运行的站控服务，两版共用本机端口和运动进程锁。

## 下载重构分支与配套 SDK

在新目录中执行以下命令，一次下载站控和匹配的 SDK 源码。GitHub 的 **Download ZIP** 不包含子模块内容。

```powershell
git clone --branch FAFU_station-refactor --recurse-submodules https://github.com/FAFU-Robotics/FAFU_station.git
Set-Location FAFU_station
git submodule status --recursive
```

重构分支从[个人 SDK 副本](https://github.com/DaHanWangChao666/fafu_arm_sdk/tree/FAFU_station-refactor)检出站控记录的固定提交。站控 `main` 继续引用[官方 SDK](https://github.com/FAFU-Robotics/fafu_arm_sdk)。如果已有其他分支的工作目录，建议在另一位置单独克隆，避免沿用旧的子模块地址或覆盖本地修改。

## 离线开始

在仓库根目录操作。Windows x64 使用 CPython 3.10 或 3.12。Linux x86_64 的打包环境是 Ubuntu 22.04 和 CPython 3.10。源码环境建议使用独立虚拟环境。

```powershell
python -m pip install -r robot_station/requirements.txt -r fafu_arm_sdk/fafu_robot_python/requirements.txt
Set-Location robot_station
$env:STATION_ALLOW_LIVE_ARM = "0"
python scripts/verify_sim_arm.py
python run_station.py --arm sim --camera mock
```

在 Linux 进入 `robot_station` 后执行 `STATION_ALLOW_LIVE_ARM=0 python3 run_station.py --arm sim --camera mock`。默认地址为 [本机控制页](http://127.0.0.1:9400/)。先确认设备是本机仿真，再在页面单独使能。参阅[工作台与脚本说明](robot_station/docs/PROGRAMMING.md)。

## 配套 SDK

已克隆重构分支但尚未初始化 SDK 时，在仓库根目录执行 `git submodule update --init --recursive`。已在子模块里开发时，先核对分支、未提交的修改和目标提交。不要用跟随上游分支的更新代替项目记录的版本。

源码默认加载同一检出中的子模块。Windows 需要重建时，在仓库根目录运行 `robot_station\scripts\rebuild_fafu_motor.bat`，使用 VS 2022 C++ 工具和 CMake。可用 `STATION_PYTHON` 指定解释器。Linux 见 [SDK 构建说明](fafu_arm_sdk/fafu_robot_cpp/linux/README.md)。

在 `robot_station` 目录运行 `python -m robot_station.sdk_loader` 可核对已加载扩展、串口库、配置、轴号、接口版本和哈希。此检查不开串口。当前原生接口要求 `FEEDBACK_API=3`、`CONFIG_API=3` 和 `CONTROL_API=6`，Python 控制器 `SDK_API=4`。构建内存设备模块后，用 `python scripts/check_offline.py` 进行隔离回归。测试依赖与分组方法见[站控验收](robot_station/README.md#离线验收)。SDK 示例中包含能驱动设备的脚本，离线验证只运行 SDK 文档列出的离线套件。

## 维护入口

- [站控规格与故障响应](robot_station/docs/SPEC.md)说明命令授权、反馈时效、作业准入和停止条件。
- [安装与维护](robot_station/docs/使用说明.md)列出数据位置、版本检查和离线流程。
- [SDK 技术说明](fafu_arm_sdk/技术文档.md)说明配置、协议、分轴回读与 Python / C++ 差异。
- [Windows 使用说明](robot_station/docs/客户使用说明.md)和 [Ubuntu 使用说明](robot_station/docs/客户使用说明-linux.md)供操作员在匹配版本上使用。

## 操作边界

软件急停请求、驱动模式回读、机械停止和载荷保持是不同的结果。不要用拔 USB、关闭网页、程序结束或反馈丢失判断设备已停。物理急停、制动和负载条件须独立确认。夹爪闭合到角度不证明已抓到物体。要求持物确认的作业需要独立证据，当前真机接口未提供该信号。
