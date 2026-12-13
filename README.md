# FAFU 机械臂站控

本仓库在客户 PC 上运行本机网页和运动进程，通过 USB 串口连接六轴机械臂及 M7 夹爪。[robot_station](robot_station/README.md) 包含仿真、手动控制、示教、轨迹和程序工作台。[fafu_arm_sdk](fafu_arm_sdk/README.md) 是独立 Git 子模块，提供原生协议、C++ 控制器、Python 绑定及 SDK。

当前检出包含控制链重构，尚未通过真机台架验收，也没有发布配套安装包。[v1.7.2](https://github.com/FAFU-Robotics/FAFU_station/releases/tag/v1.7.2) 是历史发布版。网页、运动进程、Python SDK 与原生扩展需要配套更新。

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

新克隆时使用 `git clone --recurse-submodules`。已有干净检出可用 `git submodule update --init --recursive` 初始化主仓库记录的提交。已在子模块里开发时，先核对分支、未提交的修改和目标提交。不要用跟随上游分支的更新代替项目记录的版本。本地尚未发布的提交需要取得对应的两个仓库才能复现。

源码默认加载同一检出中的子模块。Windows 需要重建时，在仓库根目录运行 `robot_station\scripts\rebuild_fafu_motor.bat`，使用 VS 2022 C++ 工具和 CMake。可用 `STATION_PYTHON` 指定解释器。Linux 见 [SDK 构建说明](fafu_arm_sdk/fafu_robot_cpp/linux/README.md)。

在 `robot_station` 目录运行 `python -m robot_station.sdk_loader` 可核对已加载扩展、串口库、配置、轴号、接口版本和哈希。此检查不开串口。当前原生接口要求 `FEEDBACK_API=3`、`CONFIG_API=3` 和 `CONTROL_API=6`，Python 控制器 `SDK_API=4`。构建内存设备模块后，用 `python scripts/check_offline.py` 进行隔离回归。测试依赖与分组方法见[站控验收](robot_station/README.md#离线验收)。SDK 示例中包含能驱动设备的脚本，离线验证只运行 SDK 文档列出的离线套件。

## 维护入口

- [站控规格与故障响应](robot_station/docs/SPEC.md)说明命令授权、反馈时效、作业准入和停止条件。
- [安装与维护](robot_station/docs/使用说明.md)列出数据位置、版本检查和离线流程。
- [SDK 技术说明](fafu_arm_sdk/技术文档.md)说明配置、协议、分轴回读与 Python / C++ 差异。
- [Windows 使用说明](robot_station/docs/客户使用说明.md)和 [Ubuntu 使用说明](robot_station/docs/客户使用说明-linux.md)供操作员在匹配版本上使用。

## 操作边界

软件急停请求、驱动模式回读、机械停止和载荷保持是不同的结果。不要用拔 USB、关闭网页、程序结束或反馈丢失判断设备已停。物理急停、制动和负载条件须独立确认。夹爪闭合到角度不证明已抓到物体。要求持物确认的作业需要独立证据，当前真机接口未提供该信号。
