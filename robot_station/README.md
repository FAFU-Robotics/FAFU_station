# FAFU_station · 重构预览版

本机网页管理连接、手动控制、路点、示教轨迹及程序。网页通过本机运动进程访问机械臂。主界面的 3D 模型用于对照，不能代替实测反馈、工装检查或防碰撞验证。当前版本仅完成离线验证。

## 在开发机试用

从仓库根目录按[依赖说明](../README.md)准备 Python 环境，进入 `robot_station` 目录。以下命令采用本机仿真和假相机。Windows PowerShell 使用 `$env:STATION_ALLOW_LIVE_ARM = "0"`，Linux 使用 `export STATION_ALLOW_LIVE_ARM=0`。

```bash
python run_station.py --arm sim --camera mock
```

打开[控制页](http://127.0.0.1:9400/)，在「总览与连接」核对本机仿真、设备状态及反馈，单独点击使能。使用「手动控制」或「作业」进行操作。只看状态可打开 [/lab](http://127.0.0.1:9400/lab) 或运行 `python tools/status_panel.py`。

- 默认配置见 [station.example.yaml](configs/station.example.yaml)。`mock` 用于内部假臂测试。`sim` 使用本机模拟控制器。`fafu` 和 `auto` 表示串口目标，连接失败保留离线状态。USB 变化不会让串口和仿真互换。
- 站控默认只在本机提供服务。网页使用 `127.0.0.1:9400`，运动通道使用 `127.0.0.1:9470`。页面不提供远程登录鉴权。控制频率 100 Hz 是调度目标，普通 PC 无硬实时保证。
- `--no-browser` 不自动打开浏览器。`--service` 在站控已有实例时退出。`--web-only` 仅用于已有运动服务的情形。`--stop-idle` 只请求空闲站控退出，不启动新进程。`--replace` 需要旧服务满足退出条件。禁止依靠强杀进程、刷新页面或切换程序版本处置在途运动。
- 如提示协议不匹配，先处理现有设备与任务，确认全部窗口退出，配套更新网页、运动服务和 SDK，再重新启动。普通命令要求两段连接支持控制协议 2，使用当前设备会话和控制窗口。急停请求不依赖普通控制权。

## 设备与操作

| 环节 | 使用前需要知道的行为 |
| --- | --- |
| 选择目标 | 选定端口，明确连接，核对当前设备及每轴实测，再单独确认使能。切换目标前需要结束任务及断开。旧会话与其他窗口的命令不能接管在途动作。 |
| 手动运动 | 普通编辑只改变目标，按「发送位置」才启动。开启实时跟随后会连续更新，失去有效状态需重新明确开启。路点运动按本次动作编号和新反馈判断到达。 |
| 重力与录制 | 模型、关节、工具和单位需要与实际设备一致。Gravity 使用重力补偿，Gra+Fri 还使用摩擦补偿。仿真滑条示教要先开启仿真拖动。拖臂和软件录制的控制模式不同。 |
| 回放与作业 | 执行前验证路径、衔接、设备、速度与夹爪通道。接近起点、回放末帧、独立夹爪动作各有确认条件。程序暂停等待停止确认。是否可以继续取决于中断位置、设备和夹爪状态。详见[执行与故障处理](docs/PROGRAMMING.md#执行)。 |
| 急停 | 软件锁存撤销普通写入，站控另行请求并核验逐轴 BRAKE。网页优先走独立急停连接，失败时尝试普通命令连接。若均不可用，界面显示待确认。受理应答不保证停止或保持负载。锁存期间不能回零。解除不会自动使能、续播或重发旧目标。 |
| 反馈异常 | 过期、失联、部分模式确认、在途取消不确定都可能禁止继续。保留动作编号、设备状态和诊断。不要用拔线、关闭网页或驱动状态名推断机械停止及负载支撑。 |

### 真机入口和限制

此分支没有完成真机、负载、制动及驱动掉线响应验收。接入实物前需独立确认设备身份、限位与负载、硬件急停、支撑和现场条件。网页急停依赖软件和通信链路。

源码默认关闭真机访问。`STATION_ALLOW_LIVE_ARM=1` 允许访问串口。普通运动还需要 `arm_allow_motion: true` 或 `--allow-motion` 和本次明确使能。`arm_connect_on_start` 默认关闭，明确开启也不自动使能。`启动真机.bat` 与 `启动真机.sh` 是带真机权限的启动器。离线开发使用上面的仿真命令。

## SDK 自检与打包

Windows x64 源码支持 Python 3.10 / 3.12，须配套 `cp310` / `cp312` 扩展和 `serial_cmake.dll`。Linux x86_64 需要对应的 `fafu_motor*.so` 和 `libserial_cmake.so`。源码优先使用同一检出的 SDK，可配置 `arm_sdk` 或 `FAFU_ARM_SDK`。便携运行时限制在安装目录内。

```bash
python -m robot_station.sdk_loader
```

该自检只载入 SDK 并解析配置，输出实际路径、ABI、接口与 SHA-256。当前要求 `FEEDBACK_API=3`、`CONFIG_API=3`、`CONTROL_API=6`、`SDK_API=4`，版本约束见 [sdk_contract.py](robot_station/sdk_contract.py)。含 M7 的配置必须明确声明 `gripper_max_torque_raw`。字段名错误不会回退到默认值。`start_live_arm.bat --check-python` 和 `bash 启动真机.sh --check-python` 可检查启动器选择的解释器。加载过旧模块后应退出进程再检查。

| 平台 | 构建与说明 | 目标产物 |
| --- | --- | --- |
| Windows x64 | [私有 Python 3.10 和单文件打包](packaging/windows/README.md) · [客户说明](docs/客户使用说明.md) | `dist/FAFU_station-refactor.exe` |
| Ubuntu 22.04 x86_64 | [AppImage 构建](packaging/linux/README.md) · [客户说明](docs/客户使用说明-linux.md) | `dist/FAFU_station-refactor-x86_64.AppImage` |

## 离线验收

统一入口会创建空的临时录制目录，复制六份随包模型，清除继承的设备和便携路径，关闭真机、自动重连与自动开网页。它按固定清单运行 SDK 测试，只有站控自己的 `tests` 目录使用自动发现。**不要在整个项目或 SDK 测试目录运行自动发现**，其中还包含设备调试和实际运动程序。

使用同一个 Python 环境完成构建和验证。离线套件需要 NumPy、PyYAML、websockets，构建还需要 CMake、C++ 编译器和 pybind11。先到 SDK 的 `fafu_robot_cpp` 目录，Windows 执行 `.\build.ps1 -Python python -OfflineTests`，Linux 执行 `bash linux/build.sh --python python3 --offline-tests --no-examples`。构建会更新对应 ABI 的开发扩展和串口库。回到 `robot_station` 后执行以下命令。

```shell
python scripts/check_offline.py --list
python scripts/check_offline.py
```

`--list` 只打印命令。完整运行依次检查 CTest、实载接口、SDK、站控和合成五步作业，任一组失败即返回非零。要单跑一组，可用 `--suite native`、`--suite sdk`、`--suite station` 或 `--suite job`。每次都会打印当前 SDK 的路径、ABI、版本和摘要。部分测试会开本机回环端口。浏览器交互需要 Node.js 和 Chrome、Edge 或 Chromium。可选依赖缺失时应核对 `skipped` 的原因，不能将它计入通过数。

Windows 按 ABI 查找 `build-cp310/bin/Release` 或 `build-cp312/bin/Release`。Linux 优先查找 `build_linux/bin`。内存串口模块只用于测试，详见 [C++ 说明](../fafu_arm_sdk/fafu_robot_cpp/README.md)。若已安装 Pinocchio，可用 `python -m unittest tests.test_control_data tests.test_fafu_kin tests.test_fafu_dyn -v` 核对模型计算。

### 复查五步夹爪作业

构建离线测试模块后，在 `robot_station` 下执行。第一条只用临时合成轨迹。第二条读取指定录制目录及其 `workspace/programs` 中的程序，拷贝到临时目录再运行。程序名不带扩展名，保留原文件。以下示例使用 PowerShell。

```powershell
python -B -X utf8 scripts/check_gripper_job.py --offline --case all
python -B -X utf8 scripts/check_gripper_job.py --offline --case all --recordings .\recordings --program 程序_1
```

[检查脚本](scripts/check_gripper_job.py) 针对回放、开爪、等待、闭合、再回放这一顺序。两条路径须有完整平坦的 M7 采样，开合 effort 均为 300，等待至少 0.5 秒，不带独立持物要求。固定使用 `fafu_baseV2.urdf` 副本、100 Hz、六轴和 M7 内存设备，每次限时 90 秒。记录输入摘要、实载扩展、事件序列及 M7 帧，正常时检查到角确认早于第五步。故障时检查第五步未分发且后续关节目标不偏离等待起点。内存设备不模拟真实负载、制动和抓取。

省略 `--case` 只核对正常场景。单一故障可选 `offline_before`、`offline_after`、`position_only`、`stalled`、`preloaded`、`contact`、`timeout` 或 `write_error`。`--case all` 顺序执行九种场景，任一异常都会返回非零退出码。预期的故障会显示在结果的 `error` 字段。

更多细节见[规格](docs/SPEC.md)、[交付和维护](docs/使用说明.md)与[程序工作台](docs/PROGRAMMING.md)。日常诊断可按运行编号从录制目录的 `workspace/diagnostics/control-YYYYMMDD.jsonl` 查找。诊断队列允许丢弃，记录缺失不能证明动作未发生。
