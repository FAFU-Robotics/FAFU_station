# Windows 独立包验收

对每份候选包分别记录主仓库和 SDK 提交、未提交差异、构建命令、系统版本、整包与载荷 SHA-256、实载 Python / 扩展 / 配置及验收日志。每项填写通过、失败、未执行或不适用，并附证据。以下空框是检查单。

## A. 开发机离线校验

- [ ] 按 [构建说明](README.md) 从空目录生成目录版、外层文件和 `BUILD_MANIFEST.json`。私有 Python 3.10 x64 在隔离的 PATH 中可导入站控依赖。核对 `verify_portable.ps1` 报告的实际 SDK 与包内扩展。
- [ ] 分别核对页脚、实际 ZIP 字节、整包和 `app\BUILD_ASSETS.json`。用临时副本验证替换扩展、缺配置、修改资源、损坏载荷、错配运行目录与单文件均被拒绝。确认不含开发机录制、站点设置、用户模型、测试串口模块和凭据。
- [ ] 在 `robot_station` 运行 `python -B -m unittest tests.test_single_exe tests.test_portable tests.test_package_assets -v`。记录编译器、文件锁、回滚和卸载用例的实际结果和跳过项。

## B. 干净 Windows 10 / 11 x64

- [ ] 在没有开发环境和系统 Python 的独立用户配置中，先不接设备。仅复制外层 exe。核对启动器对 WebView2、VC++ 运行库与串口缺失的提示，确认没有永久写入系统 PATH。
- [ ] 检查安装位置、快捷方式、私有进程路径、页面版本、后端身份。打开窗口不会开始作业、自动使能或自动切换 USB。第二次打开不会重复解包或创建第二个控制后端。
- [ ] 显式选择仿真，录制、回放、编辑路点和保存程序。新开窗口时检查所有权和旧版本冲突提示。关窗再开核对作业状态，验证 `--stop-idle` 拒绝忙碌服务，空闲退出后端口释放。

## C. 更新、失败恢复与卸载

- [ ] 使用测试资料，在操作前后核对录制、程序、路点、设置、根目录非程序文件的名称和哈希。服务仍运行、原生扩展被锁、目录不可识别、目录链接或旧版资料混入程序树时中止，不应终止设备进程。
- [ ] 注入复制失败，确认旧版仍可用或能定位保留的备份与错误日志。更新成功后核对版本、SDK、模型以及工作资料。测试目录安装与单文件安装。
- [ ] 空闲退出后运行 `Uninstall.bat`。取消时文件不变，确认时只移除被管理的程序和指向本安装的快捷方式。验证资料仍在并能由重装版本读取。

## D. 单独记录的设备验收

- [ ] 真机、相机、急停和负载验证均需另行授权、具体台架与现场负责人。登记设备、固件、驱动、工具和负载。区分连接、逐轴反馈、使能、M7 独立确认、断连处理和恢复后重新授权。
- [ ] 用设备实测记录核对动作、制动和持物结果。软件包预检、仿真窗、ACK 和旧版本记录均不能填作本版本硬件通过。

---

<details>
<summary>历史证据 · v1.6.1，仅供版本追溯</summary>

以下内容保留当时的实测和判断。旧版 USB、后台退出与整目录删除的处理已变更。请使用上方检查单与当前卸载脚本，勿照搬旧步骤。

### 2026-09-19 旧构建

| 项 | 值 |
|----|----|
| 日期 | 2026-09-19 18:44:36 |
| 版本 | 1.6.1 |
| SHA-256 | `90E4575E03DF1C43CC771A742EA16AEEA750B8CB0EC45DD50102D0FF0337E17D` |
| 大小 | 54.4 MB（57080757 字节） |
| payload SHA-256 | `9B4E9E86D049A0E663F14B77B263189E896E2E5404448E5000AF1A64AC114F15`（与 exe 哈希不同） |
| SDK | 已打进 `app\vendor\fafu_arm_sdk`（含 `fafu_motor.cp310-win_amd64.pyd`） |
| 页脚 | `FAFUEXE1` 校验通过（zip 54.3 MB，stub 95.5 KB） |
| 本机手测 A | 通过：`build_portable.ps1` 成功；私有 Python 可 `import websockets, yaml, numpy, webview, pyrealsense2`；`import_fafu_sdk` 载入 cp310 `fafu_motor`；无 `PUT_SDK_HERE.txt`；`vcruntime140.dll` 在 `runtime\python310\` |
| 干净机手测 B–F | 见下方「2026-09-19 本轮验证」。 |

未签名的 exe 在客户机上出现 SmartScreen 是预期行为，不是打包失败。

### 2026-09-19 原验证记录

自动化：`python -m unittest tests.test_single_exe tests.test_portable tests.test_usb_watch tests.test_station_launch -v` → **82 tests OK**。

### B. 本机双击外层 exe（开发机，非干净 VM）

通过（进程与运行时均来自 `%LOCALAPPDATA%\FAFUArmStation`，不依赖系统 Python）：

- [x] 只启动 `dist\FAFUArmStation.exe`；解压到 `%LOCALAPPDATA%\FAFUArmStation`
- [x] 启动窗 + 控制页：`fafu-station-app.log` 写 `control page loaded`；`GET http://127.0.0.1:9400/` 200，页面含 `#app`
- [x] 桌面快捷方式 `FAFUArmStation.lnk` 目标为 `%LOCALAPPDATA%\FAFUArmStation\FAFUArmStation.exe`
- [x] `/api/info`：`arm=sim`、`live_serial_allowed=true`、`dyn_ready=true`、`boot_rev=378eb40b1d62`
- [x] 二次启动：`bundle stamp matches, skip unpack`（约 0 秒，不再解压）
- [x] 预检：`preflight webview2=True vcruntime=True com=COM3,COM4`
- [x] PATH 剥离后，安装目录内 `python.exe` 仍可 `import websockets, yaml, numpy, webview, pyrealsense2`

未做：独立「未装 Python 的 Windows VM」、客户机 SmartScreen 点击路径。本机已装 Python / WebView2，不能替代干净机。

### C. 真机 USB

未通过（本机没有机械臂调试板）：

- 设备管理器 COM3/COM4 是 **蓝牙串口**（BTHENUM），不是 CH340/CP210x/FTDI
- 启动以 `--arm fafu --allow-motion`，host 日志：`no USB debug board detected; check the cable and try again`，随后切到 `sim://fake`（`enabled=False`）
- motion 进程带 `--arm-watch --camera-watch`；日志 `USB 监视 … 臂=True 相机=True`，`tick 100 Hz 臂=sim`

有调试板时再勾选 C 节使能/急停项。

### D. 作业相机 D405

未通过（设备在 PnP 中，SDK 打不开）：

- PnP 有 `Intel(R) RealSense(TM) Depth Camera 405`，状态 `Unknown`
- 捆绑 `pyrealsense2` 枚举 **0** 台设备；HUD `backend=mock`，`reason=未找到 USB 作业相机`（假彩条 fps≈24）
- 相机监视在网页进程轮询（约每 9s 一次 PnP 警告），接线正确，缺可用 D405 驱动/权限

### E. 更新

- [x] 安装前在 `%LOCALAPPDATA%\FAFUArmStation\recordings\traj_keep.jsonl` 写入假轨迹
- [x] 新 exe 解压后该文件仍在
- [x] 故意留下的 `leftover_old.txt`、`app\stale_deleted.py` 已被 `ReplaceInstall` 删掉
- [x] `app\VERSION` 为 1.6.1；`boot_rev` 已换成当前包

### F. 卸载

- [x] 关闭站控进程后删除 `%LOCALAPPDATA%\FAFUArmStation` 与桌面 `FAFUArmStation.lnk`（与 `Uninstall.bat` 相同；bat 含 `pause`，本轮非交互执行同等命令）
- [x] 目录与快捷方式均已不存在；9400/9470 不再监听
- [x] 用户/系统 PATH 未写入 `FAFUArmStation`；系统 Python 安装仍在

`Uninstall.bat` 仍在便携树 `dist\FAFUArmStation\Uninstall.bat` 中，随下次双击 exe 再装回。

### 旧构建附注

1. **干净机**：意见成立，本环境做不到。没有 Hyper-V / Windows Sandbox。`verify_portable.ps1` 只证明捆绑运行时自洽，**不能**代替未装 Python 的 Win10/11 手测。预检仍只在 `PortableLauncher.cs`，不另写一份 Python `preflight.py`（两套逻辑会漂）。
2. **三个空文件**：已删 `robot_station/preflight.py`、`tests/test_preflight.py`；`verify_portable.ps1` 改为真实的打包后校验。
3. **`dist/BUILD_MANIFEST.json`**：`dist/` 本身不入库。`pack_single_exe.ps1` 现在每次写出清单，且 `exe_sha256` 与 `payload_sha256` 分开；`verify_portable.ps1` 会核对清单与磁盘上的 exe 一致。

</details>
