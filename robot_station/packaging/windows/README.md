# Windows 私有运行时与单文件包

目标平台为 x64 Windows。外层 `FAFU_station-refactor.exe` 含启动器、ZIP 和 48 字节页脚（载荷 SHA-256、长度、魔数 `FAFUEXE1`）。安装目标为 `%LOCALAPPDATA%\FAFU_station-refactor`。内层同名文件负责启动私有 Python，需要与整个目录一起使用。

## 从源码构建

在 `robot_station` 目录运行。使用匹配的 `fafu_arm_sdk` 子模块、CPython 3.10 x64 原生扩展和 Windows .NET Framework 编译器。首次下载嵌入式 Python、get-pip 和依赖需要网络或预置缓存。显式设置 `FAFU_ARM_SDK` 时必须指向完整 SDK 根目录。先按 [SDK 说明](../../../fafu_arm_sdk/README.md) 重建并核对扩展。

```powershell
$dest = Join-Path $PWD ("dist\local-" + [guid]::NewGuid().ToString("N") + "\FAFU_station-refactor")
.\packaging\windows\build_portable.ps1 -OutDir $dest
if (-not $?) { throw "构建失败" }
$outer = Join-Path (Split-Path $dest) "FAFU_station-refactor.exe"
.\packaging\windows\verify_portable.ps1 -SourceDir $dest -Exe $outer
```

- 默认输出到 `dist\FAFU_station-refactor`。使用独立空目录，父目录只放本次构建的安装包和清单。`-Force` 将识别到且没有根级录制目录的旧构建改名留存。若已有外层安装包，只有它与同目录清单一致时才会一起备份到 `package-previous-*`。安装目录和工作资料目录不能作为构建输出。
- `-SkipSingleExe` 只构建便携目录。`-SkipSdk` 用于仿真目录，缺 SDK 时不生成真机单文件包。若指定的 SDK 缺文件、扩展版本不匹配或 `robot.cfg` 无效，排除问题后重新构建。
- 默认使用站控动力学和 SDK 力矩接口。可用 `-WithPinocchio` 打入匹配 Python 3.10 的 conda-forge 环境。模型、工具、限位和数值检查同样适用，验收时需记录实际后端。

| 相对输出位置 | 内容和核对事项 |
|---|---|
| `FAFU_station-refactor.exe`（目录外） | 候选安装包，校验整文件和内嵌 ZIP |
| `BUILD_MANIFEST.json` | 整包、载荷和资源清单的独立 SHA-256，连同构建日志保留 |
| `FAFU_station-refactor\runtime\python310` | 私有解释器和依赖，启动时只改变进程环境 |
| `FAFU_station-refactor\app` | 站控、[用户说明](../../docs/客户使用说明.md)、随包模型、资源清单 `BUILD_ASSETS.json` |
| `app\vendor\fafu_arm_sdk` | 包内 SDK，核对实际载入的模块、配置路径和哈希 |
| `Install.bat`、`Uninstall.bat` | 便携目录安装与本用户卸载，使用同一套文件检查 |

单文件打包结束会调用 [verify_portable.ps1](verify_portable.ps1)。同时提供便携目录和单文件时，它会在受限 PATH 下运行私有 Python，加载包内 SDK 并核对接口版本、源码与配置摘要，逐文件读取 ZIP 并与整个目录对照，包括启动器和私有运行时。只提供单文件和清单时只能检查外层哈希、载荷及页脚。封装使用独立的临时目录，检查通过后才放入输出位置。若移动旧文件或新文件失败，脚本尝试恢复原先的一对文件。另按 [验收单](ACCEPTANCE.md) 核实干净系统、窗口和升级。文件哈希用来发现变更，发布者身份应单独核实。

## 使用、升级和卸载

1. 外层文件首次运行会解包并创建桌面快捷方式。内层启动器预检 WebView2、VC++ 运行库和串口。驱动和系统运行库按目标机环境核实。无需把私有 Python 写进系统 PATH。
2. 在「总览与连接」明确选择本机仿真或指定串口。连接、逐轴使能、夹爪授权和启动运动分别确认。硬件验收另行安排。
3. 更新前备份用户数据，结束作业和录制，确认设备状态并断开。关窗后服务可能仍在运行。可从安装目录执行以下空闲退出请求，若被拒绝先查明原因。

```powershell
.\runtime\python310\python.exe .\app\run_station.py --stop-idle
```

4. 确认服务已退出后运行新外层文件。安装器检查进程、占用、目录链接与程序目录中混入的旧用户资料。替换失败时尝试回滚。若提示恢复失败，保留列出的 `FAFU_station-refactor-previous-…` 路径及 `%TEMP%\FAFU_station-refactor-setup.log` 再排查。
5. 卸载使用安装目录内 `Uninstall.bat`，确认后仅移除受管理的程序项及指向它的桌面快捷方式。保留 `recordings` 中的作业、轨迹、路点和设置。整目录删除会丢失这些资料。
