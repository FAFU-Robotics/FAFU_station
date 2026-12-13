# Ubuntu AppImage 打包

在 Ubuntu 22.04 x86_64 构建，分别在 22.04 和 24.04 桌面验收。仅支持此处的 x86_64 包。Jetson / aarch64 需要独立工具链、原生扩展和桌面验证，不能复用这个镜像。

## 本地构建

从主仓库根目录开始。核对 SDK 子模块提交和工作区，使用普通用户。[Dockerfile](Dockerfile)、日常构建与标签构建共用[构建工具清单](build-packages.txt)和[桌面库清单](runtime-packages.txt)。首次下载 Python、构建工具和依赖需要联网或预置缓存。以下命令为每次构建分配独立的输出目录。

```bash
export FAFU_ARM_SDK="$PWD/fafu_arm_sdk"
cd robot_station
mkdir -p dist
work="$(mktemp -d "$PWD/dist/pack-XXXXXXXX")"
export OUT_DIR="$work/FAFU_station-refactor.AppDir"
export IMAGE_OUT="$work/FAFU_station-refactor-x86_64.AppImage"
bash packaging/linux/build_appimage.sh
bash packaging/linux/verify_appimage.sh --appdir "$OUT_DIR" --image "$IMAGE_OUT"
```

- 同时设置 `OUT_DIR` 和 `IMAGE_OUT`。默认均在 `robot_station/dist` 下。`--skip-image` 只校验 AppDir。无 SDK 的开发测试用 `--allow-no-sdk --skip-image`，不能封装成真机交付包。
- 构建会校验嵌入式 Python 3.10.15 与 appimagetool 的摘要，使用工具内同一份 Type 2 运行时。Linux 扩展用随包 Python、匹配的 pybind11 和当前 SDK 源码构建。核实 `fafu_motor`、串口库、控制器、运行时与配置均来自包内。相机依赖缺失要单独记录。
- [stage_assets.py](../stage_assets.py) 只纳入声明的运行文件和随包模型。封装后核对旁边的 `BUILD_MANIFEST.json`、镜像大小和摘要，再重新解出实际镜像，复验 `app/BUILD_ASSETS.json`、SDK 和桌面依赖。两份清单中保存实载 SDK 的接口版本和文件摘要。使用 `readelf -d` 分别核对 `fafu_motor*.so` 与 `libserial_cmake.so` 对 `libstdc++.so.6` 的直接依赖。保留本次依赖版本与日志，未固定的依赖可能随构建日期变化。

## 其他构建入口

- GitHub Actions 的 [packaging-smoke](../../../.github/workflows/packaging-smoke.yml) 支持 `workflow_dispatch`。按选定提交检出子模块，查看 `linux-appimage` 作业的镜像、清单和构建日志。构建和发布分开管理。
- 可在仓库根目录执行 `docker build -f robot_station/packaging/linux/Dockerfile -t fafu-appimage .`，再在专用构建副本中执行 `docker run --rm -v "$PWD:/src" fafu-appimage`。容器中的 root 会跳过页面渲染，需以普通用户补测。

## 窗口与服务

[AppRun](AppRun) 只给自身进程树配置 Python、Qt 和库路径。源码桌面可使用 GTK。便携包固定 PySide6 / QtWebEngine 及配套进程、资源和插件。这样可以在实际打包路径验证渲染进程，避免依赖系统 WebKit 辅助程序路径重定位。WebKit 的 `WEBKIT_EXEC_PATH` 仅在开发模式下生效，见 [WebKitGTK 2.50.4 路径解析](https://raw.githubusercontent.com/WebKit/WebKit/webkitgtk-2.50.4/Source/WebKit/Shared/glib/ProcessExecutablePathGLib.cpp)。

关闭窗口后，网页和运动服务可能继续持有程序资源。站控通过进程间管道管理包的使用期，最后一个使用者退出后才释放。目标是在挂载和解出运行两种情况下都能重开窗口。参见 [站控实现](../../robot_station/portable.py) 和 [Type 2 运行时挂载生命周期](https://raw.githubusercontent.com/AppImage/type2-runtime/caf24f9/src/runtime/runtime.c)。

| AppRun 参数 | 检查内容 |
|---|---|
| `--check-python` | 包内 SDK 身份、扩展和配置预检，不打开设备 |
| `--check-qt` | 私有 Qt 资源和后端 |
| `--check-window` | 离屏载入测试页并验证 Python 回显，不启动站控 |
| `--sim-only` | 使用仿真臂和模拟相机打开独立窗口，关闭硬件许可 |
| `--stop-idle` | 请求已运行的站控空闲退出，拒绝时核实当前任务与设备状态 |

选用 `--appimage-extract-and-run` 时把它放在上述参数之前。正常入口依次预检 SDK 和桌面环境，连接设备需明确选择。内置 [规则说明](99-fafu-debug-board.rules) 不授权串口。特定调试板别名只按核对过的设备身份生成，禁止把通用 USB 转串口芯片作为唯一匹配条件。

用户数据在 `$XDG_DATA_HOME/FAFU_station-refactor/recordings`，默认 `~/.local/share/FAFU_station-refactor/recordings`。换包前完成作业、确认设备状态、断开并退出服务，备份数据。保留 [客户说明](../../docs/客户使用说明-linux.md) 与 [验收单](ACCEPTANCE.md)。
