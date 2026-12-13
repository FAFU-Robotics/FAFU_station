# Linux AppImage 验收单

每份候选包保留主仓库和 SDK 提交、差异、依赖版本、系统和桌面、镜像 SHA-256、实载 SDK 和日志。逐项注明通过、失败、跳过原因或未执行。**GHA 绿 ≠ 客户验收过**。WSL 和容器可核对构建与离线流程，实体桌面和设备需分别验证。

## A. 构建及离线检查

- [ ] 按 [构建说明](README.md) 从空目录构建并核对 `BUILD_MANIFEST.json`。应有 `FAFUAPP1`、`window_engine=qtwebengine`、`sdk_present=true`，核对镜像字节数、镜像、AppRun、渲染进程和资源清单摘要。
- [ ] `verify_appimage.sh` 对 AppDir 和成品重新解出的目录都通过。包内只有当前 CPython 3.10 Linux 扩展，配置、控制器和串口库来自同一 SDK。变更配置、扩展或载荷的测试副本应失败。
- [ ] 以普通用户对成品运行下列命令。核对实际载入路径、API 版本、页面回显和退出码。若构建日志显示 root 跳过渲染，在此补测并记录。

```bash
image=./FAFU_station-refactor-x86_64.AppImage
chmod +x "$image"
"$image" --appimage-extract-and-run --check-python
"$image" --appimage-extract-and-run --check-window
```

## B. 实体桌面与仿真臂

在 x86_64 Ubuntu 22.04 和 24.04 桌面上使用同一个镜像，可采用 Desktop Live 介质。不依赖开发机的 Python 环境。先不接 USB 设备，选择独立测试账号。以下脚本从 `robot_station` 目录运行，参数改成实际镜像路径。

```bash
bash packaging/linux/handtest_open_window.sh ./FAFU_station-refactor-x86_64.AppImage
```

- [ ] 核对与镜像相邻的清单。脚本先做离屏检查，再用临时目录和 `--sim-only` 打开独立窗口。记录当次日志路径。检查 QtWebEngine 页面、中文字体、缩放、3D 或软件简化绘制提示。脚本识别到页面加载后仍需人工操作。
- [ ] 仅连接本机仿真。检查初始使能、手动发送、失焦、反馈、录制、作业和多窗口控制权。验证忙碌时空闲退出被拒绝，关窗后服务仍可用，重开能复用同一后端。结束任务并断开后用同一镜像请求 `--stop-idle`，检查端口和资源释放。
- [ ] 另测正常挂载双击与解出运行。记录 FUSE、显示系统、加速与字体情况，确认使用包内 Qt 进程。没有图形会话、仅回显或只跑一台系统时，分别列出未测项。

## C. 设备单独验收

- [ ] 仅在取得现场授权和台架条件后，按具体设备记录 USB 身份、串口、驱动、固件和权限。检验多设备、无唯一序列号、端口被占用和重连场景。不能给无关串口授权。Jetson 的源码运行结果单列。
- [ ] 分开记录连接、逐轴状态、M7 确认、掉线响应、实际停止、持物、独立硬件急停与恢复。保存时序和设备证据。未测项保持未验收。

## D. 换包和数据

- [ ] 在独立测试账号核对正常数据目录 `$XDG_DATA_HOME/FAFU_station-refactor/recordings`，默认 `~/.local/share/FAFU_station-refactor/recordings`。脚本的临时目录不作为持久化测试。
- [ ] 空闲退出并备份后更换镜像。核对用户录制、路点、程序、历史和模型设置哈希，移走旧镜像不会删除资料。旧服务和新包不匹配时应提示处理，不得自动终止占用进程。
