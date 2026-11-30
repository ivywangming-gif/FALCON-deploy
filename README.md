# FALCON G1 独立部署项目

本项目保留 FALCON 原始 29DoF 模型、115×5 Observation、50Hz Policy 和原始 IK，提供显式 Python / C++ SDK2 后端与正式部署调用链。

获取部署源码：

```bash
git clone --branch final-deployment https://github.com/ivywangming-gif/FALCON-deploy.git
cd FALCON-deploy
```

安装只写项目目录，不会初始化 DDS 或连接机器人：

```bash
./scripts/bootstrap.sh
./scripts/self_check.sh
```

Linux 上构建官方 SDK2 原生扩展：

```bash
./scripts/build_sdk.sh
```

macOS 使用 Python SDK；官方 Linux ELF 库不能在 macOS 加载。安装器使用项目级 Python 3.11 环境与固定 Pinocchio 3.2.0 / CasADi 3.6.7，包含原始 IK 所需的 `pinocchio.casadi`。

在共享目录内并存 Mac 与 Linux 环境时，Linux 命令设置：

```bash
export FALCON_ENV_PREFIX="$PWD/.venv-linux"
export FALCON_LOCAL_PREFIX="$PWD/.local-linux"
./scripts/bootstrap.sh
./scripts/build_sdk.sh
```

测试入口为 `./scripts/test.sh`。DDS 测试必须串行运行；Linux 中应放在仅启用回环网卡的独立网络命名空间。`scripts/check_platform.py` 只检查依赖、ABI、资源和三个 ONNX 哈希，不创建通信对象。

完整安装、隔离测试、Sim2Sim、Linux/Jetson 迁移及正式入口参数见 [中文部署指南](CHINESE_DEPLOYMENT_GUIDE.md)。变更和实际验证范围见 [最终报告](FINAL_DEPLOYMENT_REPORT.md) 与 [逐项对照](CHANGELOG_FINAL.md)。真实连接及运动需独立的 [硬件准入审核](HARDWARE_READINESS.md)，本次没有授予任何真实机器人权限。

最终软件验收固定于 `dc5ca1ad8f95a360035c2911175624729e40a4cc`（原分支 `fix/remote-disconnect-stand`）。`final-deployment` 在此基础上仅更新发布文档；生产代码、配置、原始模型、SDK Binding 和测试源码与该冻结提交完全相同，本次上传未运行新实验或测试。

2026-11-30 原生 Linux x86_64 最终验证：完整串行回归424项通过、零跳过；五种遥控失联物理工况均恢复站姿；正常600秒真实 C++ SDK＋DDS＋MuJoCo完成30000周期，无失败、跳过或跌倒。严格采样间隔仍为 **NOT_MET**（15318/29999个>20ms，最大21.851477ms），未放宽标准。Jetson／真实机器人和真实固件失联保护未验收，硬件准入仍锁定。历史失败全部保留，详见 [最终报告](FINAL_DEPLOYMENT_REPORT.md)。

三个最终 Sim2Sim 视频（1080p、30fps、原速）：[完整遥控运动](evidence/final-remote-validation/videos/FALCON_FINAL_REMOTE_CONTROL.mp4)、[原仓与修改版](evidence/final-remote-validation/videos/FALCON_ORIGINAL_VS_MODIFIED.mp4)、[遥控失联处理对照](evidence/remote-disconnect-validation/videos/FALCON_REMOTE_DISCONNECT_COMPARISON.mp4)。输入哈希、轨迹来源及视频核验见报告；另三段早期视频作为历史证据保留。

仓库包含三份原始 ONNX、机器人资源、源码、版本锁及精简验收证据。大型原始日志／逐周期 trace、构建产物、Python 环境及 VM 保留在本地；报告中的历史原始证据路径不代表全部已上传。SDK 与 Cyclone DDS 源码由安装／构建脚本按 [固定版本清单](requirements/sdk-sources.lock.json) 获取，可用 `./scripts/get_sdk.sh` 单独下载；Git 仓库保留参考源码快照及其许可证。

上游项目：[LeCAR-Lab/FALCON](https://github.com/LeCAR-Lab/FALCON)。原始 MIT 许可证见 [LICENSE](LICENSE)；第三方源码和动作数据保留各自许可，NVIDIA／PyTorch3D BSD、ACCAD CC-BY-3.0及来源说明见 [公开分发归属补充](CHANGELOG_FINAL.md#公开分发的第三方归属补充仅文档)。
