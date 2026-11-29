# FALCON G1 独立部署项目

本项目保留 FALCON 原始 29DoF 模型、115×5 Observation、50Hz Policy 和原始 IK，提供显式 Python / C++ SDK2 后端与正式部署调用链。

获取部署源码：

```bash
git clone https://github.com/ivywangming-gif/FALCON-deploy.git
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

2026-11-29 原生 Linux x86_64 验证：完整串行回归 394/394 通过，C++ Binding 原生协议测试 20/20 通过；候选版完成隔离 C++ 600 秒压力生命周期及原始 ONNX 的 MuJoCo 600 秒闭环。严格采样间隔 ≤20ms 未通过，600 秒综合目标仍为 **NOT_MET**，Jetson／真实机器人未验收。此前 VM 和本机失败记录保留。结果、修改依据及限制统一见 [最终验证报告](FINAL_DEPLOYMENT_REPORT.md)。

仓库包含三份原始 ONNX、机器人资源、源码、版本锁及精简验收证据。大型原始日志／逐周期 trace、构建产物、Python 环境及 VM 保留在本地；报告中的历史原始证据路径不代表全部已上传。SDK 与 Cyclone DDS 源码由安装／构建脚本按 [固定版本清单](requirements/sdk-sources.lock.json) 获取，可用 `./scripts/get_sdk.sh` 单独下载；Git 仓库保留参考源码快照及其许可证。

上游项目：[LeCAR-Lab/FALCON](https://github.com/LeCAR-Lab/FALCON)。原始 MIT 许可证见 [LICENSE](LICENSE)；第三方源码保留其各自许可证。
