# FALCON G1 中文部署指南

本项目具备正式部署源码，但当前没有真实机器人连接、控制权释放或运动授权。安装、自检和本文的离线／隔离测试不需要这些权限。真实硬件准入见 [HARDWARE_READINESS.md](HARDWARE_READINESS.md)，实际测试范围见 [FINAL_DEPLOYMENT_REPORT.md](FINAL_DEPLOYMENT_REPORT.md)。

最终验收软件固定为 `dc5ca1a`，本次 `final-deployment` 发布只更新文档，不修改生产或测试代码，也不重跑实验。当前本机为原生Linux x86_64（Ryzen9950X／RTX5090）；完整回归及600秒证据见最终报告。严格采样间隔仍为 **NOT_MET**，硬件准入仍 **BLOCKED**。

## 1. 整体结构与数据流

统一入口是 `scripts/run.sh`，等价于项目环境中的 `falcon-g1` 或 `python -m sim2real.minimal`。SDK 模式使用 `sim2real/deployment.py:run_session`，与隔离生产测试共用同一核心：

参数、配置和模型校验 → 独立准入（真实模式）→ 完整性监视与单实例锁 → SDK 初始化与匹配、有效首帧 → 控制权确认 → 输入与状态机 → 原始 IK → 115 维 Observation／5 帧 History → 原始 ONNX（575→29）→ Residual／Action Scale 0.25 → 最终安全门禁 → 一次 SDK Write → 接受账本与事务提交 → 故障锁存及清理。

SDK2 负责 HG 类型、DDS 传输及官方 MotionSwitcher RPC，不负责强化学习。`native/cpp_sdk_binding` 将固定版本官方 Linux C++ SDK 接入 Python，原生回调保存同一帧完整快照，不调用 Python 策略。`sim2real/minimal/sdk_backend.py` 提供显式 `cpp_sdk`、`python_sdk`，两者共享原始 Policy、Engine、状态接收语义和最终门禁。C++ 是正式模式默认后端，加载失败会明确退出。

Python SDK 的全局 participant 属于单次受监督进程：先关闭本次读写器及控制客户端，再由进程退出回收全局资源。不要在同一进程中跨 NIC／Domain 重新初始化官方 singleton。C++ Transport 的接收对象由本实例管理，另有原生线程释放测试。

主要文件：

| 文件 | 职责 |
| --- | --- |
| `sim2real/minimal/__main__.py` | 唯一正式 CLI；默认只自检 |
| `sim2real/deployment.py` | SDK 生产生命周期、监督器、输入、日志、清理 |
| `sim2real/admission.py` | 固定管理员信任根、签名审核、环境绑定、动态撤权 |
| `sim2real/commands.py` | 有期限的上层语义指令，不暴露 SDK 消息 |
| `sim2real/minimal/engine.py` | HOLD／INITIALIZING／READY／ACTIVE／FAULT／SHUTDOWN 与事务 |
| `sim2real/minimal/state.py` | 原子状态、反馈年龄、tick、健康检查 |
| `sim2real/rl_policy/loco_manip/loco_manip.py`、`sim2real/utils/` | 原始策略算法和真实 IK |
| `sim2real/config/g1/g1_29dof_falcon.yaml` | 原始关节、PD、Action／Observation 参数 |
| `sim2real/models/`、`humanoidverse/data/robots/g1/` | 原始模型及机器人资源 |
| `requirements/`、`scripts/` | 固定依赖、SDK 来源、获取、安装、构建与检查 |
| `tests/`、`sdk_tests/`、`sim2real/round2/tests/` | 正式入口、协议、算法、故障与历史回归 |

## 2. 安装独立环境

将终端切换到最终项目根目录。需要网络、可用磁盘及本机基础工具；安装器只写项目目录，不启动 DDS，不修改系统 site-packages。默认创建 `.venv`（项目级 conda Python 3.11）、`.local`、`.cache`、`.devtools` 和 `build`。这不是复制旧 venv。

```sh
./scripts/bootstrap.sh
./scripts/self_check.sh
./scripts/run.sh --help
```

已固定 Pinocchio 3.2.0（必须包含 `pinocchio.casadi`）、CasADi 3.6.7、ONNX Runtime 1.23.2、MuJoCo 3.2.7、pybind11 2.13.6 等；实际完整列表见 `requirements/*lock`。Mac ARM64、Linux ARM64 保留原锁；本次补充并实际安装验证 `requirements/conda-linux-64.lock`（精确 URL／SHA）。此 x86_64 锁含 microarch level 4，适用于本次 Ryzen 9950X；不宣称覆盖缺少相应 CPU 指令的旧 x86_64 机器。Python SDK 的官方 CRC 原生资源由安装流程核验来源、SHA 和架构后安装到项目环境。

同一源目录同时挂载在 Mac 与 Linux 时，使用不同前缀，避免混用二进制：

```sh
export FALCON_ENV_PREFIX="$PWD/.venv-linux"
export FALCON_LOCAL_PREFIX="$PWD/.local-linux"
./scripts/bootstrap.sh
./scripts/self_check.sh
```

脚本从自身路径定位项目，可在其他当前目录执行。不要把 macOS 的 `.venv` 或 SDK 库复制到 Linux。

## 3. Linux 上构建真实 C++ 扩展

需要 Linux aarch64 或 x86_64、C++17 编译器及开发头文件。发行版基础工具由目标机器管理员按实验室流程安装；项目安装器提供固定 CMake、Ninja 和 pybind11。macOS 不能加载官方 Linux ELF，Mac 开发请显式选择 Python SDK。

```sh
./scripts/get_sdk.sh
./scripts/build_sdk.sh
./scripts/self_check.sh
./scripts/run.sh self-check
```

`build_sdk.sh` 使用同一固定官方 SDK 树的头文件、`libunitree_sdk2.a` 和对应架构 Cyclone DDS 库，并将扩展及专用 DDS 库安装到当前项目环境。构建／安装 RPATH 用于解析扩展的专用库及当前环境 libstdc++；不要求覆盖系统 SDK。`scripts/check_platform.py --require-native` 会检查扩展导入、SDK build metadata、Python ABI、`ldd`、资源和三个 ONNX 哈希，不创建通信对象。

Linux 的已验证 SDK 运行环境必须先执行 `build_sdk.sh`，再使用 `scripts/run.sh`／`scripts/test.sh`。`common.sh` 使 Python 诊断路径加载已安装 C++ SDK 所带的同一 DDS 库；已有目录或跨环境链接不匹配会报错。bootstrap 自编译的旧 CycloneDDS 只用于安装 Python 包，存在本机已复现的配置日志格式化缺陷。直接执行裸 Python 而不经脚本不属于本次运行库修复的保证范围。

只导入扩展或构造 Transport 不启用 DDS，也不启动运动命令线程。实际通信必须显式 `open()`；真实配置还需有效的独立审核权限。

## 4. 离线运行与回归

```sh
./scripts/run.sh
./scripts/run.sh dry-run
./scripts/run.sh readiness
```

`self-check`／`dry-run` 执行模型、Observation 和原始 IK 检查；它们不发送机器人命令。`readiness` 输出软件检查及硬件尚未授权状态。Mac 上原生 Linux 专用测试会明确跳过，不能将这些跳过记作 Native 通过。

macOS 全套使用固定回环测试接口，可执行：

```sh
./scripts/test.sh -q
```

Linux 全套包含实际 DDS，直接放入只有 lo 的网络命名空间。受限内存构建机按文件串行启动新测试进程，避免同一 pytest 进程反复构建 CasADi／Pinocchio 求解器累积内存。下面保留全部用例、原始门禁和每个文件的 JUnit／日志，输出目录须为新目录：

```sh
sudo unshare -n bash -lc 'set -e; ip link set lo up; FALCON_NATIVE_TESTS=1 ./scripts/test.sh --split-files --output-dir evidence/regression-local-001 -- -q'
```

共享 Mac/Linux 目录使用独立 `.venv-linux` 时，按下一节在命名空间内部显式设置 Linux prefix。

离线物理 Sim2Sim 使用原始 MuJoCo 资源、原始 PD 和 0.005s×4 物理步长：

```sh
./scripts/run.sh sim --seconds 12 --label sim-local-001 --output-dir evidence/sim
```

默认离线脚本执行初始化和接管；这不是策略稳定性认证。查看结果中的 phase、fault、跟踪误差、力矩裁剪和足接触数据，保留失败。`soak` 是内存／调度试验，不能代替物理仿真或目标机验收。每次使用新 label，日志拒绝覆盖。需要脚本输入时用 `--input-script` 指定有序 JSON 列表；离线诊断参数不得用于正式 SDK 模式。

原始输入通过 `--keyboard` 从父终端转发到受监督的 Engine。`i` 初始化、`]` 接管、`o` 暂停及原有速度／上身按键以 `LocoManipPolicy` 的实际处理器为准；退出使用 Escape。遥控器通过 SDK 快照进入同一 Engine，不在回调中发命令。真机按键和方向仍须独立核验。

## 5. Linux 隔离 DDS 与正式生产链

以下测试需要 Linux 的网络命名空间权限。**必须只有 lo，不桥接机器人网络**。构建与安装先在正常开发网络完成，测试再进入无外部接口的命名空间。使用标准 `.venv` 的独立 Linux 项目可执行：

```sh
sudo unshare -n bash -lc 'ip link set lo up; ./scripts/test.sh native/cpp_sdk_binding/test_native.py -q'
sudo unshare -n bash -lc 'ip link set lo up; FALCON_NATIVE_TESTS=1 ./scripts/test.sh tests/test_native_production.py -q'
sudo unshare -n bash -lc 'ip link set lo up; .venv/bin/python scripts/profile_production.py --backend both --seconds 30 --scenario lifecycle --label fair-local-001'
```

在同时包含 `.venv-linux` 的共享目录中，命名空间内也须设置 `FALCON_ENV_PREFIX`／`FALCON_LOCAL_PREFIX`，并使用 `.venv-linux/bin/python`。`sudo` 不一定保留调用者环境，不能只在外层 export 后假设已经传入。

这些测试固定 lo、Domain 177、`rt/falcon_round2/*` 三个测试 Topic。独立原生 peer 发送 HG 状态与遥控数据，正式 `run_session` 使用真实 IK／ONNX、完整 Engine、最终门禁、Write 和原始监督器，peer 实际接收 LowCmd。15 秒生命周期覆盖 501 步初始化、READY、接管、速度／站立和暂停，故障测试覆盖首帧、CRC、反馈丢失、重复 tick、NaN 及遥控丢失／非法帧。

统一 CLI 的 `sdk-test --sdk-backend cpp_sdk` 也进入该生产核心；它需要已存在的隔离 peer，否则匹配或首帧等待失败并退出。上面的 profile 工具负责自动管理 peer，避免手动拼装测试消息。

600 秒命令保持原始 20ms 标准，遇到故障立即终止，不以重启或补采样填满：

```sh
sudo unshare -n bash -lc 'ip link set lo up; .venv/bin/python scripts/profile_production.py --backend cpp_sdk --seconds 600 --scenario lifecycle --label cpp600-local-001'
```

profile JSON 保存所有成功／跳过／失败尝试以及各阶段 P50/P95/P99/P99.9/max。功能满时、20ms 完整计算、严格 20ms 实际采样和零跳过分别判定；600 秒仅全部成立才合格。虚拟机结果不能当作 Jetson 结果。回放可用 `./scripts/run.sh replay --trace <实际生成的-trace.jsonl>`，回放不初始化 DDS，输入必须是记录完整的正常生产 trace。

### 遥控器、暂停和失联恢复（冻结dc5ca1a）

唯一已实现来源是独立 `WirelessController_` DDS topic；未实现HG内40字节遥控解析，不自动切换来源。真实固件的topic、按键、轴符号和失联行为仍待硬件核实。

| 操作或事件 | 冻结版本行为 |
| --- | --- |
| 启动 | 松开所有按键、摇杆回中后才解除输入锁；A+X初始化，READY后START启用Policy |
| R2 | 切换stand0站姿／stand1步行；摇杆回中只清速度，不自动切站姿 |
| B+Y | 普通pause，stand0、三速度0，保留正常PD和Policy平衡 |
| 普通按钮长按 | 保持先前速度；先松按钮，再回中才更新零速度，沿用原行为 |
| 已完成接管的ACTIVE仅遥控静默／间隙>60ms | 锁存遥控暂停，复用既有站姿闭环；反馈、SDK、权限和其他最终门仍全部执行 |
| 重新连接 | 旧杆值或旧按钮不能恢复运动。先有新鲜keys0＋中立，再有新、中立START边沿才能解锁；确认当周期仍站姿零速，随后需新的R2及新杆值 |
| 非ACTIVE／尚未完成接管时失联，或状态、SDK、权限、IK、非法值等故障 | 原硬FAULT锁存／撤权／退出，不因遥控重连恢复 |

本地接收年龄不等于源端年龄；固件若持续广播旧内容，本机制不能识别。单纯遥控暂停的仿真通过不代表固件watchdog或实机安全停车通过。会话结束或Ctrl-C仍走原finally停发，不保证实物承重。

### 最终DDS＋MuJoCo证据工具的原仓依赖

`scripts/dds_sim2sim.py` 与 `scripts/original_dds_control.py` 是已上传的隔离物理／原仓对照工具，复用原仓桥和控制调用链。它们需要项目同级的固定原仓 `FALCON-original`，不从本地历史机器路径复制资源。全新获取时，在 `FALCON-deploy` 根目录准备：

```sh
git clone https://github.com/LeCAR-Lab/FALCON.git ../FALCON-original
git -C ../FALCON-original checkout --detach a967a6d8494f57777cf8d266a644ac8e45833301
```

目标目录须不存在；已有副本应先只读核对提交和工作区，不覆盖修改。正式部署入口与项目自身离线sim不依赖该原仓副本；只有上述A/M证据适配器需要它。精确实验命令、原始模型哈希、固定初始条件和结果在最终报告中，全部DDS实验须在仅lo的隔离命名空间执行。本次发布只说明已有依赖，没有重新运行实验。

## 6. 上层指令接入

嵌入式上层程序使用 `sim2real.commands.Command`、`CommandChannel` 与 `deployment.run_session(..., command_source=channel)`，提交 initialize／policy／pause／shutdown、velocity(3)、stand(bool)、height、waist(3)、hand_delta(3)。它们仍通过原状态机、原 IK、训练范围检查及最终门禁。每条指令有效期最多60ms，通道每类只保存最新值；首次提交后按“最后一次任意提交”检查通道死信超时。已经应用的字段不会按各自期限自动清零，速度保持到后续更新、暂停或故障；其他字段的新心跳不会使旧速度自行到期。上层必须持续提交当前有效速度。

`stand=True` 表示允许步行（stand1）；`stand=False` 切站姿stand0并清三速度，语义对应R2切0或pause。原L2仅清速度，不切stand，不能混同。高度范围 0.5–0.75m；腰部正式路径保留已审定 yaw，roll/pitch 只可离线研究。此接口不引入导航或其他任务模型，也不允许上层直接调用 SDK 发送器。

## 7. 独立迁移与目标 Jetson

```sh
.venv/bin/python scripts/create_migration_copy.py /新的独立路径/FALCON-G1
cd /新的独立路径/FALCON-G1
./scripts/bootstrap.sh
./scripts/build_sdk.sh
./scripts/self_check.sh
```

迁移复制源码、模型、机器人资源、锁文件及固定 SDK 源码，排除环境、缓存、VM、构建产物、私有 VM 配置及历史测试输出。目标路径必须不存在且位于源目录之外。新路径重新安装，不能复制 conda prefix 冒充可迁移。随后在新路径的 lo-only 命名空间运行 Native 测试。

目标 Jetson 先按硬件清单采集 JetPack／L4T／Ubuntu／glibc／Python ABI，不能猜测。当前最终验收平台为原生Linux x86_64、Ryzen9950X／RTX5090及项目Python3.11；Ubuntu22.04 ARM64虚拟机结果属于历史平台证据。Jetson仍未验收，目标机未知版本不在已验证范围。若目标系统 ABI 不兼容，应在该机重新构建并保留实际错误和结果，不能混用 Mac、x86 或另一 JetPack 的扩展。

## 8. 常见失败与真实部署边界

| 现象 | 处理 |
| --- | --- |
| `pinocchio.casadi` 缺失 | 使用本项目 bootstrap 的精确环境；同名 PyPI 包不一定带原始 IK 需要的 CasADi 绑定 |
| 模型哈希／配置校验失败 | 核对原文件和锁定资源，不修改哈希常量来绕过 |
| `falcon_sdk2_native` 不存在 | 在 Linux 当前 Python 环境执行 `build_sdk.sh`；Mac 使用 `python_sdk` |
| `GLIBCXX`／ELF／`ldd not found` | 检查架构、Python ABI、扩展 RPATH 和当前项目 conda lib；重新安装构建，勿覆盖系统库 |
| Python CRC 库缺失／架构不符 | 重新执行最终 bootstrap；其资源安装和自检必须通过，不能关掉 CRC |
| 下载 SHA 不符／TLS EOF | 保留错误，不改哈希锁；修复下载条件后重试，或使用 SHA 匹配的固定版本包下载缓存重新安装。缓存不是可直接复制运行的旧环境 |
| SDK 匹配／首帧超时 | 确认测试 peer、同一命名空间／Domain／Topic，保留故障日志；不能改成真实 Topic 排错 |
| 同一 label 已存在／单实例锁失败 | 使用新 label，确认旧进程退出；不要并行启动相同 DDS Engine |
| 周期超时／状态过期／故障锁存 | 分析所有尝试和监督器证据，处理负载或软件问题；不放宽门槛、不自动续发 |
| `real`／`real-readonly` 拒绝审核 | 当前预期行为。真实 DDS 尚未创建；实验室必须先独立完成硬件清单及管理员信任配置 |

真实模式的实际参数是 `real`／`real-readonly`、`--sdk-backend cpp_sdk`、`--review-file`；`--release-control` 只表达显式请求，还需独立 release scope。本文不生成审核文件、公钥或私钥。无授权时运行真实模式应失败，不能用离线许可、测试 permit、配置网卡、修改常量或关闭门禁替代审核。获得有效签名仍不代表软件能判断现场物理条件是否属实。

每次变更源码、配置、模型、依赖、原生扩展或机器后，都应重新收集审核元数据和执行对应验收。停止发送或退出进程不保证实物安全停车，实验室独立急停、防跌落支撑及现场人员始终必需。
