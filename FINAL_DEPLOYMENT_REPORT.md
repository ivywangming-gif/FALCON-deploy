# FALCON G1 最终部署实现与验收报告

本次在独立目录 `FALCON-G1-Deployment-Final` 完成正式部署源码、官方 C++ SDK2 Binding、两个 Adapter、独立准入、项目级安装和实际 Linux 隔离执行。A/B/C/D 未作为开发目录。**真实机器人未连接、未释放控制权、未运动，也未获得运行资格。** 完整实现、软件验证范围、实时性和物理授权分别报告。

阅读入口：[修改前后一一对照](CHANGELOG_FINAL.md)、[中文安装操作指南](CHINESE_DEPLOYMENT_GUIDE.md)、[硬件准入清单](HARDWARE_READINESS.md)。逐行补丁和逐文件 SHA 见 `evidence/final-changes.patch`／`.json`。

## 1. 最终结论与范围

| 问题 | 结论及证据范围 |
| --- | --- |
| 采用哪条 SDK 路线？ | **方案 B**：固定官方 C++ SDK2，参考官方 G1 HG 示例与作者 fork，编写面向 G1 的轻量完整 Binding。 |
| C++ 是真实实现吗？ | **IMPLEMENTED**。`native/cpp_sdk_binding` 为实际官方 HG／DDS／MotionSwitcher；`cpp_sdk` 不再是占位函数，也无静默 Python 回退。 |
| 实际编译了吗？ | **BUILD VERIFIED**：Linux ARM64、最终项目 Python 3.11 的 pybind 扩展；x86_64 的通信核心已交叉编译。 |
| 实际 Native 执行了吗？ | **NATIVE VERIFIED（限定环境）**：Linux ARM64 VZ 虚拟机实际执行 20 项原生测试和正式生产链；x86 核心在 QEMU 指令模拟中实际执行 HG 收发。 |
| 正式入口接入了吗？ | **IMPLEMENTED**。统一 `falcon-g1`／`scripts/run.sh` → `deployment.run_session` → 原始 IK／ONNX／Engine → 真实 Adapter → 单次 Write。隔离测试调用这一生产核心。 |
| 能独立迁移吗？ | 提供项目相对资源、固定依赖、获取／构建／检查及新目录复制工具；实际迁移结果在下节证据表中记录。 |
| Python 后端保留了吗？ | 是。固定官方 Python SDK、完整功能与对照测试；修复其漏装 CRC 资源和空读取／交付队列边界，未修改系统包。 |
| 三个 ONNX 完全不变吗？ | 是，三个 SHA 固定；最终与 A/C/D 的实际比对见哈希证据。 |
| 原始正常算法一致吗？ | 真实原始 IK／ONNX、中间 Observation／History／Action 对照和事务回归保持；115×5=575、29、0.25、正常 PD 与 50Hz 不变。 |
| 600 秒实时性如何？ | **未通过**。短时 Native 通过不能替代 600 秒；实际尝试、终止点和根因见性能节。目标 Jetson 为 **NOT TESTED**。 |
| 已解决哪些问题？ | C++ 空缺、正式调用链接入、前置审核、项目路径／环境、真实编译链接、HG 同帧／CRC／映射、实际控制接口、最终 Write 竞态、跳周期漏接管检查、官方 Python 包漏资源及空读取、统计旧 receipt 重复计数、采样器 GC 放大、Adapter 重新起发送期限及 Python 晚接受提交边界。 |
| 尚存哪些问题？ | 当前 VM 存在原始 IK 长尾和采样抖动，严格实时标准未通过；原策略约 1.2rad 接管目标跳变仍存在；实际固件频率／QoS／保护行为待确认。 |
| 哪些依赖硬件？ | 实物型号／模式／索引、Jetson ABI、反馈频率、50Hz 单发是否可用、失联与断电行为、真实遥控、物理参数、目标 600 秒、独立急停、防跌落和人工批准。 |
| 完整部署源码具备了吗？ | 是，包含真实通信、控制查询／显式经授权释放、准入、上层输入、策略、门禁、账本、监督器与退出；无待补的关键 `cpp_sdk` 占位接口。 |
| 获得真实机器人资格了吗？ | **否／BLOCKED**。项目没有可信审核私钥、公钥部署或实验室运动批准；真实模式默认在 DDS 对象创建前拒绝。 |

## 2. SDK 选择、来源和技术决策

作者 fork 的 Binding 在构造阶段初始化 Domain 0，并启动 2000µs 周期缓存写线程；其 G1 默认增益与 FALCON 原始增益不同，电机、IMU 分开缓冲。直接沿用还需重新处理完整快照、实际发送结果、撤权、命令期限和资源停止。方案 B 保留官方 HG／RPC／DDS，接口更窄，便于验证每次发送与 Engine 事务的关系。作者 fork 作为明确参考，没有混用 fork 头文件和官方二进制。

| 来源 | 实际固定 commit／版本 | 用途 |
| --- | --- | --- |
| [官方 C++ SDK2](https://github.com/unitreerobotics/unitree_sdk2/tree/b7fec6020eb93d4c059a6edf19905e12a75a8d3d) | `b7fec6020eb93d4c059a6edf19905e12a75a8d3d`，2.0.0 | 同一源码树的 HG、G1 示例、MotionSwitcher、对应 CPU 静态库与 Cyclone DDS 0.10.2 |
| [官方 Python SDK2](https://github.com/unitreerobotics/unitree_sdk2_python/tree/814556d15970dd2ecf1c9984e845ca02ab07e206) | `814556d15970dd2ecf1c9984e845ca02ab07e206`，1.0.1 | Python Adapter、IDL／CDR／CRC 独立对照 |
| [Cyclone DDS](https://github.com/eclipse-cyclonedds/cyclonedds/tree/9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd) | `9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd`，0.10.2 | Mac／Python 可复现构建；性能对照另统一使用官方 SDK 捆绑的同版 DDS 二进制 |
| [作者 Binding](https://github.com/hang0610/unitree_sdk2/tree/1f777c346fb78c92ab725447f4f8fef8ac286ff7/python_binding) | `1f777c346fb78c92ab725447f4f8fef8ac286ff7` | 接口、G1 HG、500Hz 缓存机制的实际对照 |
| [FALCON 部署说明](https://github.com/LeCAR-Lab/FALCON/blob/a967a6d8494f57777cf8d266a644ac8e45833301/sim2real/README.md) | `a967a6d8494f57777cf8d266a644ac8e45833301` | 实时推理推荐 C++ Binding 的原始说明；不能据此假定硬实时通过 |
| [官方 RL 部署](https://github.com/unitreerobotics/unitree_rl_gym/tree/276801e46c5d433564f24658bac64f254b7d2d4b/deploy/deploy_real) | `276801e46c5d433564f24658bac64f254b7d2d4b` | HG／GO 区分、mode_machine、CRC 与关节映射参考；不拿它的另一套策略 Observation 替换 FALCON |

实际参考文件、原始许可证及每个文件 URL／SHA 保留在 `third_party/reference_sources/manifest.json`；完整官方 SDK 源树也保留许可证。官方 support.unitree.com 门户需要客户端页面，本次未取得可核验的具体固件频率页面，因此未据其空页面编造 G1 固件要求。

通信采用 **50Hz 策略每周期一次发送**。启动时完成匹配，周期内官方 C++ `DdsWriter.Write(msg,0)` 只调用一次；Python 保留 D 的无 100ms 匹配等待路径。没有运动命令缓存后台续发、无限重试或恢复后自动继续。实际 QoS 读取核验 Reliable(0)、Volatile、KeepLast1、ResourceLimits1、Lifespan20ms；这只是已实现 profile，真实固件兼容性和 50Hz 单发要求须独立审查。

原生 LowState 是同一消息的原子快照：35 槽、IMU、tick、模式、CRC、健康与双温度字段、实际本地接收时间、接收序号与源进展分别保留。无效帧覆盖有效旧帧，重复 tick 不刷新源进展时间。29 轴映射与 6 槽零命令经不同数值及官方 Python 字节／CDR／CRC 实测核对。遥控器完整保留四轴和按键，输入仍由同一 Engine 处理。

生命周期、发送、快照、匹配与 QoS 等原生段按需释放 GIL；C++ 回调不进入 Python，不在原生状态锁内做 Python 对象转换。撤权为不等待 Write 的原子操作；close 对正在执行的 Write 可能等待，整个业务由原监督器管理。原生 Write 及在途消息不可抢占或回滚：本地接受后超时／撤权保留 sent 账本，算法／History／IK 不提交，不宣称机器人已经执行或安全停机。

## 3. 原始模型和算法保护

| 模型 | SHA-256 |
| --- | --- |
| `sim2real/models/falcon/g1_29dof.onnx` | `8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0` |
| `sim2real/models/falcon/t1_29dof.onnx` | `164c0c483cce4134afc1aaced28ada8d1c1818d1fead9d3800dbb0cdc238ee21` |
| `sim2real/models/dec_loco/g1_29dof.onnx` | `ffea7587b53aecc6ea8a3fc48dcb575cc73f347be7e918cc4adf2b2501164a0e` |

最终项目不重新导出、不修改权重、不以固定动作替代 ONNX。真实原始 IK 的 Pinocchio 3.2.0／CasADi 3.6.7 组合在新环境实际加载，未用无 IK 的 fixed reference 代替原生生产测试。对照原始夹具的回归检查 Observation 排列／Scale、History 滚动、575 输入、29 输出、Residual 和正常目标；原始正常 PD、默认姿态和 Action Scale 0.25 保留。

最终只读核验见 [final-protection-postreview.json](evidence/final-protection-postreview.json)：A/B/C/D／最终三个模型逐项 SHA 全相同；D 的 322 个已记录基线文件无漂移；最终 YAML、原始 Policy 类、数学及 IK 共 8 个受保护源码与 D 逐字节一致。

有意增加的差异为拒绝未满足条件的执行：真实准入、非法协议字段／非有限备用槽、无效反馈锁存、首次 ACTIVE 接管拒发门禁及发送后撤权事务处理。它们不改变正常策略计算。真实模式不能使用 fixed reference、无预算、改频率、离线诊断高度／腰部或研究限速参数。

## 4. 已执行的软件验证

所有 DDS 实际执行使用回环、Domain 177、`rt/falcon_round2/*` 测试 Topic；Linux 实际 DDS 作业额外在 `unshare -n`、仅 lo 的独立网络命名空间。VM 采用 NAT，不桥接机器人网络。没有发送真实 Topic、调用真实控制权释放或生成实验室准入。

| 实际作业 | 结果与含义 | 原始证据 |
| --- | --- | --- |
| Mac 新项目独立安装、wheel 资源与不相关 cwd 自检 | 实际环境建立、原始 IK／模型资源可用；wheel 包含 3 模型及 G1 资源 | `evidence/installation/`，`installation-bootstrap-macos.log` |
| 原始算法专项 | 96 项通过，真实 ONNX／IK，中间量与原始源码夹具对照 | `evidence/installation/algorithm-project-env.xml` |
| 正式准入／生产核心及修复回归 | 已执行原正式测试和 95 项相关修复测试；夹具测试明确不冒充 Native | `production-core-junit.xml`、`production-core-single-instance-junit.xml`、`final-fixes.xml` |
| Linux 最终 Python 3.11 C++ 构建、安装、原生优先导入 | 实际 ELF 链接、安装 RPATH、native→Pinocchio→Engine 导入成功 | `linux-final-build-rpath.log` |
| 较早 Linux ARM64 原生专项 | 20/20，Native C++ 源码此后未改，实际官方 SDK／DDS、GIL、资源、失效与恢复锁存 | `native-arm64-final311-tests.log` |
| 较早 Native 生产链专项 | 10/10，实际 HG／CRC／CDR、真实 IK／ONNX、501 初始化／READY／ACTIVE、遥控／反馈故障及关闭 | `native-production-r2.xml`、对应 `-cases/` 原始 trace |
| Python 订阅与协议修复 | Linux 90 项通过，实际 Python DDS 与协议；单元边界另明确标注 | `python-reader-linux.xml`、`final-sdk-unit.xml` |
| Linux x86_64 核心 | 交叉编译成功，QEMU x86_64 中实际 HG 隔离收发；不是物理 x86 原生 pybind 测试 | `native-x86_64-cross-build.log`、`native-x86_64-qemu-smoke.log` |
| 实际 Mac 12 秒 Sim2Sim | 600 周期／600 接受／600 提交，初始化后移除支撑并进入 ACTIVE；只是该短样本功能完成 | `sim/final-sim-r2.json`、trace、`sim-final-r2.log` |
| 最终 Mac 全套 | **377 通过、10 明确 Linux 专用跳过、0 失败**，包含 20 项原周期期限与 8 项紧凑采样回归 | `full-peerfinal-macos.xml`／`.log` |
| Linux 主工作区全套 | 当轮 **385 通过、0 跳过、0 失败**；最后 peer 修复前的完整范围，不能代替下一行独立副本结果 | `full-postreview-linux/summary.json` |
| 最终 Linux 独立副本全套 | **387 项：385 通过、2 失败、0 跳过**，原工作区不可见；一项测试时间戳假设随后修复并 14/14 通过，另一项为进入 Engine 前约 29ms 超预算拒发 | `full-independent-peerfinal-linux/summary.json`、`peerfinal-path-proof.json`、`peerfinal-integrity-fixed.log` |
| 独立迁移的前一版追加复测 | 原工作区不可见时自检通过；Native **9 通过、1 失败**，健康生命周期被原始 IK 78.9ms 长尾触发完整预算故障，未将它写成全通过 | `migration-postreview-selfcheck-native.log`、`migration-postreview-native.xml`、`migration-postreview-cases/` |
| 最终 wheel | 当前源码与模型／资源逐字节匹配检查，不使用修复前旧 wheel 作为最终包 | `installation/postreview-wheel-resources.json` |
| 正式 CLI 从 `/tmp` 调用 | 默认自检／help／dry-run 成功；真实／只读无审核及错误配置均按预期失败；真实拒绝时 progress=0 | `cli-final/summary.json` 和各日志 |

第一轮失败证据没有覆盖：`native-production-r1` 的 Linux Python CRC 库漏包已由项目安装流程修复；健康流程测试曾错误要求每个周期都发送，现按原有采样门禁计入合法跳过。`full-macos` 首轮为 343 通过、10 个 Linux 专用跳过、2 个旧集成失败，分别为旧“永久阻断”异常断言和 D 缺少的 MuJoCo 统计模块；均已修复并运行相关回归。Sim2Sim 首轮缺少 threadpoolctl，补入明确依赖后第二轮完成。最终全套及独立迁移结果见本报告补充证据节。

后续 Linux 全套还捕获了真实的快照时钟竞态：原生线程可在周期开始保存 now 之后、读取快照结束之前收到新帧，最后样本比 Engine 入口晚约 **9.9µs**，旧 now 因而误报 `stale or future state`。修复为在快照读取后取当前时钟做新鲜度检查，周期／预算仍使用原始起点；只读生产路径一并修复，没有增加未来时间容差或放宽年龄。对应确定性回归及 Engine／生产／回放相关 **90 项通过**，证据为 `snapshot-clock-race-macos.xml`。旧 `full-final-linux-split-r2` 的这项失败保留，不能写成已通过。

Linux 单进程全套曾因重复 CasADi／Pinocchio 求解器分配累积约 **5.7GiB**，被 6GiB VM 的 OOM 机制终止，内核原始记录为 `linux-kernel-final.log`。提供 `test.sh --split-files` 后，当轮全部 359 项按文件在新进程中串行执行通过，追加第一次复审回归后共 385 项通过；最终独立副本追加 peer 回归后的 387 项及失败另行列出；这是测试资源管理修复，没有放宽实际控制门禁。root 身份下测试临时公钥文件不再假设一定属于普通用户，测试显式设置不可信写权限验证拒绝；生产信任根和规则没有改变。最终汇总见 [finalpeer-validation-summary.json](evidence/finalpeer-validation-summary.json)。

这些是内部交叉复审和实测驱动修复，不是独立第三方安全认证或实验室批准。复审还修复了 match 查询后权限／状态竞态、跳周期丢失首次接管检查、Adapter 从 send 入口重新起 20ms 的期限缺口，以及 Python 晚接受后的撤权事务边界。Engine 原周期的剩余时长保守换算为单调时钟绝对截止时间，传至两 Adapter 最终 Write；不假定 perf_counter 与 monotonic 具有相同 epoch。20 项新期限用例、8 项采样器用例和完整回归均已执行。Mac 追加回归首轮有一项旧事件名称断言失败，已更新为同时检查晚接受、撤权、已接受账本及零提交，该轮最终 375 通过，peer 修复后再次全量为 377 通过；原失败保留。

实际 Native 测试包括首帧缺失、错误 CRC、源 tick 重复／乱序／回绕、错误模式、NaN／健康、反馈与遥控失联、未匹配／过期发送、撤权、断连重连不续发、部分初始化、幂等关闭及线程释放。Python 故障回归另覆盖 IK／ONNX 异常、发送失败／延迟、日志与完整性、监督器、事务回滚和接受后撤权。原生故障测试不声称故意让官方 Write 永久卡死；合成阻塞监督器测试与实际 Write 测量是不同证据。

## 5. 公平性能对照与 600 秒判定

环境为 Apple ARM64 宿主上的 Ubuntu 22.04／Linux aarch64 **VZ 硬件虚拟机**，4 vCPU、6GiB，项目 Python 3.11。不是 Jetson，不是 ARM 指令 QEMU。Lima、Ubuntu 镜像与工具校验记录在 `evidence/linux-host-tools.json`、`ubuntu-jammy-SHA256SUMS`。x86 的 QEMU 作业另列，不能混成目标 ARM 性能。

`scripts/profile_production.py` 串行启动独立 Python／C++ 业务进程与相同原生 peer，使用相同模型、配置、真实原始 IK／ONNX、输入脚本、50Hz、完整 20ms 门禁、监视、日志及监督器。反馈源是固定姿态 HG 测试端，不是物理机器人。DDS 使用同一官方 SDK 捆绑版本，实际加载库路径与 SHA 在报告中保留。功能窗口还要求监督器／子进程及 peer 正常退出、资源关闭且无异常、原始采样导出完整。

最终对照为 [fair-finalpeer.comparison.json](evidence/production-profile/fair-finalpeer.comparison.json)，模型／配置／部署源码／IK／输入脚本一致字段全部为 True，部署 digest 为 `e80673a7536586256dbc58542eb50b8a13eb97a3386d995fbfe5e0cfbd9f55f2`。**两后端均完成 30 秒、1500 成功、0 失败、0 跳过、8 条生命周期输入。** 包含采样器全部开销的完整周期最大 Python **9.9561ms**、C++ **11.5921ms**；实际采样最大分别 **24.2867ms／23.9846ms**，计算门限在这两个短窗口通过，严格 20ms 采样周期均不合格。两次最终 peer 均未观察到 GC 事件，GC 保持开启、阈值未改。

下表单位 **ms**，每格为 **样本数；P50 / P95 / P99 / P99.9 / max**。完整周期取正式生产 `whole_control_cycle_s`，在采样器 wrapper 返回后计时，包含行编码和所有采样收尾成本。历史 `complete_cycle_s` 仅到原 Engine 返回、早于行编码，不作为最终完整周期。安全指标存在嵌套，不能相加；Python 构造与 C++ receipt 原生构造边界不同，Adapter 校验仍在完整周期内。peer 间隔为其循环起点之间的时间，包含启动阶段，非 publish 调用瞬时。

| 指标 | Python SDK | C++ SDK |
| --- | --- | --- |
| 状态 poll（含原生摄取／遥控） | n=1500；0.0061 / 0.0170 / 0.0246 / 0.0307 / 0.0453 | n=1500；0.2562 / 0.4437 / 0.5811 / 0.9106 / 1.0460 |
| Engine 状态读取 | n=1500；0.0030 / 0.0056 / 0.0078 / 0.0496 / 0.0682 | n=1500；0.0264 / 0.0644 / 0.0974 / 0.1939 / 0.2294 |
| 原始 IK 调用 | n=1500；1.5273 / 2.4136 / 2.8178 / 3.6612 / 5.3557 | n=1500；2.1488 / 3.5036 / 3.9934 / 4.4187 / 4.6535 |
| Observation 构造 | n=1500；0.0784 / 0.1329 / 0.1804 / 0.2798 / 1.2322 | n=1500；0.1034 / 0.1515 / 0.1997 / 1.0467 / 1.7417 |
| ONNX | n=1500；0.2479 / 0.4632 / 0.6285 / 1.1252 / 1.5579 | n=1500；0.3495 / 0.5468 / 0.7081 / 1.9425 / 5.3203 |
| 物理安全检查（每次） | n=3000；0.0213 / 0.0416 / 0.0553 / 0.1600 / 1.8909 | n=3000；0.0296 / 0.0560 / 0.0705 / 0.0942 / 0.2950 |
| 完整性检查（每次） | n=3000；0.0027 / 0.0070 / 0.0092 / 0.0194 / 0.0685 | n=3000；0.0035 / 0.0085 / 0.0107 / 0.0213 / 0.0324 |
| 权限检查（每次） | n=4500；0.0032 / 0.0060 / 0.0100 / 0.0253 / 0.2341 | n=4500；0.0037 / 0.0078 / 0.0119 / 0.0276 / 0.1979 |
| Watchdog（每次） | n=3000；0.0027 / 0.0046 / 0.0064 / 0.0310 / 0.1070 | n=3000；0.0032 / 0.0069 / 0.0087 / 0.0159 / 0.0220 |
| LowCmd 构造（扣 CRC） | n=1500；0.3695 / 0.5276 / 0.6623 / 0.9911 / 1.1982 | n=1500；0.0007 / 0.0010 / 0.0013 / 0.0034 / 0.0495 |
| CRC | n=1500；0.1572 / 0.2331 / 0.2807 / 0.4348 / 3.3436 | n=1500；0.0174 / 0.0257 / 0.0258 / 0.0372 / 0.0392 |
| 原始 SDK Write | n=1500；0.1958 / 0.2694 / 0.3304 / 0.4482 / 0.8888 | n=1500；0.0529 / 0.1007 / 0.1315 / 0.2480 / 0.6663 |
| 观察到的反馈间隔 | n=1499；20.0018 / 21.1514 / 21.8550 / 23.4441 / 25.9197 | n=1499；19.9947 / 20.6491 / 21.2507 / 22.7724 / 23.5705 |
| 采样器收尾（含行编码） | n=1500；0.0898 / 0.1211 / 0.1462 / 0.2304 / 0.9444 | n=1500；0.1152 / 0.1493 / 0.1806 / 0.3977 / 0.4587 |
| 完整周期（含全部采样成本） | n=1500；4.5343 / 6.3106 / 7.1999 / 9.2722 / 9.9561 | n=1500；5.4477 / 7.9247 / 8.7919 / 9.9354 / 11.5921 |
| 实际采样周期 | n=1499；20.0025 / 20.3840 / 22.4328 / 23.4719 / 24.2867 | n=1499；19.9995 / 20.8301 / 21.6089 / 22.9842 / 23.9846 |
| peer 循环起点间隔 | n=1669；19.9990 / 21.0514 / 21.2510 / 23.5952 / 23.6656 | n=1648；19.9971 / 20.6535 / 21.2431 / 22.6130 / 23.0117 |
| peer 命令采样编码 | n=1500；0.0541 / 0.0833 / 0.1027 / 0.4977 / 1.2795 | n=1500；0.0694 / 0.1075 / 0.1371 / 0.2310 / 1.0040 |

C++ 在命令构造／CRC／Write 分项有较小开销，但该样本的完整周期分布没有证明总体更快。两个接收路径的 poll 成本不同；不能以局部 C++ 微秒级指标推断整体提升。反馈间隔是同一 Engine 观察到的不同快照间隔，并报告序号缺口，不表示捕获每个 DDS 回调。拒绝的尝试、失败和跳过仍完整保留；未调用 Write 的 receipt 不作为零耗时 Write 样本，旧 receipt 也不会在跳过周期重复计数。

复审定位并修复了采样器自身的长期 GC 放大：`cpp600-gc-audit` 的第 1199 行完整 **31.1699ms** 中，实际观察到 gen2 回收 **26.2347ms**、线程 CPU **25.7101ms**，与失败周期重叠，ONNX 仅 **0.2199ms**。详见 [gc-audit-analysis.json](evidence/gc-audit-analysis.json)。初版每周期保留约 43 个操作小列表及嵌套字典；现改为 JSON 行字符串与 double 数组。没有关停 GC、修改回收阈值或隐藏编码开销。子进程关闭资源后仅写原始捕获，父进程在监督回收及 peer 关闭后计算分位并流式整理报告；原 3 秒清理门限不变。前一轮 `fair-postreview` 的 30 秒 GC 最大 Python **1.1704ms**、C++ **2.0253ms**；最终分布保留在新 profile 中。这证明本轮采样器问题被定位并修复，不反推所有历史超时都是 GC。

旧 `fair-final-r1/r2/r3`、`fair-release`、`cpp600-final-r1/r2`、`cpp600-release` 及 GC audit 都保留。初版单后端 spawn 找不到 scripts 的 0 周期也保留，不算控制长测；较早 12.055s 和 61.987s 的 600 秒尝试分别因 20.8075ms／45.8146ms 超时退出。最终结论采用本节修复后新测量，旧分布只用于复盘，不挑选重试或拼接成合格窗口。

600 秒分别要求：功能连续完成、全部完整计算 ≤20ms、严格实际采样间隔 ≤20ms、零跳过。仅全部满足才为该隔离环境合格；原有 25ms 故障容忍不替代严格 20ms 验收。不降频、不删安全检查、不改模型／IK 数学，不在故障后继续只读补齐时长。已经进入原生 Write 的调用仍不可抢占或撤回；贯穿原周期的绝对截止时间阻止新的过期 Write，晚接受保留账本并禁止策略提交。

第一处采样器修复后的 `cpp600-postreview` 请求实际运行 **549.607s**，27476 次尝试＝26876 成功＋599 跳过＋1 失败。完整计算最大 **13.9352ms**、零计算超时，但实际采样最大 **26.7073ms**，功能窗口／严格周期／零跳过均不合格；最终快照年龄 **75.8373ms** 超过原 60ms 门限而拒发。失败周期只有 **0.3407ms**，没有重叠 GC。peer 同次循环起点间隔最大 **88.8045ms**；该指标是循环起点，不是 Native publish 调用瞬时。原始结论见 `postreview-600-analysis.json` 与该次完整报告，没有在故障后补齐时长。

随后发现 peer 的命令采样仍长期保留六组 35 槽向量。以真实 Native `command_snapshot` 转换生成 3 万帧、两次独立进程且不打开 DDS 的结构诊断中，旧结构保留 222516 个受 GC 跟踪的对象、RSS **295.3MB**，自动 gen2 GC 最大 **26.4032ms**；编码结构约 12523 个跟踪对象、RSS **52.6MB**、无自动 GC。结束后显式诊断扫描分别 **28.0144ms／1.9207ms**，这是离线手动扫描，不是控制周期成绩。全部保持默认开启 GC 和原阈值，源码与结果为 `peer-gc-diagnostic.py`、`peer-gc-retained.json`、`peer-gc-encoded.json`。这些结果支持消除 peer 的对象增长，不能证明上次 88.8ms 延迟全部来自 GC。

最终 peer 也改为原子 JSON 行和 double 数组，编码仍在 pacing 之前，成本进入真实循环节拍；关闭后才整理报告。新增独立 peer GC 事件、编码／循环工作统计及原始数组。`feedback_publish_interval` 明确定义为循环起点间隔，`loop_work` 不含 pacing／sleep 尾部；Engine 的真实接收时间／原始 60ms 年龄门禁不变。

**最终冻结代码的 600 秒请求：NOT_MET。** [cpp600-finalpeer.summary.json](evidence/production-profile/cpp600-finalpeer.summary.json) 和 [逐周期诊断](evidence/finalpeer-600-analysis.json) 记录实际运行 **36.0506 秒**，1797 次尝试＝**1796 成功＋0 跳过＋1 失败**；已完成全部 8 条生命周期输入。原生 peer 正常关闭、退出码 0，监督器正常回收，完整原始捕获导出成功。失败为 `end-to-end budget before send`：失败周期到原 Engine 返回 **27.3539ms**，包含采样器全部开销的正式完整周期 **27.4173ms**；原始碰撞检查 **20.9338ms**，IK **1.7533ms**，ONNX 调用 **1.5375ms**。策略 Engine 线程 CPU **24.7558ms**、墙钟 **24.9453ms**，故障周期没有重叠 GC，peer 本次也没有观察到 GC。该周期没有新 SDK Write，发送／History 提交保持 **1796**。不能把此失败继续归因于已修复的采样器，也不能据线程 CPU 一项把所有长尾归因于操作系统。

本次所有实际 Write 最大 **0.1702ms**，完整计算门限／严格采样周期均不合格，零跳过条件单独满足也不能判成 600 秒完成。测试没有重启、续发或补齐剩余时间。以下为最终长测尝试的部分关键分布，单位 ms；全部阶段、原始值、失败行、GC 和 peer 数据仍在原始 profile／peer 报告中。

| 指标 | 样本数 | P50 / P95 / P99 / P99.9 / max（ms） |
| --- | --- | --- |
| 状态读取 | 1797 | 0.0260 / 0.0583 / 0.0881 / 0.1756 / 0.1795 |
| 原始 IK | 1797 | 2.3377 / 3.7325 / 4.0886 / 4.6642 / 6.4431 |
| 碰撞检查 | 1797 | 1.2955 / 1.7818 / 2.0032 / 2.5761 / 20.9338 |
| ONNX | 1797 | 0.3915 / 0.5789 / 0.7453 / 1.3260 / 1.5375 |
| SDK Write（实际调用） | 1796 | 0.0446 / 0.0748 / 0.1109 / 0.1386 / 0.1702 |
| 观察到的反馈间隔 | 1796 | 20.0202 / 21.1442 / 21.6999 / 22.3020 / 22.5903 |
| 完整周期（全部尝试） | 1797 | 5.8387 / 8.1118 / 8.8971 / 11.0695 / 27.4173 |
| 实际采样周期 | 1796 | 20.0001 / 22.1213 / 23.1970 / 23.4873 / 23.5158 |

当前环境观察到的原始 IK／碰撞 CPU 长尾、进入 Engine 前延迟及严格采样抖动仍未获得满足原标准的验证结果。SDK 构建、完整调用链、采样器增长点与确定性边界已实现／修复；没有修改受保护的求解数学、删减碰撞检查、降低频率或改模型来制造通过。目标 Jetson、真实固件和物理机器人仍需独立验收，本报告不授予运动资格。


## 6. 准入、接管与硬件限制

正式 `real`／`real-readonly` 在真实 DDS 创建前验证独立 Ed25519 审核。固定 `/etc/falcon/trusted_reviewers.json` 管理员信任根，签名绑定源码／模型／配置、机器、Python ABI、依赖、实际 Native 二进制、网卡、Domain0、标准 Topic、权限与最长 24h 窗口。connect／readonly／release／motion 分离；运动需要全部硬件条件严格为 True。`--release-control` 是显式请求，仍需 release scope 和复核；构造、import、启动均不无条件释放控制权。

实验室审核必须实测确认条件是否真实。软件检查签名不等于检测现场、阻止任意其他第三方程序或提供硬实时承诺；Python 进程不是恶意本地代码的权限隔离沙箱。完整性轮询也有检测间隔。项目没有生成任何真实批准或篡改管理员信任。

历史 C 仿真在约 10.02s READY→ACTIVE、关节 20 left_wrist_pitch 的目标跳变约 1.198803rad，最大跟踪误差约 1.207139rad；来源为 C 的 RANGE_STUDY／SIMULATION_STUDY 原证据。本次 12 秒新仿真也观察到约 1.21rad 跟踪误差及一次力矩裁剪，不能据短时 PASS 认定接管物理安全。真实模式新增独立审核的 `takeover_max_delta_rad` **拒发上限**，不插入平滑轨迹，不修改动作缩放或 PD；跳周期后仍必须检查首次 ACTIVE。这个门禁不消除原始跳变，不保证上限以内的动作安全。

目标 Jetson 的型号、JetPack、L4T、glibc、Python ABI、固件和真实反馈／命令频率均未知，目标原生执行和 600 秒均为 **NOT TESTED**。真实 QoS、mode_machine=5、电机 PR 模式、50Hz 一次发送、失联／崩溃／断电反应、遥控器轴向、第三方控制器排除、实际阈值、独立急停、防跌落、实验区域和人工批准仍为准入阻断。停止发送、固定 PD、零力矩、阻尼或停止进程都不是通用安全停车保证。

## 7. 独立迁移与交付完整性

第一份独立副本位于 Linux VM 的 `/tmp/falcon-final-migration-20261127-r1`。它从源码及资源创建自己的 `.venv` 和 `.local`，实际安装、构建及 `ldd` 全部成功；在单独 mount namespace 中卸载原 `/workspace` 后，自检和 10 项实际 Native 生产链全部通过。路径证明见 [migration-path-proof.json](evidence/migration-path-proof.json)，原始 JUnit／trace 见 `migration-independent/`，构建和执行记录见 `migration-build.log`、`migration-selfcheck-native.log`。这比只搜索旧绝对路径更直接地验证源工作区不可用时仍能运行。

快照时钟修复后又建立第二份独立源码副本 `/tmp/falcon-final-migration-20261127-r2`。上游工具下载 SHA 不匹配及 Anaconda TLS EOF 均被保留，未改版本／哈希；使用先前已核验的包下载／解包缓存重新建立环境，没有复制旧 Python prefix。中断暴露的 history 存在但 Python 缺失问题已在安装器修复，最终 `migration-bootstrap-recovered.log` 明确记录新前缀安装成功，资源路径全部指向新目录。第二份构建和原生复验证据保存在 `evidence/migration-final/` 及以下日志。

新项目运行不需要 A/B/C/D 的目录。必要原始算法对照源码作为带许可证／SHA 的测试夹具保留，第三方 SDK 作为带来源／许可证的源树保留。开发 VM、缓存、已安装环境和构建产物不属于迁移源码，复制工具将其排除。源码／锁／脚本／模型是独立交付内容；`dist` 中最终 wheel 也已按当前源码重建并逐文件检查，旧 wheel 留在初轮安装证据中。

第二份最终副本已完成 `migration-build-final.log` 的实际构建，并在先切换到新路径、卸载 `/workspace`、确认原源码不可见的 mount namespace 中执行 self-check 和 **10/10 实际 Native 生产测试通过**，详见 `migration-selfcheck-native-final-r2.log`。第一次卸载命令因当前目录仍在挂载内而返回 busy，未将该次当作验收通过；修正工作目录后使用 `set -e` 完整执行并保留两个日志。安装器在依赖协调阶段真实修复了残缺 prefix，SDK CRC、原始 IK、模型、Native 链接均检查通过。这不是复制一个已安装 conda 环境。

最后两项修复后，向 R2 独立环境同步了 375 个最终源码／资源文件并逐项比对 SHA，未复制任何已安装 prefix，见 `migration-postreview-final-source.json`。再次在原 `/workspace` 不可见的独立网络／挂载 namespace 中自检通过；10 项原生回归为 **9 PASS、1 FAIL**，详见 `migration-postreview-native.xml` 和原始用例目录。失败健康流程运行约 8.6 秒，完整周期 **84.4668ms**，其中原始 IK 调用 **78.8390ms／线程 CPU 77.1093ms**，未观察到重叠 GC；该周期没有新 Write，发送／提交保持 430。其他故障回归按预期拒发／不续发。本次结果证明最终源码能在独立路径实际运行，但未完成该次完整生命周期；不能用此前两次 10/10 或主工作区 385/385 掩盖这次时序失败。没有为拿到绿色结果重复尝试。

peer 紧凑采样完成后，R2 又在原工作区不可见的命名空间执行了 **完整 387 项 Linux 回归**，而非只执行 Native 子集。结果为 **385 PASS、2 FAIL、0 SKIP**：完整性测试依赖即时 touch 产生不同 mtime，在 Linux 文件系统同一时间戳粒度内未形成其假设的元数据变化；现用显式 mtime 更新建立前置条件、内容不变，独立副本复测 **14/14 PASS**，没有更改监视器。另一项 Native 健康生命周期在第 177 次尝试前置阶段耗时 **29.0972ms／线程 CPU 28.7787ms**，poll 最大 **0.8725ms**、无重叠长 GC，完整门禁在推理及新 Write 前拒绝。其余所有文件均执行，安装／资源／路径没有缺失，路径证明 digest 与最终公平测量一致。这项时序失败仍保留，不将完整 Linux 回归写成全绿。最终两后端另各完成 30 秒生产生命周期，也不能消除该次失败或替代严格实时验收。

## 8. 复现命令

安装、构建、模式和迁移完整步骤见中文指南。以下为实际验证职责对应的命令；共享 Mac/Linux 目录中必须按指南设置独立 Linux prefix：

```sh
./scripts/bootstrap.sh
./scripts/build_sdk.sh
./scripts/self_check.sh
sudo unshare -n bash -lc 'set -e; ip link set lo up; FALCON_NATIVE_TESTS=1 ./scripts/test.sh --split-files --output-dir evidence/regression-new -- -q'
sudo unshare -n bash -lc 'ip link set lo up; FALCON_NATIVE_TESTS=1 ./scripts/test.sh tests/test_native_production.py -q'
sudo unshare -n bash -lc 'ip link set lo up; .venv/bin/python native/cpp_sdk_binding/test_native.py'
sudo unshare -n bash -lc 'ip link set lo up; .venv/bin/python scripts/profile_production.py --backend both --seconds 30 --scenario lifecycle --label fair-new'
sudo unshare -n bash -lc 'ip link set lo up; .venv/bin/python scripts/profile_production.py --backend cpp_sdk --seconds 600 --scenario lifecycle --label cpp600-new'
```

每次新 label；原日志不覆盖。生成物都在新项目自身，历史目录只用于最终只读比较与来源追溯，不是运行依赖。
