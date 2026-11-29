# FALCON 最小部署修改与原生 Linux 验证报告

日期：2026-11-29。结论：**当前源码可完成隔离 C++ SDK 正式调用链和原始模型的 MuJoCo 闭环，严格 600 秒实时验收仍为 NOT_MET，不具备真实机器人运动验收结论。** 原始 ONNX 完全未改；未连接机器人、释放真实控制权或绕过运动准入。本报告替代本分支旧报告；旧报告和旧失败证据仍在 `e35d262` 基准中完整保留。

## 1. 版本、环境与保护范围

| 对照 | 固定来源与实际执行范围 |
| --- | --- |
| A：原始 FALCON | [LeCAR-Lab/FALCON](https://github.com/LeCAR-Lab/FALCON)，固定 `a967a6d8494f57777cf8d266a644ac8e45833301`；独立目录 `../FALCON-original`，源码未改 |
| E：任务开始时部署版 | [FALCON-deploy](https://github.com/ivywangming-gif/FALCON-deploy)，固定 `e35d262794a2c0e250cf452ba48c479991a91227`；独立 detached worktree `../FALCON-deploy-e35d262`，跟踪源码未改 |
| M：必要修改候选 | 独立分支 `verify/minimal-linux-x86_64`；本报告及 `evidence/linux-x86_64/final-source-hashes.json` 绑定最终文件 |

原生主机：AMD Ryzen 9 9950X、32 逻辑 CPU、RTX 5090；Linux `6.8.0-139-generic`、glibc 2.39，普通内核而非已验证的硬实时平台。策略使用 ONNX Runtime CPU 单线程进行公平对照，**未将 RTX 5090 当作策略加速性能证明**。系统还有用户其他后台任务，没有擅自终止。早期 E 长测与诊断任务、首组 M 压力与物理仿真存在并发负载，均不是空闲主机基准。

复用原有 bootstrap/build/self-check/test/profile/runner。实际安装 Python 3.11.17、Pinocchio 3.2.0（含 CasADi binding）、CasADi 3.6.7、ONNX Runtime 1.23.2、MuJoCo 3.2.7；新增 `requirements/conda-linux-64.lock`，保存实际安装的精确 URL 和 SHA。该锁含 x86_64 microarch level 4，适用于本机，不能声称兼容所有旧 x86_64 CPU。安装、构建和自检日志在本地 `evidence/linux-x86_64/`。

SDK 固定版本不变：C++ SDK `b7fec6020eb93d4c059a6edf19905e12a75a8d3d`，Python SDK `814556d15970dd2ecf1c9984e845ca02ab07e206`。`native/cpp_sdk_binding` 与 E 逐文件无差异；正式后端仍默认 C++，扩展缺失明确报错，不静默回退。

所有 DDS 测试置于独立 user/network namespace，仅启用 `lo`，Domain 177，使用 `rt/falcon_round2/*` 测试 Topic。只读源码检查、安装和编译不初始化 DDS。实际通信的对象是隔离原生 peer。

## 2. 算法和原始 A 基线是否真实

G1 FALCON ONNX SHA-256：

`8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0`

另两份原始 ONNX、115×5 Observation、History、Action Scale 0.25、正常 PD 数值、29 轴数值顺序及 50Hz 策略频率均保持。三模型与 A/E 的哈希对照见 [models.json](evidence/linux-x86_64/models.json)。髋关节名称修正在 E 已存在，仅纠正元数据标签，未交换电机或数值向量。

新增的离线对照脚本 `scripts/compare_control_chains.py` 实际导入 A 的完整构造、`policy_action()`、真实 IK、Observation/History、ONNX 及 `BasicCommandSender` 电机打包；不是只替换初始化公式。设备收发、键盘和限频器在边界被隔离替代，ONNX 统一 CPU 单线程、输入和相位时钟相同；报告记录实际导入文件路径及哈希。A 的原始通信和原始 RateLimiter 不在此离线对照的验证范围内，C++ 通信另测。

1200 帧稳态同输入回放：A/E/M 的 575 维模型输入、29 维原始动作、IK reference、最终目标均逐值相等，最大误差 0。**这证明稳态算法一致，不证明新接管过渡与原始控制行为相同。** M 刻意改变启动发送目标，物理闭环后的 Observation 自然也改变。

首轮串行回放统计（剔除前 10 帧，仅用于诊断，不作为完整部署或实时合格证明）：

| 控制链 | P50 / P99 / 最大计算时间 ms |
| --- | --- |
| A | 1.032 / 1.175 / 1.340 |
| E | 1.647 / 2.109 / 2.991 |
| M（碰撞及事务简化后、最终接管边界修改前） | 1.321 / 1.664 / 2.269 |

证据：[首轮 replay-comparison.json](evidence/linux-x86_64/chains-final/replay-comparison.json)。该 M Engine 哈希是 `f5f86dc8…`，不冒充最终文件。最终冻结版再次执行同样1200帧，四项输出仍全部最大误差0；A/E/M计算P50分别1.040/1.687/1.329ms，P99为1.713/2.372/1.808ms，最大2.351/3.133/2.701ms。最终M Engine SHA `b2e382d0…` 与当前文件一致，见 [冻结版回放](evidence/linux-x86_64/chains-frozen/replay-comparison.json)。

## 3. 额外碰撞检查的来源、范围和消融

原始 `get_q_tau()` 显式传 `collision_check=False`。正式 29DoF 策略实例化的是 `G1_29_ArmIK_NoWrists`；其覆写的 `solve_ik()` 本来就使用短路 `and`。因此活跃 A 每周期没有碰撞查询，E/M 额外执行一次外层查询。父类中的位运算 `&` 不是这条活跃路径的重复计算根因，本轮没有据此改 IK 求解公式。

来源追踪能证明：这项外层碰撞、可达性和原双快照机制在 **C 轮最小部署 `FALCON-minimal-round2-20261125-231114` 或更早** 已存在；D 轮说明 Engine 未改，已有 `final-changes.patch` 的 D→final 差异也没有首次加入这些机制。仓库 `e35d262` 是根提交，发布树缺少声称的 `ROUND2_VERSIONS.json` 和 B/C 连续提交，故**无法凭现有证据精确断定首次加入轮次**，不编造提交归因。

保护范围必须限定：当前几何检查是 **8 个肩/肘 IK 参考轴、其余 21 轴锁零** 的碰撞对判定。它没有检查真实全身姿态、最终 29 轴 ONNX residual 目标、接管插值轨迹、扫掠体积或外部障碍物。可达性仅核对本周期原始插值目标的双手位置残差 ≤0.05m，不验证朝向和最终手部 waypoint。它们能拒绝部分无效参考，不能称为全身运动安全证明。

历史严格 600 秒失败原件保持：第 1797 次尝试前仅 1796 次成功，约 36 秒中止；碰撞查询 **20.9338ms**，完整周期含外围采样 **27.4173ms**，没有该失败周期的新 Write。原有证据 [finalpeer-600-analysis.json](evidence/finalpeer-600-analysis.json) 中 Engine 包装边界另记 27.3539ms；两者测量边界不同，不混用。该次高线程 CPU 开销不能仅凭本轮优化就归因为 Python 遍历；主机/VM/求解器尾延迟仍需分别看。

完全离线 lo-only 消融逐项关闭额外检查，保留相同输入、真实 ONNX/IK和数值对照；这些开关只存在于诊断脚本，正式路径没有新增关保护参数。各 1200 帧：

| 离线诊断 | E P50 ms | M P50 ms | 数值结果 |
| --- | --- | --- | --- |
| 碰撞关闭 | 1.174 | 1.163 | 与 A 相等 |
| 可达性关闭 | 1.802 | 1.346 | 与 A 相等 |
| 两者关闭 | 1.164 | 1.136 | 与 A 相等 |

跨次运行有噪声，不能把表格相减当作严格因果上界。直接组件测量中，E 碰撞约 0.472ms，M 约 0.180ms，可达性约 0.013ms；双关闭试验中 A 仍保留一次 72.067ms 的 IK 尾延迟，关闭新增检查不保证实时。原始消融日志保留在本地 `evidence/minimal-linux/chains/ablation-*`。

## 4. 最小修改与保留的保护

| 机制 | 本轮处理、依据与成本 |
| --- | --- |
| 碰撞 | 改用 Pinocchio 原生 `stopAtFirstCollision=True` 返回布尔值；模型、q、几何、碰撞对和外层拒绝不变。生产只消费布尔值，无消费者依赖遍历后的全部 collisionResults。无碰撞时原生仍须检查全部碰撞对；正常通过路径主要省去Python逐对读取/遍历，不能声称所有周期的原生几何工作都提前结束。201 个确定性配置（含碰撞/无碰撞）及实际插值 IK，与独立“全算后 OR”逐项一致 |
| Snapshot/Rollback | 删除候选状态的第二份快照、恢复旧状态再恢复候选的往返；保留唯一周期前快照，任意拒发/异常/迟到/撤权恢复。策略数值状态由控制线程独占，发送成功且最终复核通过才提交 History/初始化/接管进度 |
| 可达性 | 保留原插值位置残差检查，没有改成比较远端 waypoint；成本小，范围有限，如上一节 |
| 日志 | 保留有界队列、深拷贝隔离、写线程健康、磁盘预算和故障环；未改写日志体系。SDK 压力运行前台 record P50 约 0.121ms，最大 2.965ms；后台磁盘等待不应当直接算为控制线程执行时间，也未隐藏 |
| 其他计算 | 初始化/HOLD 仍运行原 IK/ONNX并维护 History；不跳过这些计算。保留发送前新鲜度、权限、完整性复核，避免推理期间变化漏检；不缓存真实状态假装更新 |
| 接管 | 增加仅入口期的短过渡，详见下一节；每次成功接受才推进，最多 50 个接受周期，未收敛故障停发 |
| Linux 依赖 | 补 x86_64 锁，统一到已有固定官方 DDS 运行库，未改 SDK/Binding/上游源码 |
| 测量与回归 | 对原 profile 工具增加复用现有 Pressure 的选项；增加一份 A/E/M 离线脚本和少量直接验证本轮行为的用例，不增加运行工程模块 |

实际长测中 M 碰撞 P50 0.271ms / max 3.451ms，单快照 P50 0.029ms / max 0.628ms，可达性 P50 0.027ms / max 2.638ms。不同姿态与负载下不能以稳态中位数承诺最坏执行时间。

## 5. 原始风险、既有修复与剩余限制

| 风险 | 原始 A 的问题 | E/M 的处理与验证边界 |
| --- | --- | --- |
| 首帧缺失 | 状态初始为 None，控制调用直接取用 | 有效首帧等待最多 0.5s，无有效首帧不发；原生 missing/CRC 用例覆盖 |
| 状态陈旧 | 复用最近帧，无接收年龄、CRC和源 tick 进度门禁 | 原子帧及原始接收时间；60ms 年龄/进度门禁，坏帧、重复/乱序、NaN 和失联锁存；60ms 是部署阈值，未称为固件保证 |
| 髋名称错误 | YAML 把索引 0/2、6/8 的 pitch/yaw 名称写反；训练和 SDK 索引为 pitch/roll/yaw | E 已改标签并校验顺序；数值/恒等映射未重排，不能声称原始此链实际交换了电机 |
| 控制冲突 | 无 MotionSwitcher 检查和独立运动准入 | E 已有启动查询、显式 release 权限、单实例与最终本地撤权检查；本轮没有真实 release。运行中本地 control_confirmed 不能自动发现其他主机新 writer/外部抢占，仍需硬件验证与现场排他 |
| 初始化 | 每步从最新实际 q 向默认姿态插值，时序和末端不明确 | E 固定首帧 init_start，501 接受样本覆盖 500 周期，正常 PD；初始化/拒发进度回归保留 |
| 普通停止 | no_action 分支把 kp/kd 清零 | E/M pause 清运动命令、保持 ACTIVE 平衡和正常 PD；是暂停运动，不是断电急停。A 闭环 stop900 后917跌倒，E/M能继续 |
| 异常退出 | 只处理 KeyboardInterrupt，没有统一 finally 清理/故障联动 | 故障锁存、撤权、关闭通信、监督器/信号清理，不自动恢复；在途已接受包不能撤回，停发不等于硬件安全停机 |
| IK 异常 | 原始活跃求解器捕获错误后返回有限 fallback，可能继续用于策略 | **E 已将异常重新抛出**，原 fallback 后续不可达；M 未改此机制。外围 shape/finite、碰撞/残差及事务回滚保留。实际IK正常链、求解后异常注入、ONNX异常及拒发/迟到回滚用例覆盖；原生求解器异常抛出机制经源码核实 |
| SDK 通信失败 | Write 结果未检查，收包停滞无 watchdog | 匹配、首帧、CRC、新鲜度、绝对发送期限、接受账本、迟到撤权；无自动 Python fallback/旧运动重发。隔离通信成功不证明真实固件、RPC、急停全正确 |

上述必要状态、模型校验、测试和部署组织在 E 大部分已完成，本轮复核后保留。仓库固定参考材料（包括 `hang0610/unitree_sdk2` binding 与官方 `unitree_rl_gym`）只用于必要接口/首帧/默认姿态/部署组织对照；未移植无关感知、规划、相机或新运行架构。

## 6. 初始化与 Policy 接管的原始模型闭环

此前 E 的约 1.2rad 跳变是实际目标差异，单靠运动准入拒发不算解决。A/E 同场景诊断中首步分别约 1.347/1.194rad。离线研究还发现：2 秒全轴慢过渡虽把首步压至约 0.000378rad，却在约 1.02 秒 ACTIVE 后发生倾角故障；持续限制训练平衡响应会破坏平衡，不采用。保留 `transition-study.json` 与参数 sweep 失败原件。

M 方案：READY→ACTIVE 记录上一已接受目标；20 个接受周期 smoothstep 混入每周期最新原始策略目标，仅接管期间每轴最多 0.2rad/接受周期；实际加入 live policy 后立即恢复原始响应，不做全程限速。50 个接受周期仍未接上则故障，禁止无限过渡。20/50/0.2 是根据本次 MuJoCo 研究选定的经验部署参数，**不是官方训练或硬件速度/力矩安全界限**。实际准入另行签名的最大接管步长继续逐包检查，没有调大或绕过。

最终当前核心的 600 秒 MuJoCo trace：首个 ACTIVE 目标步长 **0.008776rad**，第 22 个接受周期接轨，入口期间最大约 0.2rad。初始化阶段显式支撑 fixture，10.020s 接管后撤除；使用原始模型、IK、PD、0.005s×4 物理步，之后周期性前后/侧向/转向及暂停，完成 600 秒、不跌倒。最小高度 0.7233m、最大倾角 0.0542rad、无力矩裁剪；最大跟踪误差仍 **0.966rad**，全程后续目标单步最大 **0.4345rad**。不能称为全程 0.2rad 限制或已证明硬件力矩安全。

完整 A 对照保留：相同植入初始扰动、初始化/撤支撑/走动/暂停脚本中，A 因暂停清零 PD 在第917步跌倒；E 能完成24秒、但首步仍1.194rad。M 32秒诊断首步0.008656rad、暂停正常PD并完成；这份旧 Engine 仅差后续50周期未收敛边界，不用其文件哈希冒充当前版，当前版由上述600秒trace和新增对抗用例覆盖。离线公平比较关闭 deadline 门仅用于诊断，正式部署及600秒验收没有关闭这些门禁。 最终冻结源码再次串行执行完整A/E/M同场景32秒比较：A仍在917步因暂停后跌倒，E与M均完成1600步；首步分别1.346819/1.193913/0.008656rad，M最小高度0.7290m，暂停PD正常。M文件SHA与当前一致，见 [冻结版闭环对照](evidence/linux-x86_64/closedloop-frozen/closed-loop-comparison.json)。

## 7. C++ SDK 与依赖故障的真实结果

实际 Linux 编译、Binding 导入、HG/CDR、独立 CRC、29 个不同轴值、35 slot 中末6轴全零、匹配和实际单次 Write/peer 接收通过。现有原生协议测试 **20/20**，完整生产链原生用例 **10/10**；测试进入 `sim2real.deployment.run_session`、原 IK/ONNX、Engine、最终门禁、真实 C++ Write 和监督清理。

早期 E/M 回归出现 missing-NIC 子进程 `SIGABRT`。定位为 bootstrap 自编译 CycloneDDS 0.10.2 在配置日志中向移动后的缓冲区指针仍传 `snprintf(...,256,...)`，触发本机 GCC/glibc FORTIFY；合法 `lo` 配置同样可触发，与网卡名长度无关。上游已有[对应修复](https://github.com/eclipse-cyclonedds/cyclonedds/commit/7c5e790091b923db60aec82e777c28ef8aaf4dc3)。临时副本只修剩余长度后两个不存在网卡及 lo 均正常，原已装依赖未被打补丁，编译保护/日志未关闭。[诊断原件](evidence/linux-x86_64/sdk-error/diagnosis.json)

这是旧依赖缺陷被本机编译/平台暴露，加上安装组织允许两套 DDS 运行库，不归为 ONNX 或 C++ Binding 缺陷。本轮 `common.sh` 使 Python 诊断加载已安装 C++ SDK 同一官方库，拒绝已有错误目录/跨环境链接；官方库 SHA `4038630c231412f7b34a2ea60df192bbdebd0a57f22ac7f35c1b6d28323e695c`。脚本实测加载路径与 SHA 已记录，missing-NIC 测试保持原样通过。Linux 必须先 build，再通过项目脚本运行；裸 Python 的未统一环境不在保证内。

完整回归：[M-runtime-suite/summary.json](evidence/linux-x86_64/M-runtime-suite/summary.json) **394/394 通过，0 跳过**。保留所有早期失败：E 387项中2失败；M首轮391项中1失败；M-final-suite394项中2失败（DDS缺陷及并发任务占用单实例锁、该次remote-invalid实际为0周期），后续串行复测不删除这些记录。通过数量只用于证明既有路径被执行，不能代替实时或硬件结论。

## 8. 600 秒与实时性验收

严格规则保持：功能满600秒、完整计算≤20ms、实际采样间隔≤20ms、零跳过分别判定；全部满足才称严格通过。测量边界、采样器开销、每次成功/跳过/失败均保留，不重启补足失败窗口。

| 运行与范围 | 周期/功能 | 完整计算最大 ms | 实际间隔最大 ms；超20ms数 | 严格结论 |
| --- | --- | --- | --- | --- |
| 历史 VM finalpeer 600s 申请 | 约36秒、1796成功后失败 | 27.4173 | 原失败原件保留 | NOT_MET |
| 本机 E 600s HOLD + C++ 固定状态 peer | 30000成功、0跳过 | 10.8769 | 23.9574；15006/29999 | NOT_MET |
| 本机当前 M 600s 压力生命周期 + C++ 固定状态 peer | 30000成功、0跳过 | 9.3664 | 23.4905；14989/29999 | NOT_MET |
| 最终冻结 M 600s 压力生命周期 + C++ 固定状态 peer | 30000成功、0跳过 | 12.3009 | 22.9022；14897/29999 | NOT_MET |
| 本机当前 M 600s MuJoCo运动，无DDS | 30000成功、0跳过 | 10.7315，含物理步 | 24.4336；15119/29999 | NOT_MET |

M压力使用已有2个CPU worker和128MiB内存worker，完整初始化/READY/接管/速度/暂停，peer收到30000包、无错误并关闭；**peer反馈固定、不跟随目标，不是物理运动证据**。MuJoCo验证物理运动但没有DDS；两项首组同时运行，不能拼成“同一次DDS闭环机器人600秒”。最终冻结版再次串行压力运行结果在下方补记。

另外，`M-final-profile/M600` 申请600秒但仅4568接受、4569次FAULT，因为我在运行期间修改了 Engine，完整性监视正确中止。该次约91秒，既不是600秒通过，也不是碰撞计算超时；保留原件。初次M600启动与其他任务的单实例竞争也保留，不当作完成性能测试。

**严格实时性不合格。** 有训练/原始实现依据的是名义50Hz：[原始BasePolicy](https://github.com/LeCAR-Lab/FALCON/blob/a967a6d8494f57777cf8d266a644ac8e45833301/sim2real/rl_policy/base_policy.py) 默认50Hz，[训练/仿真配置](https://github.com/LeCAR-Lab/FALCON/blob/a967a6d8494f57777cf8d266a644ac8e45833301/humanoidverse/config/simulator/mujoco.yaml) 为200Hz/4。未找到“每次实际唤醒必须绝对≤20.000ms”的官方训练/固件规定。官方固定 SDK [G1低层示例](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/example/g1/low_level/g1_ankle_swing_example.cpp) 使用2ms周期，不能据此推导50Hz直接发包已经符合所有固件要求。目标G1 watchdog与单次50Hz写入的真实约束仍未验证。

补充评价建议独立于原通过标准：同时记录绝对计划时刻偏差、实际周期分布、完整执行时间/线程CPU、最坏连续丢期、反馈年龄、通信匹配/送达和固定模型闭环稳定性。普通Linux绝对sleep存在唤醒/时钟抖动；A/E/M的短时同机闭环即使计算远小于20ms，也都有间隔超过20ms。该证据支持分别诊断执行预算与调度抖动，**不授权放宽原标准，也未将25ms现有跳过门槛改称新验收标准**。应在目标控制电脑/实时调度配置及实际固件确认后，另立可验证的容差；本次不宣布新的实时等级合格。

最终冻结版 C++ 压力运行：[M600final.summary.json](evidence/linux-x86_64/M-final-runtime-stress/M600final.summary.json)。完整600秒、30000接受/History/peer接收，0失败、0跳过、8个生命周期输入；计算P50 2.491ms / P99 4.146ms / max 12.301ms。实际间隔P99 20.044ms / max 22.902ms，14897/29999超过20ms，仍为NOT_MET，工具退出码1是严格判定失败。压力worker全部正常退出，监督子进程关闭。此轮没有与本任务的物理仿真或回放并发；未消除系统其他用户任务。冻结核心digest `c8751e10…`、完整部署digest `48adf363…`，与当前源码一致。

## 9. 是否完整、还缺什么

现有软件部署调用链完整：安装锁、构建、模型资源、入口、原策略/IK、反馈/控制状态、C++通信、最终门禁、日志、异常监督与退出均实际执行；本轮没有重新工程化，也没有改写已有Binding。普通暂停保持PD，异常撤权与清理经必要注入验证；SDK已接受的包不可撤回，这一边界未被“事务回滚”掩盖。

尚未验收：目标G1/Jetson或最终控制机、实际NIC与网络负载、固件版本/模式、MotionSwitcher真实查询与释放、其他主机writer争用、实际关节符号/零位、50Hz单次发送与固件watchdog、SDK/QoS的真实送达和停发后行为、独立急停、支撑撤除/接管的实际力矩速度、摔倒保护、物体接触/外力任务，以及全身碰撞和路径安全。**当前代码可以继续离线验证，不能据本报告授予真实运动权限。**

## 10. 复现与证据保留

先安装、构建，再在只含lo的namespace串行测试；每次使用新输出目录/label，不覆盖失败：

```sh
./scripts/bootstrap.sh
./scripts/build_sdk.sh
./scripts/self_check.sh
unshare --user --map-root-user --net bash -lc 'set -euo pipefail; ip link set lo up; FALCON_NATIVE_TESTS=1 scripts/test.sh --split-files --output-dir evidence/recheck-001 -- -q'
unshare --user --map-root-user --net bash -lc 'set -euo pipefail; ip link set lo up; source scripts/common.sh; "$FALCON_PYTHON" native/cpp_sdk_binding/test_native.py'
unshare --user --map-root-user --net bash -lc 'set -euo pipefail; ip link set lo up; source scripts/common.sh; "$FALCON_PYTHON" scripts/compare_control_chains.py --mode replay --steps 1200 --output-dir evidence/chains-001'
unshare --user --map-root-user --net bash -lc 'set -euo pipefail; ip link set lo up; source scripts/common.sh; "$FALCON_PYTHON" scripts/profile_production.py --backend cpp_sdk --seconds 600 --scenario lifecycle --pressure --label cpp600-001 --output-dir evidence/cpp600-001'
unshare --user --map-root-user --net bash -lc 'set -euo pipefail; ip link set lo up; scripts/run.sh sim --seconds 600 --label sim600-001 --output-dir evidence/sim600-001'
```

A/E离线比较需先取得第1节固定的两个独立源码目录；脚本允许显式 `--original`/`--existing`，不把这些目录作为正式部署运行依赖。

单份本报告附机器可读摘要，完整逐周期trace/peer/采样zip与日志在本机 `evidence/linux-x86_64` 和 `evidence/minimal-linux` 保留（GB级原件未全部加入Git）。基准原始600秒失败证据不变；没有清理/篡改失败，Git仅保留必要源码、精简摘要与来源哈希。
