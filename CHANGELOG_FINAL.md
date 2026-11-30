# 最终版本修改前后一一对照

## 当前冻结版本与本次文档发布

最终验收提交为 `dc5ca1ad8f95a360035c2911175624729e40a4cc`，原分支 `fix/remote-disconnect-stand` 保留。本次 `final-deployment` 从该提交建立，仅对 README、中文指南、本变更记录、最终报告和硬件清单更新说明（含隔离A/M证据工具所需同级原仓固定提交与第三方归属）；生产源码、模型／资源、配置、SDK Binding、脚本、测试源码和历史证据与dc5ca1a逐字节一致。未运行新的实验或测试。本节之后的D版本对照及20项／QEMU等描述均为历史阶段记录，最终行为和平台结论以本节及最终报告为准。

| 阶段 | 实际变化与证据 |
| --- | --- |
| `c30fee2` 原生Linux最小修正 | x86_64固定依赖／原生SDK运行库验证；碰撞／快照必要简化；固定起点初始化、既有短接管和pause保PD等。原始算法／模型、历史失败及严格时序NOT_MET保留，详情见最终报告历史部分 |
| `8b58a36`／`7dcb8c6` 隔离物理／遥控验收 | 已审核mode配置比对及真实DDS物理闭环；7dcb8c6仅实验／证据更新，生产代码未改。完整遥控、A/M及异常视频保留 |
| `dc5ca1a` 遥控失联专项 | 仅 `sim2real/minimal/engine.py` 修改生产行为：已完成接管的ACTIVE单纯遥控失联锁存pause，保留正常PD和原Policy站姿；重连须中立＋新中立START，随后新R2及新杆值才运动。其他故障仍硬FAULT；初始化／未完成接管的失联语义不扩大 |
| 同一提交的实验与回归 | 既有 `scripts/dds_sim2sim.py` 扩充遥控序列／真实状态和SDK断连注入，更新两份现有测试；受影响回归200项、完整424项通过。正常600s真实C++ SDK＋DDS＋MuJoCo30000周期无跌倒／跳过；严格间隔15318/29999超20ms，最大21.851477ms，仍NOT_MET |
| 本次发布文档提交（父提交dc5ca1a） | 仅同步上述最终版本说明、操作语义、平台范围和三个视频入口；不改变受测代码、运动准入或任何历史验收结果 |

本轮实际diff：[7dcb8c6→dc5ca1a补丁](evidence/remote-disconnect-validation/final-changes.patch)；此前 [DDS物理验收补丁](evidence/dds-sim2sim/final-changes.patch) 和 [7dcb8c6验收补丁](evidence/final-remote-validation/final-changes.patch) 均保留。D时期补丁仍只解释D时期差异，不代表本次上传另改生产源码。

现有短接管（20个接受周期smoothstep、过渡每步0.2rad限制、最多50个接受周期接轨）早于本次失联修复；其首帧改善和悬空恢复失败边界见最终报告。历史“只拒发、无过渡”的描述不能用于当前版本。三份ONNX、Observation／History、Scale0.25、正常PD、IK／Residual、关节映射、50Hz、SDK通信核心及Pacer在本次上传均未改动。

## 历史D版本对照

对照基准为 D：`FALCON-sdk-special-20261127`。全部开发发生在独立的 `FALCON-G1-Deployment-Final`；A/B/C/D 保留。本文说明行为差异，逐行差异见 [实际统一补丁](evidence/final-changes.patch)，每个文件的前后 SHA、增改／未迁入分类见 [补丁清单](evidence/final-changes.json)。上游 SDK 原树不混入项目补丁，其来源与 SHA 由 `requirements/sdk-sources.lock.json` 和各 `.falcon-source.json` 单独记录。

## 1. 主要功能逐项对照

| 修改文件 | D 修改前 | 最终修改后 | 必要性、依据与性能影响 | 验证及剩余边界 |
| --- | --- | --- | --- | --- |
| `native/cpp_sdk_binding/transport.hpp` | 无完整正式 Native 接口 | 明确 Transport／TestPeer／MotionSwitcher 的状态、遥控、发送结果和生命周期 | 采用官方 HG 35 槽类型；不增加第二套 Policy | 实际 Linux 原生测试；物理执行未验证 |
| `native/cpp_sdk_binding/transport.cpp` | `cpp_sdk` 无可用实现 | 官方 C++ SDK 单次构造、CRC、Write(0)；完整同帧状态；tick／本地序号／年龄；故障锁存；原子撤权；显式关闭 | 参考官方 G1 HG 示例和 DDS Writer。无 500Hz 旧缓存重发；发送前检查源帧、最新状态、权限、期限及匹配 | 20 项原生执行，HG 实收与断连恢复；进入原生 Write 后仍不可抢占或撤回 |
| `native/cpp_sdk_binding/bindings.cpp` | 无完整 Python Binding | NumPy/STL 边界校验、生命周期方法、GIL 释放、真实通信 permit 校验、控制服务 RPC 和隔离 peer | 参考作者 fork 的接口需求，改为同帧快照及一次发送；构造不初始化 DDS | 导入／构造无 DDS、GIL、部分失败和重复关闭测试；真实 RPC 未执行 |
| `native/cpp_sdk_binding/CMakeLists.txt` | 无可构建的正式扩展 | 固定官方 SDK、按 CPU 架构链接、Python ABI、pybind11；扩展和专用 DDS 库安装；可迁移 RPATH | 防止 Mac/Linux 或不同 SDK 头文件与二进制混用；修复原生优先导入时 libstdc++ 解析问题 | Linux ARM64 最终 Python 3.11 实编译与导入；x86 核心为交叉编译＋QEMU |
| `native/cpp_sdk_binding/protocol_smoke.cpp` | 无 | 官方 HG 类型、真实 DDS 隔离收发可执行程序 | 为跨架构链接／通信验证提供真实原生程序，不替代生产链测试 | ARM64 实际执行；x86_64 QEMU 实际执行 |
| `native/cpp_sdk_binding/test_native.py` | 无 | 20 项真实原生测试；不是 Python C++ Mock | 验证原生生命周期、原子快照、CRC、35 槽、时效、GIL、断连锁存等 | 该 3.11 原生专项 20/20；最终生产全套范围见报告；只用回环测试 Topic |
| `native/NOTICE` | 无新增 Binding 的来源归属说明 | 记录官方 SDK、作者 Binding 参考与 Cyclone DDS 的来源及许可证位置 | 保留第三方来源和许可，不改变运行行为 | Git 仓库保留参考快照许可证；下载脚本恢复 SDK／DDS 源树及许可证 |
| `sim2real/minimal/sdk_backend.py` | Python 隔离后端；C++ 为 BLOCKED；新增后端只用于隔离辅助程序 | 两个真实 Adapter；正式模式默认 C++，显式选择且无回退；独立准入先于 SDK 导入／DDS；控制查询／显式释放／复核；一致的权限与状态门禁 | 复用 D 的 BoundedPublisher 和官方类型。C++ 缩小构造／CRC／Write 部分开销，但不声称完整循环一定更快 | Python 协议／实际 DDS、C++ 原生生产链；真实固件 QoS／发送频率仍待审核 |
| 同上，Python 最终 Write 门禁 | 匹配查询前检查权限，查询期间状态可能变化 | 匹配查询后再次检查关闭、撤权、状态、源帧年龄、权限及期限，随后只 Write 一次 | 修复复审发现的最终门禁竞态，不改变正常目标数学 | authority／invalid-state／close 竞态回归均拒绝底层 Write |
| 同上，Python 订阅路径 | SDK queueLen=1 工作线程交付后打时戳；上游对空 take 直接索引 | 固定源 SHA 保护的项目实例适配器，空 take 安全返回；直接有界读取并处理同帧，不创建交付队列线程；异常撤权 | 修复实测 `samples[0]` IndexError，避免队列延迟把旧反馈重新标新；不改系统或官方 SDK Python 文件 | 空／非法样本／读取异常／关闭回归＋两平台实际 DDS 回归 |
| `sim2real/minimal/state.py` | HG 映射与已有 Watchdog | 增加 Native 元数据摄取；保留原接收时刻和序号；拒绝 mode_pr 非 PR、35 槽非有限数据；无效新帧替换旧有效帧 | C++ 与 Python 状态语义一致，轮询不刷新年龄；29 个不同值验证映射 | 时间保持、非同一顺序映射、CRC／模式／NaN／健康回归 |
| `sim2real/deployment.py` | 无正式 SDK 生产生命周期 | 正式 CLI 共用生产核心；准入、模型、单实例、完整性、首帧、所有权、输入、Engine、监督器、日志、退出清理 | 把真实 Adapter 接入业务链，复用原监督器，无每周期额外推理进程 | 单元夹具与真实隔离 Native 生产链分别记录；真实对象创建前拒绝未授权模式 |
| `sim2real/admission.py` | 真实模式固定阻断，无法完成有条件正式业务 | 独立 Ed25519 审核、固定管理员信任根、机器／环境／源码／模型／配置绑定、scope 分离及动态撤权 | 代码实现与硬件授权分离；周期内只检查内存状态及监视结果，不读取签名文件 | 测试密钥只在 pytest 内存和临时目录，未部署可信密钥或生成实验室批准 |
| `sim2real/commands.py` | 主要依靠原始键盘与遥控器 | 有界语义命令与 60ms 死信通道；不暴露 SDK，不允许绕过 Engine | 独立 FALCON 可被上层程序调用；保持原 stand／velocity／height／waist／IK 含义 | 维度、范围、期限、覆盖、锁存、溢出及拒绝非法命令测试 |
| `sim2real/minimal/engine.py` | 可靠离线事务核心；真实模式直接阻断 | 复用原核心，增加已审核 real 授权、原始算法限制、接管拒发上限、Write 后撤权复核；接受账本与算法提交分离 | 不改正常 IK／ONNX／Residual／PD／频率；保留不能撤回在途消息的事实 | 真实模型＋IK 回归、异常回滚、原生生产链、已接受后撤权测试 |
| 同上，首次 ACTIVE 检查 | 接管事件周期才计算 takeover delta；事件被跳周期消费可能漏检下一包 | `takeover_pending` 保持到首次 ACTIVE 事务成功提交，跳周期不能清除 | 独立复审发现并修复的确定性边界错误；不平滑、不改 Action Scale、不放宽周期门禁 | policy 事件遇到 30ms 采样跳过、下一周期 0.2rad 目标仍拒发，sent／commit 均为零 |
| `engine.py`、`deployment.py` 的状态时钟顺序 | 周期开始先保存 now，随后读取快照；复制期间新到帧的时间可晚于旧 now | 快照读完后采样检查时钟；正式只读模式同样修复。采样周期与完整预算仍使用原始周期起点 | 最后 Linux 全套捕获约 10µs 的假“未来状态”；没有放宽 60ms 年龄或接受真正未来帧 | 新确定性并发读取边界测试与受影响故障／生产／回放回归 |
| `engine.py`、`sdk_backend.py` 的发送截止时间 | Engine 检查完整预算后，Adapter 再从 send 入口起计算 20ms，可能放过原周期期限外的新 Write | 显式 `send_before` 将原完整周期截止时间传到两个真实 Adapter；构包和权限检查继续消耗同一预算，真实模式要求该能力；Python 也消费晚接受标志并撤权 | 避免发送阶段重新获得 20ms；保留已接受包账本，但超期后不提交策略事务 | 专项测试检查绝对期限、构包延迟后零 Write；已进入 Write 的调用仍不可撤回 |
| `sim2real/minimal/__main__.py` | 原离线 CLI，SDK 只由辅助脚本触发 | 统一 self-check／dry-run／sim／soak／replay／readiness／sdk-test／real-readonly／real；C++ 默认；显式 review／release 请求 | 形成正式入口，无跳过审核参数；真实模式拒绝离线诊断替代算法 | 默认自检、模式选择、未授权前置拒绝及生产生命周期测试 |
| `sim2real/minimal/runner.py` | 原离线输入／仿真／回放 | 接入同一有界上层命令，生产 raw trace 可按原算法回放 | 保留已有监督器和 Sim2Sim；不引入新的物理策略 | 原始回放与生产 trace 命令一致；12 秒实际 Sim2Sim |
| `sim2real/round2/study_simulation.py` | D 未携带，但旧足接触回归仍导入它 | 仅保留 C 的纯 MuJoCo 足接触计数／法向力函数，不迁入历史研究入口 | 修复全量回归暴露的缺失模块；没有 DDS 或策略副作用 | 实际 MuJoCo 左脚 fixed child 几何与地面接触回归 |
| `sim2real/round2/tests/test_integrity.py` | 依赖创建后立即 touch 必然改变 mtime | 对临时测试文件显式增加 mtime，保持内容不变 | Linux 原生文件系统可能在同一时钟粒度内复用时间戳；修复测试前置条件，不修改完整性监视器 | 独立副本中 14 项完整性回归通过，原失败保留 |
| `sim2real/round2/tests/test_engine_faults.py` | 断言旧“永久 real motion blocked”错误 | 断言新的独立审核缺失 PermissionError，仍必须在模型／网络前拒绝 | 更新有意改变的失败类型，保留保护本身 | 全量回归及准入测试 |
| `sim2real/round2/tests/test_inputs_contract.py` | 依赖 A/C 历史目录绝对路径或历史快照 | 使用 `tests/reference_original` 内许可与 SHA 固定的必要原始源码夹具 | 算法对照保持独立，运行不再需要历史目录 | 原始动态 IK／ONNX 中间量对照 |
| `sdk_tests/test_backend_independent.py` | 预期 cpp 为 BLOCKED；部分测试对象缺少新增控制字段 | 预期真实实现元数据；缺依赖明确失败无回退；夹具显式补控制字段 | 适应完整实现，保留 D 的 Python 行为测试 | Python 兼容性和实际回环 DDS |
| `sdk_tests/sdk_diagnostics.py` | C/D 与旧 vendor 的固定绝对路径 | 旧 Python Write／有界 Write 对照改为显式源目录和本项目环境；注明不是 C++ 性能对照 | 删除历史路径运行依赖；最终完整对照使用新 profile 工具 | 原故障后只读采样诊断不作为 600 秒运动窗口证据 |
| `sim2real/round2/tests/test_sdk_unmatched.py` | 强制使用 C 的 vendor 布局 | 选择当前项目 `FALCON_LOCAL_PREFIX` 的 Cyclone DDS | 保留实际未匹配行为测试，移除旧目录依赖 | Mac 与 Linux 实际 DDS 回归 |

## 2. 构建、依赖、迁移及证据

| 修改文件 | 修改前 | 修改后及原因 | 验证／限制 |
| --- | --- | --- | --- |
| `pyproject.toml`、`setup.py` | 训练包／部署依赖定义分散 | 独立部署包和 `falcon-g1` 入口；Python 3.11、模型／URDF／网格打包；声明 psutil、threadpoolctl 等实际运行依赖 | wheel 资源检查、独立环境和新目录安装；不承诺训练环境兼容 |
| `sim2real/requirements.txt`、`sim2real/README.md` | 未锁定依赖列表和历史绝对路径说明 | 引导到根目录统一锁、安装器和正式入口 | 不再把旧解释器路径作为用户操作步骤 | 最终指南和 CLI 实测 |
| `requirements/environment.yml`、`runtime.lock`、`build.lock`、`pip-constraints.lock` | 旧环境难复建，原始 IK 的 CasADi 绑定容易缺失 | 固定原始 IK 可用组合、运行／构建版本及传递依赖约束 | Mac ARM64 与 Linux ARM64 真安装；Sim2Sim 发现 threadpoolctl 缺项后补齐并复测 |
| `requirements/conda-osx-arm64.lock`、`conda-linux-aarch64.lock`、`micromamba.json` | 无最终平台完整安装锁 | 精确官方 conda-forge URL／SHA、项目级工具版本 | 与已经执行的环境对应；其他平台未冒充验证 |
| `requirements/sdk-sources.lock.json` | D SDK 固定信息散见报告 | 统一官方 commit、版本和已固定源包 SHA；保留许可证 | SDK 获取核验和实际链接；不能混用别版 SDK |
| `scripts/common.sh`、`bootstrap.sh`、`project_setup.py`、`get_sdk.sh` | 依赖旧 venv／历史 vendor | 项目相对定位、项目独立 conda、源包安全提取、版本验证、DDS 构建、实际原始 IK 检查 | Mac／Linux 全新安装；不修改宿主系统包，不初始化 DDS |
| 同上，安装中断恢复 | 仅凭 conda-meta/history 判定环境已经建立；网络中断可留下 history 而没有 Python | 每次对固定 conda 规格执行协调安装，缺失解释器时按锁重新链接本项目包 | 第二次独立迁移的真实 TLS 中断暴露并修复；保留原失败并实际恢复安装，不复制旧环境 |
| `scripts/install_sdk_python_resources.py` | 官方 setup.py 漏掉 CRC `.so`，Linux ARM `CRC()` 实际失败 | 核对锁定源树、官方资源 SHA 和 ELF 架构，安装到当前项目 prefix；独立 HG CRC 逐字节参考核对 | 官方 ARM CRC 库实际调用通过；不篡改 SDK 源码或系统 site-packages |
| `scripts/build_sdk.sh` | 无完整 build／install | CMake Release 构建官方 C++ 扩展、安装与只读平台验证，可重复执行 | 最终 Linux ARM64 实际执行；Mac 正确拒绝 ELF 构建 |
| `scripts/check_platform.py`、`self_check.sh`、`run.sh`、`test.sh` | 缺少统一的独立检查／启动工具 | 检查模型、资源、SDK CRC、真实 IK、扩展、ABI 与链接；启动正式 CLI／pytest | 检查不创建 DDS；真实通信测试另进隔离命名空间 |
| `scripts/test_all.py`、`test.sh --split-files` | 6GiB Linux VM 的单 pytest 全套因重复求解器分配累积约 5.7GiB 后被 OOM 终止 | 测试文件逐个新进程串行运行，保留全部用例、退出码、JUnit、失败和跳过汇总 | 只改变测试进程生命周期，不改变生产 Engine、模型、门禁或测试标准 |
| `scripts/create_migration_copy.py` | 运行／测试可能引用历史路径 | 只复制可迁移源码及资源，排除环境、VM、缓存、日志和构建；新路径重装 | 独立迁移实测见最终报告；不复制 VM SSH 密钥或 conda prefix |
| `scripts/profile_production.py` | D 仅局部 SDK 对照，无完整 C++ 生产链测量 | 同配置、模型、IK、输入、负载串行新进程对照；所有尝试及各阶段分布；实际 peer；策略线程 CPU／墙钟分离；独立严格 600s 判定 | 保留失败与跳过；修复旧 Native receipt 被重复计入跳过周期的统计错误；无延长权限或降低标准 |
| 同上，长期采样存储 | 初版采样器逐周期保留嵌套字典／小列表，实测失败周期内出现 26.2ms gen2 GC | 已编码 JSON 行与 double 数组保留全部数据，采样编码仍纳入正式完整周期；控制关闭后导出原始捕获，由父进程整理完整 JSON／百分位 | 没有关停 GC、改阈值或延长 3 秒清理；旧失败作为定位证据保留，最终性能使用修复后测量 |
| 同上，隔离 peer 的命令采样 | peer 初版保留六组 35 槽向量及嵌套字典，长期运行存在同类 GC 放大 | peer 同样保留 JSON 行字符串与 double 数组，独立记录 GC／编码／循环成本，关闭后流式输出 | 3 万帧离线诊断旧结构 RSS 295MB／自动 GC 最大 26.4ms，紧凑结构约 52.6MB；不把该诊断当作 600 秒资格，也不推断全部发布延迟均为 GC |
| `scripts/export_final_diff.py` | 无最终逐行补丁工具 | 显式 baseline 输入，生成统一文本补丁与逐文件 SHA 清单；正确标记原文件末尾缺换行；排除环境与 SDK 下载树 | 只读比较工具，不是运行依赖；文档可逐项映射实际代码 |
| `tests/test_deployment_admission.py`、`test_deployment_core.py` | 无正式入口专项测试 | 签名／scope／前置阻断、真实模型和 IK、回放、清理、单实例、发送后撤权、跳周期接管回归 | 明确标注 Python 夹具，不能代替 Native 证据 |
| `tests/test_sdk_final_gates.py` | 无最终竞态／原生元数据专项回归 | 模式、35 槽、CRC、映射、接收年龄、match 后撤权、订阅边界、统计账本 | 真实协议类型＋明确合成边界，另有实际 DDS |
| `tests/test_sdk_cycle_deadlines.py` | 无原周期预算贯穿 SDK 的专项断言 | Engine 到 Adapter 的保守跨时钟期限换算、过期／非法期限拒绝、两个后端发送前超时拒绝 | 不用成功发送后的故障代替发送前拒绝 |
| `tests/test_profiler_storage.py` | 无长期采样对象与报告回归 | 紧凑保留、成功／跳过／失败行及 receipt 不丢失、完整报告重建和异常捕获检查 | 合成测试只验证采样器，不替代实际 Native 性能测试 |
| `tests/test_native_production.py` | 无正式核心的实际 C++ 闭环验收 | 10 项实际 Native ABI／HG／CRC／生产链／501 初始化／遥控与反馈故障 | 仅显式 Linux Native 作业执行；Mac 跳过明示 |
| `tests/reference_original/` | 需要访问历史 A 路径 | 最小必要原始对照夹具＋许可证＋SHA | 不作为生产策略加载来源 |
| `.gitignore` | 忽略 scripts／ONNX 等交付内容 | 显式保留脚本／锁／模型／CMakeLists；只上传精简证据，排除下载依赖、构建、平台环境、VM 与缓存 | 防止版本管理遗漏构建入口或纳入开发环境及超大原始日志 |
| `README.md`、四份主要中文文档 | 上一轮调查／历史报告 | 最终项目入口、逐项对照、真实构建测试范围和硬件阻断 | 旧报告留在历史目录，未覆盖旧证据 |
| `ROUND2_VERSIONS.json`、`SDK_MIGRATION_REPORT.md` | 历史轮次版本和 SDK 调查文件 | 版本来源保留在 `evidence/baseline/ROUND2_VERSIONS.json`；旧调查报告未迁入，最终四份文档提供本轮结论 | D 原文件和旧证据完整保留；补丁列为 omitted 不表示删除 D | 最终基线哈希再次验证 |

## 3. 刻意保持不变的内容

三个原始 ONNX 文件逐字节保持不变。原始单帧 115、5 帧 History、575 输入、29 输出、关节数值顺序、Observation 排列／Scale、Action Scale 0.25、默认姿态、正常 Kp/Kd、50Hz、原始 IK 目标插值与 Residual 数学不变。模型和受保护源文件的实际比对清单见最终报告链接的哈希证据。

主动安全差异包括：非法 mode_pr／备用槽 NaN 拒绝、无效新帧锁存、真实准入、首次接管拒发阈值、发送期间撤权后不提交事务。这些差异用于拒绝不满足条件的执行，没有制造一个新的正常控制算法。约 1.2rad 的原始接管目标跳变没有被模型修改或统一限速掩盖。

## 4. 复现逐行对照

在最终项目根目录，将参数换为实际保存的 D 只读目录即可：

```sh
.venv/bin/python scripts/export_final_diff.py --baseline /保存的D目录 --output evidence/final-changes.patch
```

补丁的 `a/` 为 D、`b/` 为最终项目；新增文件使用 `/dev/null`。`omitted` 表示最终独立交付没有迁入该历史文件，不会删除或修改 D。模型等二进制只记录 SHA，不在文本补丁中改写。下载的第三方原树和开发环境不进入补丁；许可证、版本锁、获取脚本及最终项目中的真实源码仍随项目交付。

最终补丁已在 D 的新临时副本上实际应用，72 项文本变更及历史文件移除均与最终清单一致，见 [内容应用核验](evidence/final-patch-application.json)。该核验没有修改 D。

性能结论必须结合最终报告中的全部分布、跳过／失败和 600 秒结果，不能从“C++ 已实现／构建通过”推导完整实时性或真实运动资格。

GitHub 发布准备只补充忽略规则、README 获取／证据范围说明及第三方许可证路径说明；运行源码、模型和已测部署 digest 未改变。逐行补丁和内容应用核验已按发布内容重新生成。

## 5. 全部变更文件索引

以下按文件逐一列出本轮变更，点击文件名可打开最终源码；具体修改理由见前两节，逐行 `-`／`+` 对照见统一补丁。精确前后 SHA 以补丁清单为准，避免在文档内记录自身哈希形成循环。第三方原树、环境、构建与证据不计入此表。

| 文件 | 对照 D 的类型 |
| --- | --- |
| [.gitignore](.gitignore) | 修改 |
| [CHANGELOG_FINAL.md](CHANGELOG_FINAL.md) | 新增 |
| [CHINESE_DEPLOYMENT_GUIDE.md](CHINESE_DEPLOYMENT_GUIDE.md) | 新增 |
| [FINAL_DEPLOYMENT_REPORT.md](FINAL_DEPLOYMENT_REPORT.md) | 新增 |
| [HARDWARE_READINESS.md](HARDWARE_READINESS.md) | 新增 |
| [README.md](README.md) | 修改 |
| `ROUND2_VERSIONS.json` | 历史文件未迁入 |
| `SDK_MIGRATION_REPORT.md` | 历史文件未迁入 |
| [native/NOTICE](native/NOTICE) | 新增 |
| [native/cpp_sdk_binding/CMakeLists.txt](native/cpp_sdk_binding/CMakeLists.txt) | 新增 |
| [native/cpp_sdk_binding/bindings.cpp](native/cpp_sdk_binding/bindings.cpp) | 新增 |
| [native/cpp_sdk_binding/protocol_smoke.cpp](native/cpp_sdk_binding/protocol_smoke.cpp) | 新增 |
| [native/cpp_sdk_binding/test_native.py](native/cpp_sdk_binding/test_native.py) | 新增 |
| [native/cpp_sdk_binding/transport.cpp](native/cpp_sdk_binding/transport.cpp) | 新增 |
| [native/cpp_sdk_binding/transport.hpp](native/cpp_sdk_binding/transport.hpp) | 新增 |
| [pyproject.toml](pyproject.toml) | 新增 |
| [requirements/build.lock](requirements/build.lock) | 新增 |
| [requirements/conda-linux-aarch64.lock](requirements/conda-linux-aarch64.lock) | 新增 |
| [requirements/conda-osx-arm64.lock](requirements/conda-osx-arm64.lock) | 新增 |
| [requirements/environment.yml](requirements/environment.yml) | 新增 |
| [requirements/micromamba.json](requirements/micromamba.json) | 新增 |
| [requirements/pip-constraints.lock](requirements/pip-constraints.lock) | 新增 |
| [requirements/runtime.lock](requirements/runtime.lock) | 新增 |
| [requirements/sdk-sources.lock.json](requirements/sdk-sources.lock.json) | 新增 |
| [scripts/bootstrap.sh](scripts/bootstrap.sh) | 新增 |
| [scripts/build_sdk.sh](scripts/build_sdk.sh) | 新增 |
| [scripts/check_platform.py](scripts/check_platform.py) | 新增 |
| [scripts/common.sh](scripts/common.sh) | 新增 |
| [scripts/create_migration_copy.py](scripts/create_migration_copy.py) | 新增 |
| [scripts/export_final_diff.py](scripts/export_final_diff.py) | 新增 |
| [scripts/get_sdk.sh](scripts/get_sdk.sh) | 新增 |
| [scripts/install_sdk_python_resources.py](scripts/install_sdk_python_resources.py) | 新增 |
| [scripts/profile_production.py](scripts/profile_production.py) | 新增 |
| [scripts/project_setup.py](scripts/project_setup.py) | 新增 |
| [scripts/run.sh](scripts/run.sh) | 新增 |
| [scripts/self_check.sh](scripts/self_check.sh) | 新增 |
| [scripts/test.sh](scripts/test.sh) | 新增 |
| [scripts/test_all.py](scripts/test_all.py) | 新增 |
| [sdk_tests/sdk_diagnostics.py](sdk_tests/sdk_diagnostics.py) | 修改 |
| [sdk_tests/test_backend_independent.py](sdk_tests/test_backend_independent.py) | 修改 |
| [setup.py](setup.py) | 修改 |
| [sim2real/README.md](sim2real/README.md) | 修改 |
| [sim2real/admission.py](sim2real/admission.py) | 新增 |
| [sim2real/commands.py](sim2real/commands.py) | 新增 |
| [sim2real/deployment.py](sim2real/deployment.py) | 新增 |
| [sim2real/minimal/__main__.py](sim2real/minimal/__main__.py) | 修改 |
| [sim2real/minimal/engine.py](sim2real/minimal/engine.py) | 修改 |
| [sim2real/minimal/runner.py](sim2real/minimal/runner.py) | 修改 |
| [sim2real/minimal/sdk_backend.py](sim2real/minimal/sdk_backend.py) | 修改 |
| [sim2real/minimal/state.py](sim2real/minimal/state.py) | 修改 |
| [sim2real/requirements.txt](sim2real/requirements.txt) | 修改 |
| [sim2real/round2/study_simulation.py](sim2real/round2/study_simulation.py) | 新增 |
| [sim2real/round2/tests/test_engine_faults.py](sim2real/round2/tests/test_engine_faults.py) | 修改 |
| [sim2real/round2/tests/test_inputs_contract.py](sim2real/round2/tests/test_inputs_contract.py) | 修改 |
| [sim2real/round2/tests/test_integrity.py](sim2real/round2/tests/test_integrity.py) | 修改 |
| [sim2real/round2/tests/test_sdk_unmatched.py](sim2real/round2/tests/test_sdk_unmatched.py) | 修改 |
| [tests/reference_original/LICENSE](tests/reference_original/LICENSE) | 新增 |
| [tests/reference_original/manifest.json](tests/reference_original/manifest.json) | 新增 |
| [tests/reference_original/sim2real/rl_policy/base_policy.py](tests/reference_original/sim2real/rl_policy/base_policy.py) | 新增 |
| [tests/reference_original/sim2real/rl_policy/dec_loco/dec_loco.py](tests/reference_original/sim2real/rl_policy/dec_loco/dec_loco.py) | 新增 |
| [tests/reference_original/sim2real/rl_policy/loco_manip/loco_manip.py](tests/reference_original/sim2real/rl_policy/loco_manip/loco_manip.py) | 新增 |
| [tests/reference_original/sim2real/utils/arm_ik/robot_arm_ik.py](tests/reference_original/sim2real/utils/arm_ik/robot_arm_ik.py) | 新增 |
| [tests/reference_original/sim2real/utils/arm_ik/robot_arm_ik_g1_23dof.py](tests/reference_original/sim2real/utils/arm_ik/robot_arm_ik_g1_23dof.py) | 新增 |
| [tests/reference_original/sim2real/utils/arm_ik/weighted_moving_filter.py](tests/reference_original/sim2real/utils/arm_ik/weighted_moving_filter.py) | 新增 |
| [tests/reference_original/sim2real/utils/math.py](tests/reference_original/sim2real/utils/math.py) | 新增 |
| [tests/reference_original/sim2real/utils/robot.py](tests/reference_original/sim2real/utils/robot.py) | 新增 |
| [tests/test_deployment_admission.py](tests/test_deployment_admission.py) | 新增 |
| [tests/test_deployment_core.py](tests/test_deployment_core.py) | 新增 |
| [tests/test_native_production.py](tests/test_native_production.py) | 新增 |
| [tests/test_profiler_storage.py](tests/test_profiler_storage.py) | 新增 |
| [tests/test_sdk_cycle_deadlines.py](tests/test_sdk_cycle_deadlines.py) | 新增 |
| [tests/test_sdk_final_gates.py](tests/test_sdk_final_gates.py) | 新增 |


## 公开分发的第三方归属补充（仅文档）

本补充不修改冻结源码或模型，不更换已有版权头，也不将第三方内容重新许可为MIT。以下原文件来自固定原仓 `a967a6d8494f57777cf8d266a644ac8e45833301`，内容保持不变。

- `humanoidverse/utils/torch_utils.py` 保留原仓旧NVIDIA声明。对应的25个NVIDIA辅助函数可在官方 [IsaacGymEnvs固定源码](https://github.com/isaac-sim/IsaacGymEnvs/blob/aeed298638a1f7b5421b38f5f3cc2d1079b6d9c3/isaacgymenvs/utils/torch_jit_utils.py) 中核对：23个函数AST相同，另两个为装饰器／浮点类型默认值差异；三个球面采样函数为FALCON扩展。官方该辅助代码采用 [BSD-3-Clause](https://github.com/isaac-sim/IsaacGymEnvs/blob/aeed298638a1f7b5421b38f5f3cc2d1079b6d9c3/LICENSE.txt)，其完整声明保留于下方；这不是对专有IsaacGym SDK的再分发授权。本仓库不上传该SDK二进制或安装包。
- 两份 `humanoidverse/data/motions/{g1_29dof,t1_29dof}/v1/accad_all.pkl` 为原仓保留的机器人重定向动作数据，未改动。原始动作采集归属 **ACCAD / The Ohio State University, Open Motion Project**；其 [官方来源及许可说明](https://accad.ohio-state.edu/research/motion-lab/mocap-system-and-data) 标注 [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/)。机器人重定向是相对原始动作的处理，非本次上传新增。根MIT不替代数据许可；未在本次上传加入SMPL模型、原始AMASS档案或声称这些另有受限资源已获授权。
- `humanoidverse/utils/motion_lib/motion_utils/rotation_conversions.py` 保留Facebook版权头，相关PyTorch3D [BSD许可](https://github.com/facebookresearch/pytorch3d/blob/3d749749fd2e234a584009d5cf6d5c5a20c4703b/LICENSE) 完整保留于下方。
- Unitree、CycloneDDS及其他参考源码仍按 `native/NOTICE`、`requirements/sdk-sources.lock.json`、`third_party/reference_sources/manifest.json` 和随附LICENSE各自归属；T1机器人资源保留其Apache-2.0 LICENSE。原始ONNX及机器人资源保持原仓来源，不将根MIT说明扩张为所有第三方权利的保证。

<details>
<summary>NVIDIA IsaacGymEnvs helper code — BSD-3-Clause notice</summary>

```text
BSD 3-Clause License

Copyright (c) 2018-2023, NVIDIA Corporation
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

</details>

<details>
<summary>PyTorch3D — BSD notice</summary>

```text
BSD License

For PyTorch3D software

Copyright (c) Meta Platforms, Inc. and affiliates. All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

 * Neither the name Meta nor the names of its contributors may be used to
   endorse or promote products derived from this software without specific
   prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

</details>
