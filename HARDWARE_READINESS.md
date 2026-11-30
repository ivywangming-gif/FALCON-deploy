# G1 29DoF EDU 硬件准入清单

本项目未获得任何真实机器人连接、控制权释放或运动授权。本次开发没有连接真实机器人，没有释放真实控制权，没有生成实验室授权，也没有提供签名私钥。默认缺少管理员可信公钥及实验室签署的审核文件，正式入口应在创建真实 DDS 对象之前拒绝运行。

正式源码的 **IMPLEMENTED**、某平台的 **BUILD VERIFIED**、隔离环境的 **NATIVE VERIFIED** 和限定范围的 **SOFTWARE VALIDATED** 是不同的软件证据。它们均不能授予 **REAL ROBOT AUTHORIZED**。具体构建、Native 执行及软件测试结果见 [FINAL_DEPLOYMENT_REPORT.md](FINAL_DEPLOYMENT_REPORT.md)。实际 G1 固件行为、实际 Jetson 性能和实验室物理验收仍须由独立人员完成；本文所有硬件项当前均为 **待确认／BLOCKED**。

本文件已按冻结 `dc5ca1a` 同步，`final-deployment` 仅补充文档。本机原生Linux x86_64的隔离600秒成功及遥控失联站姿恢复，均不回填以下硬件审核项；严格采样间隔仍NOT_MET。用户采用起重架部分承重、双脚接地后启动Policy。READY长时间自由承重、悬空撤力及自由下落恢复的历史失败仍未修复，不纳入本轮认可范围。

## 1. 先确认实际设备与目标环境

实验室应记录机器人序列号、实际 G1 EDU 型号、29DoF 机械配置、关节限位与索引、电机型号、额定负载、外接手部及上半身附件，不能仅凭配置文件名确认实物。保留 35 槽 HG 消息、29 个身体关节及 6 个备用槽位的对应检查，采用 29 个不同值验证映射；这类检查应先在隔离端完成，真实验收须另有受保护程序。

目标 Jetson 的具体型号、JetPack、L4T、Ubuntu、Python ABI、glibc 和固件版本当前未知。下列命令仅检查目标计算机本地环境，不创建机器人通信对象：

```sh
uname -a
uname -m
cat /etc/os-release
cat /etc/nv_tegra_release
ldd --version
python3 --version
python3 -c 'import platform, sysconfig; print(platform.platform()); print(sysconfig.get_config_var("SOABI"))'
dpkg-query -W nvidia-jetpack nvidia-l4t-core
```

非 Jetson 主机上，Jetson 专用文件或包可能不存在；应保留实际输出，不填写猜测值。用最终实际解释器运行项目的安装检查，并记录编译器、CMake、Python ABI、SDK commit、扩展二进制哈希和动态库解析结果。macOS arm64 与 Linux aarch64 不具备二进制兼容性；ARM64 虚拟机、容器或 QEMU 执行也不能替代实际 Jetson 上的实时验收。

SDK 来源与版本以 [requirements/sdk-sources.lock.json](requirements/sdk-sources.lock.json) 为准。当前固定官方 C++ SDK2 `b7fec6020eb93d4c059a6edf19905e12a75a8d3d`／2.0.0；Python SDK2 `814556d15970dd2ecf1c9984e845ca02ab07e206`／1.0.1。不得混合其他版本的头文件、静态库或运行库。

## 2. 真实运动前必须逐项取得独立证据

以下名称与 [sim2real/admission.py](sim2real/admission.py) 的审核字段一致。软件只验证签名文件声明是否完整，不能检测人员、支撑、固件保护或场地是否真实符合声明。每项必须关联实验室原始记录、日期、责任人及适用设备；本项目没有将任何一项标为已验收。

| 审核字段 | 实际必须确认的内容 | 当前状态 |
| --- | --- | --- |
| `g1_29dof_edu_identity` | 实物型号、29DoF 配置、附件、关节与 HG 索引一致 | 待确认 |
| `firmware_modes_verified` | 固件版本、HG 字段、`mode_machine`、`mode_pr`、电机模式及 6 备用槽行为；Engine按实际配置／审核的允许mode检查；隔离fixture的mode5不是通用固件值 | 待确认 |
| `sdk_abi_verified` | 目标 CPU、OS、glibc/libstdc++、Python ABI、SDK 头文件/库与扩展二进制匹配 | 待确认 |
| `feedback_rate_verified` | 实际状态反馈频率、抖动、源 tick 行为、CRC、健康字段、接收中断和重启行为 | 待确认 |
| `command_rate_verified` | 实际固件允许的命令频率、丢包容忍和过期消息处理 | 待确认 |
| `loss_behavior_verified` | 网线断开、DDS 中断、控制进程卡死/崩溃、关机、断电时的制造商规定与实际行为 | 待确认 |
| `remote_verified` | 真实遥控器按键、轴方向、帧率、接收时戳、断连与重新连接行为 | 待确认 |
| `independent_estop` | 独立于本进程、网络和推理线程的急停；由在场人员测试并掌握 | 待确认 |
| `fall_protection` | 适合该型号、负载与动作范围的防跌落支撑及机械保护 | 待确认 |
| `clear_test_area` | 隔离实验区、人员分工、操作距离、障碍和跌倒区域、防护及应急流程 | 待确认 |
| `third_party_controllers_absent` | 官方控制服务冲突检查之外，人工排除第三方 DDS 发包器及其他控制程序 | 待确认 |
| `target_600s_accepted` | 实际目标机使用原始模型/IK、50Hz、同等负载和全部门禁的 600 秒验收通过 | 未完成 |
| `takeover_reviewed` | 原始策略接管目标跳变、跟踪误差、力矩饱和与物理响应得到专项审查 | 待确认 |
| `physical_limits_reviewed` | 实物姿态、速度、温度、力矩、关节边界和现有 TEST ONLY 阈值均经实验室审定 | 待确认 |
| `laboratory_human_approval` | 有资格人员独立审阅完整证据并明确批准适用设备、权限与时间窗口 | 尚无批准 |
| `transport_qos_verified` | 下述实际 DDS QoS 与该固件、网卡及网络兼容，失配/延迟/丢包条件已测试 | 待确认 |
| `policy_50hz_single_send_verified` | 固件支持 50Hz 策略每周期单次发送，不依赖未实现的 500Hz 缓存重发 | 待确认 |

现有首帧 0.5 秒等待、反馈最大年龄 60ms、20ms 完整周期预算、采样间隔门禁、姿态/物理范围及初始化包络，仍不能因离线测试通过就视为真实安全参数。不得通过改低策略频率、改模型、放宽阈值或跳过检查来填写“已通过”。

## 3. 接管跳变没有被“平滑解决”

历史 C 物理对照证据中，固定起点线性初始化后的直接接管，在约 **10.02 秒、READY → ACTIVE** 时，**关节 20 `left_wrist_pitch`** 出现最大约 **1.198803rad** 的目标跳变，最大跟踪误差约 **1.207139rad**。这是该仿真样本的目标差值与跟踪结果，不是实物测量，也不是十个速度/高度端点各自的跟踪精度。历史 smoothstep 对照也没有消除接管问题。完整历史证据位置及来源由最终报告记录；最终项目运行不依赖历史目录。

本项目保持原始 ONNX、Action Scale 0.25、原始 PD、Residual Action 和原始正常 IK 数学关系，没有为了画出平滑曲线而增加统一限速或改变策略频率。真实模式增加的 `takeover_max_delta_rad` 是**独立审核后指定的拒发上限**：接管时最终目标与上一条本地接受目标的最大关节差值超过该值，则拒绝发包并故障锁存。该值必须是有限正数且不大于 π；软件并未提供一个已获物理验证的默认值。

该独立拒发上限本身不生成过渡轨迹。当前代码另有已验证短接管：20个接受周期smoothstep向未修改的Policy目标接轨，过渡单步最多0.2rad、最多50个接受周期收敛；不是正常平衡阶段的统一滤波。双脚接地仿真显示首帧突变改善，但后续约1.2rad级动态跟踪误差、悬空恢复失败及姿态敏感边界仍保留，不能称全部解决。接管机制和门禁均不证明实机闭环稳定或阈值以内动作安全。不能把上限设到刚好允许现有跳变，就声称问题解决。选择任何允许接管的阈值之前，实验室必须结合手腕机械结构、负载、力矩、跟踪与防跌落实验形成依据。

## 4. 单次发送、QoS 与故障行为

正式通信采用 **50Hz Policy 每周期单次发送**，没有 500Hz 缓存运动命令后台重发。原始 50Hz 训练时间语义保持不变。是否符合该台 G1 固件要求尚未由目标硬件证明，必须审查 `policy_50hz_single_send_verified`；如固件实际要求其他发送机制，当前条件不成立，不能批准运动。

运动审核文件必须明确绑定已实现的 profile：

`reliable0-volatile-keep1-resource1-lifespan20ms`

其含义是 Reliable、可靠性最大阻塞等待为 0、Volatile、KeepLast 深度 1、单实例及各级资源上限 1、Lifespan 20ms。隔离 DDS 上设置/读取或收包测试成功，不能证明真实固件兼容；必须在受保护硬件验收中测试真实接收端匹配、延迟、丢包、反馈中断及恢复行为。不得把此 profile 当作厂商对所有 G1 固件的要求。

启动阶段等待匹配；运行时不进行长时间匹配轮询，不无限重试，不建立历史 LowCmd 重放队列，故障或撤权后不自动恢复运动。每次发送前仍检查权限、状态有效性、新鲜度和周期预算。DDS 本地接受、测试端实际收到及机器人执行是不同事件。

冻结dc5ca1a仅对“已完成接管的ACTIVE、单纯遥控静默／间隙”复用现有pause站姿路径；本地反馈／SDK／权限／IK／数值门全部仍生效。重连必须新鲜中立＋新中立START授权，确认仍保持站姿，随后才接受新的步行／速度。状态或SDK同时／随后故障仍硬FAULT停发，物理仿真随后跌倒证据保留；这不是安全停车通过。独立遥控topic及真实固件若持续广播旧内容的失联行为仍待验证。

Native Write、操作系统调度和网络传输仍可能延迟。零阻塞参数或 20ms 寿命都不是可抢占的硬实时承诺；已经进入底层调用或已经在途的消息无法由 Python 回滚撤回。本地接受后发生延迟或撤权时，账本保留这次接受，但策略/IK/History 事务不提交。真实断连后机器人采取何种动作，必须根据该固件独立验证。

**固定 PD、零力矩、阻尼模式、停止发送、停止进程或断电，均不是通用的安全停车保证。** 软件故障锁存不替代独立急停、机械支撑及现场人员。实验室必须预先确定制造商认可的应急处置程序，不能由本项目猜测一个“安全停止姿势”。

## 5. 独立审核与签名文件

### 5.1 管理员信任与权限分离

可信 Ed25519 公钥库固定为 `/etc/falcon/trusted_reviewers.json`。程序会先解析该固定路径，再检查解析后文件与整条父目录链：它们必须属于 root，不能为 group/world writable，并拒绝检查到的符号链接。公钥库是 `key_id → Base64 编码的 32 字节 Ed25519 原始公钥` 的 JSON 映射。只有实验室管理员根据独立审核流程部署可信公钥，私钥应由审核方在项目之外保护。

项目不包含生产审核私钥、真实授权文件或可用于生产的已批准样例。测试会临时生成内存私钥和明确标注 `TEST ONLY; NO LABORATORY APPROVAL` 的短时签名夹具；从未将其安装为管理员信任，也不能视为实验室批准。CLI 没有更换信任根、跳过签名或绕过审核的参数。`--review-file` 只选择待验证审核文件，不能自授权限。离线 `authorize_offline()` 不授予真实权限；普通对象伪装的 permit 也不能通过正式门禁。

| Scope | 允许的职责 | 不会自动授予 |
| --- | --- | --- |
| `connect` | 创建签名绑定的真实通信对象所需准入 | 状态读取业务、控制权释放、运动 |
| `readonly` | 反馈读取与控制服务查询 | 释放或发送运动命令 |
| `release` | 在显式请求后允许审核范围内的控制权变更 | 自动释放、运动 |
| `motion` | 满足全部硬件条件后的受保护发送路径 | 自动释放、绕过状态机和最终门禁 |

每份文件必须包含 `connect`；`release` 或 `motion` 还必须包含 `readonly`，因为控制权确认依赖只读查询。`real-readonly` 不处理运动输入、不启用发送、不释放控制权。正式程序从不在 import、构造或普通启动中无条件释放官方控制服务。MotionSwitcher 查询也不能可靠发现任意第三方 DDS 发包器，仍需人工检查。

控制服务在启动、显式释放和启用发送前复核；`control_confirmed` 是这次确认及本地撤权状态，不是对其他控制器持续排他性的证明。不能从这个布尔值推断现场没有其他发包程序；实验室必须约束运行期间的控制服务与第三方程序变化。

### 5.2 文件结构与绑定字段

外层 JSON 必须恰好包含 `key_id`、`payload`、`signature`。`signature` 是审核方对 `admission.canonical(payload)` 字节所作 Ed25519 签名的 Base64 编码；canonical 使用排序键、无额外空白的 JSON，并拒绝 NaN/Inf。不要对另一种排版后的 JSON 字节直接签名。

`payload` 必须恰好包含以下字段，不提供可运行授权示例：

| 字段 | 含义 |
| --- | --- |
| `schema` | 当前 schema 为 1 |
| `review_id` | 非空的独立审核记录标识 |
| `scopes` | 独立批准的权限列表，遵循上述包含关系 |
| `not_before`、`expires_at` | 有限 Unix 时间；有效窗口为左闭右开，长度大于 0 且最多 24 小时 |
| `model_sha256` | 当前受保护 G1 FALCON 模型的实际 SHA-256 |
| `config_sha256` | 最终实际配置文件字节的 SHA-256 |
| `code_sha256` | `deployment_digest()`，覆盖正式源码/native/锁文件/脚本等；不同于仅用于旧证据的 `config.code_digest()` |
| `environment` | `environment_identity()` 的完整返回值，包括 OS、CPU 架构、Python ABI、机器身份摘要、依赖版本及实际原生扩展 SHA-256 |
| `communication` | 恰好包含 `interface`、`domain`、`state_topic`、`command_topic`、`wireless_topic`；真实模式绑定实物网卡、Domain 0 与标准 `rt/lowstate`、`rt/lowcmd`、`rt/wirelesscontroller` |
| `conditions` | 独立硬件审核声明；运动需要上表所有字段严格为布尔 True，另需已审定的 `takeover_max_delta_rad` 及上述 `writer_qos_profile` |

真实审核不能绑定空网卡或 `lo`/`lo0`；隔离 Domain 177 与测试 Topic 属于另一条明确隔离的测试配置，不是获得真实授权的替代方式。审核文件同时绑定机器和环境，迁移、重建扩展、更换配置或依赖后应重新核对并重新审核，不能沿用不匹配的签名。

### 5.3 只读采集审核元数据

在最终待审核目标环境的项目根目录，使用最终安装的解释器执行下列命令。它只加载/校验本地配置、读取文件与包元数据、计算摘要；不调用 SDK Adapter，不初始化 DDS，也不生成签名或授权：

```sh
.venv/bin/python - <<'PY'
import json
from sim2real.minimal.config import load_config, sha256
from sim2real.admission import deployment_digest, environment_identity
c = load_config()
print(json.dumps({
    "model_sha256": sha256(c["model_path"]),
    "config_sha256": sha256(c["config_path"]),
    "code_sha256": deployment_digest(),
    "environment": environment_identity(),
}, indent=2, ensure_ascii=False))
PY
```

采集输出应由实验室独立归档、核对。原生扩展尚未安装时，环境中的 `native_binary_sha256` 为 null，不能将该输出当作最终 C++ 目标机环境已审核。具体 `review_id`、权限、网卡、时间、物理条件与接管上限，必须由审核方根据实际证据填写并在项目之外签署。本文不提供签名或部署管理员密钥的自动执行命令。

程序在创建真实通信对象前完成签名、来源、内容和环境核验，并建立后台完整性监视；启动时再次核对审核/公钥文件摘要。周期门禁只读取已验证权限、期限、撤权状态及监视结果。文件变化、审核过期、监视失效或故障会锁存拒绝；恢复网络或重新收到正常帧不会自动恢复发送。后台轮询有检测间隔，不能视作文件变化的瞬时证明。实验室仍应保护可信文件和目标系统、确保审核时间可信，并制定撤权及现场停机程序。

## 6. 真实目标机的 600 秒验收仍未完成

当前没有目标 Jetson 的 600 秒通过证据。短时 Native 执行、Mac 或 Linux 虚拟机的长测均不能替代此项，也不能回填 `target_600s_accepted`。

后续目标机验收必须保持原始 ONNX、原始 IK、575 维输入、29 维输出、Action Scale 0.25、原始 PD、50Hz 和全部必要门禁。记录所有成功、跳过和失败周期，分别统计状态读取、IK、Observation、ONNX、安全门禁、LowCmd、CRC、SDK Write、反馈间隔、完整周期和实际采样周期的 P50/P95/P99/P99.9/max 及超时次数；区分计算、调度等待和仿真物理时间。失败应保留原始证据与根因，不能只统计成功周期。

只有实际设备、目标计算环境、通信机制、物理响应、独立急停与防跌落条件均完成实验室验收，并由有资格人员明确批准适用权限后，才可由该实验室签署对应审核。本项目的软件开发者和自动化测试不代替这项批准。
