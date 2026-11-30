# FALCON 遥控器失联专项修复及最终冻结

日期：2026-11-30。保护基准 `7dcb8c6` 与原分支 `verify/final-remote-freeze`，本轮独立分支 `fix/remote-disconnect-stand`。以下为最终有效结论；前轮报告完整保留在文末历史折叠区，旧的“生产零修改／遥控失联即FAULT”描述仅对应前轮版本。

**结论：采用已验证的最小修复。已完成正常Policy接管后的单纯遥控失联，锁存为遥控暂停并复用现有站姿平衡路径；五种隔离物理工况均恢复站立。重连不会自动恢复旧速度或步行模式。其他故障仍锁存FAULT、停发。正常600秒真实C++ SDK＋DDS＋MuJoCo闭环完成，无跌倒或周期跳过。严格采样间隔仍为 NOT_MET。真实硬件准入仍 BLOCKED，未连接或驱动真实机器人。**

本次GitHub发布说明：`final-deployment` 从已验收提交 `dc5ca1ad8f95a360035c2911175624729e40a4cc` 建立；其后仅独立更新五份根目录文档，使版本、遥控操作和历史范围一致。生产／测试源码、模型及历史证据均保持该提交内容，未运行新实验或测试；严格NOT_MET及硬件BLOCKED不变。完整修改记录见 [CHANGELOG_FINAL.md](CHANGELOG_FINAL.md)。

## 实际故障和最小修改

旧调用链为 `run_session → transport.poll → Input.remote → Engine.cycle`：遥控本地接收年龄超过60ms，或新报文揭示已发生的60ms间隙，直接抛错 → `fault()`撤销发送权 → 会话finally退出。桥继续执行最后一包正常PD目标，停止获得Policy反馈更新，随后跌倒。

同条件补测 `B-forward` 使用独立worktree的**完整冻结7dcb8c6生产代码**，不是原A或替换初始化公式的代理。与候选 `M-forward` 的初始qpos、default/grounded、11.0s撤fixture、11.1s START及逐项遥控序列完全相同，均经真实C++ SDK/DDS和原MuJoCo PD桥。旧版19.060205s触发 `remote disconnected`，953包接受/接收后停发，19.879947s跌倒。最后成功周期反馈年龄约0.097ms、tick21305，SDK native调用接受、未撤权/未迟到；fault轮原状态及控制权门已通过，raw input仍确认本地控制权。**fault轮没有新SDK Write，timing中的receipt沿用上一成功周期，不能当故障瞬间SDK探针或真实固件排他证明。** 本例没有证据表明状态或SDK故障先迫使退出；主要问题是将单纯遥控静默升级为完全退出闭环。

仅一份生产文件改变：

- `sim2real/minimal/engine.py`：增加遥控暂停锁存和新鲜中立＋START重新授权；仅在 `ACTIVE` 且既有takeover完成时复用普通pause（stand0、三速度0、正常PD、原IK/ONNX闭环）。锁存每周期强制暂停，旧杆值、旧按钮或其他排队输入不能恢复运动；同周期失联优先于授权。未新增控制器、线程、阶段、调度器或SDK回退。
- `scripts/dds_sim2sim.py`：仅扩充既有隔离实验适配器的原始遥控序列、实际HG停止发布、实际LowCmd订阅关闭及遥测；不改原PD积分或伪造固件watchdog。
- `sim2real/round2/tests/test_engine_faults.py`、`test_inputs_contract.py`：复用原测试，覆盖失联／重连／同时故障／最终发包门等受影响行为。
- `evidence/remote-disconnect-validation/tools/`：本轮复现、离线分析和视频工具；唯一文字报告仍是本文件。

保留首帧／陈旧反馈、SDK拒发、控制权与独立签名硬件准入、IK／非法值、碰撞／可达性、发送前复检、期限、日志和故障锁存。状态或发送故障不能被遥控恢复清除。HOLD／INITIALIZING／READY及尚未完成接管时遥控失联仍为硬FAULT；未扩大初始化适用范围。单纯遥控暂停保持ACTIVE以便原Policy继续平衡，不在FAULT状态下强行发包。暂停不是通用急停或硬件watchdog替代品。

## 物理闭环结果与重连

全部实验串行运行于独立user/network namespace、仅lo、隔离Domain177与`rt/falcon_round2/*`；真实C++ SDK控制端、真实DDS消息、原HG状态发布／PD执行桥、原G1 ONNX与MuJoCo积分。11.0s撤fixture后无支撑。控制实验全部结束后才分析／渲染，未向真实网络释放控制权。

五条独立40s实验各2000个成功周期／2000个实际DDS接收、零失败／跳过／跌倒。19s停止遥控发布，约19.0602s锁存暂停；下表为21–24s已恢复站姿窗口，各150个物理样本，stand0、三速度目标全0、fixture全0。

| 失联前工况与目标 [vx,vy,yaw] | base最低 m | 实际速度RMS [m/s,m/s,rad/s] | 窗内净xy位移 m |
| --- | ---: | --- | ---: |
| 静态 [0,0,0] | 0.743197 | [0.000015,0.000296,0.002930] | 0.000878 |
| 前进 [0.3,0,0] | 0.742031 | [0.000414,0.000160,0.004133] | 0.000665 |
| 横移 [0,0.3,0] | 0.742065 | [0.001391,0.000276,0.007896] | 0.003421 |
| 转向 [0,0,0.4] | 0.741919 | [0.000725,0.000196,0.009429] | 0.001858 |
| 三维组合 [0.35,−0.25,−0.3] | 0.742298 | [0.000984,0.000562,0.002417] | 0.002102 |

这支持指定工况稳定恢复站立，**不代表瞬间静止**：19–21s真实制动过程存在振荡和降高，运动工况base最低0.718576–0.735280m、两秒净xy位移最大约0.0707m、yaw变化最大约0.12284rad。没有据此发明实机允许停止距离或响应阈值。实际速度按水平机身heading转换，分析yaw对sim_time差分；50Hz记录不包含所有200Hz积分极值。

五条均实际执行同一重连序列：24s恢复旧偏杆仍stand0／锁存；26s中立仅取得待授权资格；27s非中立START被拒绝；重新中立后29.020s左右的**新、中立START边沿**才解除遥控锁存，当周期仍stand0／三速度0。31s新的R2才允许步行，32s新的杆值才运动，37s再切站姿并观察至40s。长按START、旧START、未知组合及重复报文均不能直接恢复旧运动。再次出现接收间隙会清除之前的中立资格。

按键操作补测27s／1350包／无跌倒：18–20s按住A且杆回中仍保持此前vx0.3，这是原有“按键非0不更新速度”语义；20s松键回中后三速度0但stand仍1，23s B+Y才stand0。已有合同与物理结果一致，本轮不改此行为。操作上先松键再回中；回中零速walk仍不等于站姿。

[短测完整摘要](evidence/remote-disconnect-validation/series-summary.json)、[物理量化与所有窗口](evidence/remote-disconnect-validation/analysis/summary.json)、[前进失联响应曲线](evidence/remote-disconnect-validation/analysis/M-forward/response.png)。

## 其他故障保护及正常回归

| 注入 | 原保护触发时刻 s | 接受／实际DDS接收 | 物理结果 |
| --- | ---: | ---: | --- |
| 19s遥控＋状态停止发布 | 19.060148，stale state | 953／953 | 19.791184s跌倒 |
| 19s遥控＋实际SDK订阅端关闭 | 19.002764，SDK send rejected | 950／950 | 19.820812s跌倒 |
| 遥控暂停后21s状态中断 | 21.060105，stale state | 1053／1053 | 23.959091s跌倒 |
| 遥控暂停后21s实际SDK订阅端关闭 | 21.022360，SDK send rejected | 1051／1051 | 23.889063s跌倒 |

四条继续硬FAULT／撤权／退出，无后台续发；这是保护未退化的证据，**不是物理安全停止通过**。失联暂停无法在反馈、SDK或控制权已经失效时保证站立。控制权丢失、IK／NaN、最终门变化及FAULT不可恢复等由受影响和原有回归继续覆盖；本轮没有实际机器人控制权抢占证据。

受影响回归200项与完整冻结回归424项均零失败、零错误、零跳过；完整回归启用原生SDK测试，复用 `scripts/test.sh --split-files`，包含HG／CRC／29轴／生产入口和原异常门。

正常600s复用原 `--scenario motion` **semantic输入**，不冒称全程遥控失联测试；仍走正式 `run_session(sdk-test,cpp_sdk)`＋真实DDS＋原PD MuJoCo闭环，185条输入，30000次成功周期／SDK接受／实际DDS接收，0失败／跳过，无跌倒，物理积分600.2s。包含正常初始化、接管、运动、pause、高度／上身既有专项；未发现这些已测试正常行为的回归，不能推论所有输入或实机无回归。无支撑ACTIVE记录base 0.699848–0.781359m（含0.70/0.75m高度指令），|roll/pitch|max 0.055441/0.045640rad。

**STRICT TIMING = NOT_MET，原标准不变。** 本轮600s实际间隔15318／29999个>20ms，最大21.851477ms；正式完整周期计算最大6.300704ms，0次计算>20ms，0整周期跳过。两种口径不混用。旧600s、27.4173ms／碰撞20.9338ms等失败证据全部保留；不改50Hz、Pacer、调度器或放宽标准，未继续追求零调度抖动。此前关于名义50Hz与严格零抖动缺乏官方依据的调查结论不变，本轮未重新制定实时标准。

[完整回归](evidence/remote-disconnect-validation/final-regression/summary.json)、[正常600s原结果](evidence/remote-disconnect-validation/M-normal-600/summary.json)、[600s独立物理分析](evidence/remote-disconnect-validation/analysis600/metrics.json)、[冻结及保护文件核验](evidence/remote-disconnect-validation/final-integrity.json)。

## 模型、视频与冻结边界

相对7dcb8c6，ONNX／权重、Observation／History／Scale0.25、正常PD、IK／Residual、关节映射、C++ SDK通信核心、50Hz／Pacer／调度、初始化和正常接管代码均未改变。G1 FALCON SHA256仍为 `8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0`；另外两份模型哈希也与基准逐字节相同，见完整性JSON。生产engine冻结SHA256 `d6b5eb4bc5fd3500629a1e8fc46de33adbdef4eeae109a5ec45c26e5e24b3b08`，所有专项和最终回归使用该版本。

实际视频绝对路径：

`/home/ivy/robotics/FALCON-deploy/evidence/remote-disconnect-validation/videos/FALCON_REMOTE_DISCONNECT_COMPARISON.mp4`

[打开并排视频](evidence/remote-disconnect-validation/videos/FALCON_REMOTE_DISCONNECT_COMPARISON.mp4)。1920×1080、30fps、40.233333s、1207帧、原速1×。左侧为冻结7dcb8c6旧处理，右侧为候选，同条件输入；完整显示遥控TX/RX、目标／实际三速度、控制状态、base高度及故障／失联／授权事件。仅saved-qpos＋`mj_forward`离线渲染，无新积分或姿态插值。旧处理200Hz跌倒检测19.879947s，最后50Hz保存姿态19.864949s；之后明确显示LAST FRAME FROZEN与末次控制遥测时间，未伪造后续物理或重连。候选真实显示至40.184s附近的最后物理记录。视频yaw对wall elapsed差分，与数值分析sim_time口径有区别。

已全片解码并核对规格，抽查失联前后、跌倒、旧指令恢复、中立、重新授权及新运动画面，HUD和全身可见。[视频输入与哈希](evidence/remote-disconnect-validation/videos/manifest.json)、[视频核验](evidence/remote-disconnect-validation/video-qa.json)、[原始证据清单](evidence/remote-disconnect-validation/raw-artifacts.json)。JSONL／NPZ完整保留本机，Git记录摘要／spec／分析／哈希／复现工具和视频，未删除旧失败。

本候选按用户实际“起重架部分承重、双脚接地后启动Policy”的使用边界冻结。长时间READY自由承重、高位悬空撤力及自由下落恢复仍为历史未修复／未通过边界，本轮不研究，也不宣称修复。

**剩余目标硬件事项不变**：遥控实际topic／40字节HG来源与固件持续播旧值行为、真机断联watchdog与最后PD处理、独立急停／机械防跌、实际SDK通信失效和控制权排他、实际承重接管／暂停／退出、真实手部负载及健康状态。当前只能检测本地遥控消息静默／间隙，不能识别固件持续广播的新时间戳旧内容。仿真通过不等于真实固件失联保护验证，不授予实机运动许可。完成本次有限修复后冻结，不继续扩展功能。

复现五方向短测（须新output，方向可换static/lateral/yaw/combo；所有命令只在隔离namespace执行）：

```bash
unshare -Urn bash -lc '
  ip link set lo up
  source scripts/common.sh
  "$FALCON_PYTHON" scripts/dds_sim2sim.py --variant M --seconds 40 \
    --remote-scenario disconnect-forward --grounded --release-at 11.0 \
    --output evidence/remote-disconnect-validation/M-repeat
'
```

混合故障加 `--state-stop-at 19/21` 或 `--command-disconnect-at 19/21` 与 `--observe-after-s 4`；实际失败原样保留。600s用 `--seconds 600 --scenario motion`，不指定remote-scenario；完整回归设置 `FALCON_NATIVE_TESTS=1` 后调用既有 `scripts/test.sh --split-files --output-dir NEWDIR -- -q`。完整精确命令见tools/run_series.py、run_final.py，旧版补测由run_baseline.py向未修改的冻结实验适配器提供相同原始消息序列。离线工具与输入SHA随证据保留。

<details>
<summary>前轮完整报告与历史证据（7dcb8c6冻结时，以下结论仅适用于当时版本）</summary>

# FALCON 最终基础运动验收与部署源码冻结

日期：2026-11-29；最终整理 2026-11-30T00:02+08:00。保护基准 `8b58a36`（上一轮完整报告与全部证据仍保留），本轮独立分支 `verify/final-remote-freeze`。原始A固定 `a967a6d8494f57777cf8d266a644ac8e45833301`，E固定 `e35d262`；本轮不测试上层推箱Policy。

| 用户问题 | 本轮直接回答 |
| --- | --- |
| 1. 还有必须修改的软件缺陷吗？ | 在已验证独立遥控topic/正常接地启动条件中，未发现新的确定性生产软件缺陷。失联后物理停止、READY长时间自由承重及硬件兼容仍是阻断，不能称全目标通过 |
| 2. 实际改了什么？ | 生产代码 **零修改**；仅两份既有实验脚本扩充真实遥控消息与测量，新增离线证据工具，更新本报告 |
| 3. R3-1接口完整吗？ | **有条件**：独立WirelessController_路径完整通过仿真；当前未实现HG40字节来源。用户固件是否广播独立topic、真实断联/急停尚未验 |
| 4. 六方向运动？ | **指定正常仿真工况功能通过**，非精准速度跟踪认证；存在串扰与偏差 |
| 5. 三维速度组合？ | 指定组合及反向组合的三个均值响应方向通过；未覆盖全部训练范围或每个瞬时样本 |
| 6. 能稳定站立及停止？ | 三次独立接管后完成连续30s无支撑站姿与恢复站立，存在漂移；零速walk不等于静止，pause保持主动平衡。FAULT停发后仿真跌倒，物理安全停止未通过 |
| 7. 持续异常摆腕/摆臂？ | **未复现用户描述的持续大幅不规律摆动**；小幅腕Residual及慢漂移保留，未读到用户MOV，不能称真机已修复 |
| 8. 下顿/踢腿？ | 接管有短暂降高/屈膝；未复现持续异常踢腿或发软。不是对现场同一根因的确认 |
| 9. 原始Policy保留？ | ONNX、575/29、History、Scale/PD/索引、8轴IK+14轴Residual语义保持；既有短接管/暂停保护有意不同于A，历史悬空恢复回归仍保留 |
| 10. 能冻结源码？ | **可以冻结有明确边界的离线软件候选**；不宣告全工况部署或真实运动资格通过，不再扩展生产功能 |
| 11. 硬件阻断？ | 固件遥控来源、通信watchdog/保持最后PD、急停/防跌、控制权排他、手部负载与腕腰健康、实际承重接管/退出未验；硬件BLOCKED，真实运动NOT AUTHORIZED |

C++ SDK实际通信正常（本轮正式cpp_sdk/DDS闭环，无Python回退）。**STRICT TIMING = NOT_MET；整体Sim2Sim验收为CONDITIONAL，失联物理安全停止为FAIL。**

## 本轮修改、冻结范围及复现

没有修改生产源码、SDK/Binding、状态机、调度器、模型或PD。仅扩充两份既有实验适配脚本 `scripts/dds_sim2sim.py` / `scripts/original_dds_control.py`：模拟端用原桥publisher发布真实 `WirelessController_`；A启用原callback及原 `process_joystick_input()`，保留完整原构造/推理/初始化/发包/RateLimiter调用顺序，仅headless、资源路径/首帧等待/隔离topic及测量适配；M走正式 `run_session(sdk-test,cpp_sdk)`，明确不传input_script、不启用keyboard或command_source。M命令经实际C++ SDK/DDS，A经原Python SDK/DDS；物理端收到LowCmd后用原PD推进MuJoCo，再发布真实新状态。没有直接写Engine速度或内存传目标。

源码在短测前冻结（[冻结摘要](evidence/final-remote-validation/frozen-source.json)），所有实验串行、独立user/network namespace、仅lo、Domain177、`rt/falcon_round2/*`；无机器人连接、控制权释放或准入绕过。完整生产core digest与8b58a36相同；部署总digest变化仅因两份实验脚本也在指纹内。静态完整性见 [最终核对](evidence/final-remote-validation/final-integrity.json)，本轮不重做409项及600秒验证，沿用[前轮回归](evidence/dds-sim2sim/final-regression-combined.json)与[前轮真实600秒闭环](evidence/dds-sim2sim/M-dds-600-001/summary.json)。

三份ONNX原样保留：G1 FALCON `8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0`，T1 FALCON `164c0c483cce4134afc1aaced28ada8d1c1818d1fead9d3800dbb0cdc238ee21`，G1 dec_loco `ffea7587b53aecc6ea8a3fc48dcb575cc73f347be7e918cc4adf2b2501164a0e`。115×5/575输入、29action、History、Scale0.25、正常Kp/Kd、数值关节顺序、原IK/Residual和50Hz保持；前轮1200帧A/E/M逐值一致证据仍有效。

原生Linux x86_64/9950X/RTX5090环境及依赖沿用前轮；CPU单线程ONNX。离线视频在全部控制实验结束后渲染，不把GPU渲染负载叠加到控制实验。不终止其他用户任务、不改系统内核/优先级。

## 遥控器支持范围与官方调查

当前**唯一来源**是独立 `rt/wirelesscontroller` 的 `unitree_go::msg::dds_::WirelessController_`。C++接收4轴并检查finite/[-1,1]、uint16 keys，记录本地接收时刻；Input使用lx/ly/rx。来源固定，无自动选首帧、双源抢占或运行中fallback。官方SDK同固定版本有[独立topic例程](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/example/wireless_controller/main.cpp)；官方G1/[RL Gym](https://github.com/unitreerobotics/unitree_rl_gym/blob/276801e46c5d433564f24658bac64f254b7d2d4b/deploy/deploy_real/common/remote_controller.py)也使用HG `wireless_remote[40]`。后者布局keys[2:4]，lx[4:8]、rx[8:12]、ry[12:16]、ly[20:24]，不是同一transport接口。当前Binding未导出/解析这40字节；**没有目标固件证据说明必须切换，不修改已验证通信核心，也不能称已支持只广播HG的固件**。R3-1型号/2025年4月生产日期不决定DDS来源；须现场只读核实topic、位图、轴符号及失联语义。

软件合同为vx=ly，vy=−lx，yaw_rate=−rx；每轴abs≤0.1置0，超过则原值，无死区重标定/额外缩放。机身局部x前/y左/z上，m/s,m/s,rad/s，+yaw左转。每分量[-1,1]仅对应原仓[训练配置](humanoidverse/config/env/decoupled_locomotion_stand_height_waist_wbc_ma_diff_force.yaml)，不代表全立方组合已验。初次keys0+三轴中立才解锁；按住按钮不重复触发，未知完整位图不拆分，B+Y优先暂停；**有按钮按住时保持前次速度，回中要先松按钮**。本地接收年龄不等于源端生成或端到端年龄；无线断线后固件若继续播旧值，本地新鲜度门不能识别。

已实际阅读[作者部署指南](https://github.com/LeCAR-Lab/FALCON/blob/a967a6d8494f57777cf8d266a644ac8e45833301/sim2real/README.md)及Issue [19](https://github.com/LeCAR-Lab/FALCON/issues/19)、[20](https://github.com/LeCAR-Lab/FALCON/issues/20)、[30](https://github.com/LeCAR-Lab/FALCON/issues/30)、[42](https://github.com/LeCAR-Lab/FALCON/issues/42)。分别提示腕/腰硬件故障、启动抬手、loco_manip失稳、零速漂移的调查方向；无可迁移到用户现场的已确认唯一根因。未照搬第三方增益/模型/环境修改。限定附件、robotics、Downloads、Videos目录未找到IMG_7938.MOV，**未看过该视频**，仅依据用户描述测试持续摆腕而非只查启动瞬间。

## 正常工况与A/M完整遥控对照

最终主验收采用同一输入、真实G1 ONNX、原IK、原场景及原PD，初始化fixture在11.0s解除，START在11.1s发出。default、全29轴`0.015*sin(index)`扰动、仅上14轴`0.012*cos(index)`扰动三次M独立启动，各142s/7100接受周期，无失败、跳过或跌倒；A同条件完整运行。初始化仅把原足部球形碰撞几何近地放置，free-base固定到11.0s；随后全部记录外力为0，不复位、不固定基座。初始fixture不是自由站立证据。

[边界接触记录](evidence/final-remote-validation/ground-contact-boundaries.json)分别列撤fixture前后、START前后原contact/load，以及saved-qpos离线`mj_forward`核实的**两脚–floor几何对**；最后60ms的记录均两脚接地。重算几何与原步进载荷分开，不拿新forward力冒充原积分力。该100ms衔接只在本机这些姿态验证，**不是新的实机允许等待时限**。

连续11.8–41.8s站姿均有完整30s观测（1500点，点间跨度29.98s，边界邻近记录覆盖）；全过程无支撑/ACTIVE/stand0。

| 最终轨迹 | 30s净xy位移 m | 路径 m | yaw变化 rad | base平均/最小 m | 首ACTIVE发送步 rad |
| --- | ---: | ---: | ---: | ---: | ---: |
| M-grounded-default | 0.037550 | 0.055928 | -0.087991 | 0.742750/0.725650 | 0.009215 |
| A-grounded-default | 0.015449 | 0.039413 | -0.028954 | 0.742370/0.716583 | 1.354619 |
| M-grounded-perturbed | 0.041712 | 0.056919 | -0.106758 | 0.742890/0.726456 | 0.009389 |
| M-grounded-upper | 0.066757 | 0.073033 | -0.254320 | 0.742758/0.726643 | 0.008942 |

各阶段去掉起始0.5s后，三个实际速度按水平机身heading计算；yaw为解缠heading对sim_time差分。下表顺序均[vx,vy,yaw]，单位[m/s,m/s,rad/s]。均值方向正确不代表瞬时无反向；完整RMS/误差/符号率和未命令轴串扰在机器摘要中，未发明精度容差。

| 阶段 | 目标 | M实际均值 | A实际均值 |
| --- | --- | --- | --- |
| forward small | [+0.200, +0.000, +0.000] | [+0.157, -0.032, +0.086] | [+0.157, -0.038, +0.087] |
| forward representative | [+0.500, +0.000, +0.000] | [+0.459, -0.036, +0.068] | [+0.464, -0.032, +0.069] |
| backward | [-0.400, +0.000, +0.000] | [-0.484, -0.003, +0.051] | [-0.483, +0.004, +0.044] |
| left translation | [+0.000, +0.300, +0.000] | [-0.052, +0.213, +0.098] | [-0.048, +0.214, +0.098] |
| right translation | [+0.000, -0.300, +0.000] | [-0.074, -0.263, +0.057] | [-0.073, -0.264, +0.054] |
| left yaw | [+0.000, +0.000, +0.400] | [-0.059, -0.032, +0.471] | [-0.059, -0.038, +0.465] |
| right yaw | [+0.000, +0.000, -0.400] | [-0.059, -0.015, -0.305] | [-0.057, -0.021, -0.292] |
| forward + yaw | [+0.400, +0.000, +0.300] | [+0.362, -0.047, +0.375] | [+0.366, -0.051, +0.371] |
| forward + lateral | [+0.400, +0.250, +0.000] | [+0.358, +0.163, +0.093] | [+0.363, +0.166, +0.097] |
| vx + vy + yaw | [+0.350, -0.250, -0.300] | [+0.300, -0.217, -0.220] | [+0.299, -0.218, -0.214] |
| direction reversal 3D | [-0.250, +0.200, +0.250] | [-0.311, +0.148, +0.326] | [-0.312, +0.152, +0.312] |
| restart forward | [+0.300, +0.000, +0.000] | [+0.261, -0.036, +0.091] | [+0.264, -0.033, +0.085] |

回中但保持walk1（119.5–124s），M/A均值分别[-0.058, -0.021, +0.091]/[-0.058, -0.018, +0.086]；切回stance0后，M/A分别[+0.001, +0.000, -0.002]/[-0.000, +0.001, +0.008]。**回中会清命令，但原Policy零速walk仍漂移；恢复站立须区分stand0。**前轮11.1s同步释放的四条basic及原视频也完整保留；其M30s净位移约3cm、yaw约−0.19至−0.21rad，明显大于该轮A的yaw约−0.0093rad，不能只择本轮较好的指标声称全面改善。

提前0.7s撤fixture的合理衔接探针是新的失败边界：相同扰动、相同11.1s START，M在11.524s跌倒（body-tilt门停发，569发送），A在12.789s跌倒（639发送）。START前末点两者已双脚接地，但pitch已为+0.274/+0.282rad；首个START后物理样本约+0.298/+0.307rad。M READY / A完成初始化后的默认姿态PD阶段已逐渐前倾（A日志仍标INITIALIZING、init_count封顶500），尚未启用Policy平衡；不能把该失败一概归于M，也不能证明M接管的恢复能力无影响。随后提前0.1s的A/M独立18s探针通过，才进行四条完整主验收。**不要把READY当成可无限自由站立模式**，实机支撑衔接方案仍需机械防跌验证；未调PD/Policy/保护门。历史悬空失败与该近地失败均不删除。

[最终串行摘要](evidence/final-remote-validation/grounded-series-summary.json)、[最终量化](evidence/final-remote-validation/analysis-grounded/summary.json)、[速度曲线](evidence/final-remote-validation/analysis-grounded/M-grounded-default/velocity.png)、[A速度曲线](evidence/final-remote-validation/analysis-grounded/A-grounded-default/velocity.png)。

## 手腕、手臂、膝踝与停止专项

本轮完整记录14维IK reference、原action29及0.25缩放upper residual14，六腕/八肩肘/三腰/双膝踝的target/q/dq、同包PD请求/effort-clip/actuator、base姿态/高度及足contact。PD请求取记录的步前q/dq，actuator另列，不用上一子步tau_est冒充当前执行峰值；50Hz轨迹不覆盖全部200Hz极值。

| 静态30s六腕（左roll/pitch/yaw，右roll/pitch/yaw） | 实际角度p2p rad | 最大实际速度 rad/s | 最大PD请求 Nm |
| --- | --- | ---: | ---: |
| M | 0.01037, 0.00843, 0.00888, 0.00982, 0.00425, 0.01716 | 0.16034 | 0.51684 |
| A | 0.01480, 0.00536, 0.01144, 0.01308, 0.00417, 0.00880 | 0.14103 | 0.70945 |

M/A并非每个腕指标都改善。频谱仅作30s有限窗描述，最低频bin不能当异常/安全阈值；原腕残差和慢漂移没有被过滤。未复现持续大幅不规律摆臂/腕，不能推论真机无故障。

M在0.75m高度指令下30s实际平均base 0.742750m，左右膝均值0.77581/0.78851rad；全部ACTIVE（含接管/行走）base最低0.711039m，最大|roll/pitch| 0.06508/0.06907rad。A在0.75m高度指令下30s实际平均base 0.742370m，左右膝均值0.78023/0.79069rad；全部ACTIVE（含接管/行走）base最低0.678226m，最大|roll/pitch| 0.10024/0.11076rad。

接管首发送步如上表，M首秒相邻发送步的最大值为0.669406rad，不可把首帧小跳变说成整秒或全程都受0.2rad限制。原Policy接轨后的膝目标快变仍保留；短暂下沉/屈膝在A/M均可见，未证明与现场“膝盖下顿/踢腿/发软”为同一故障。

该0.669406rad发生于11.820s右踝pitch(index10)，当时takeover已结束（23个接受过渡周期），**该轴**发送等于当帧原始Policy目标；同帧其他轴仍可能被原关节限位裁剪。共同11.1–12.1s输入窗口的最大发送目标−实际q误差，M默认为1.155364rad（11.720s同右踝），A为1.419726rad（首帧左腕pitch）；不能把不同轴的峰值混为同一故障，也不能称约1.2rad级动态误差已经消失。

| 首秒物理采样窗口11.1–12.1s | base最低 m | 左/右膝实际峰 rad | 首秒最大发送步 rad |
| --- | ---: | --- | ---: |
| M默认 | 0.711039 | 1.027950 / 1.308974 | 0.669406 |
| M全轴扰动 | 0.710477 | 1.017467 / 1.303025 | 0.597272 |
| M上身扰动 | 0.710795 | 1.041650 / 1.305493 | 0.345940 |
| A默认 | 0.678226 | 1.241075 / 1.278211 | 1.354619 |

[启动极值及原控制记录](evidence/final-remote-validation/startup-extrema.json)将精确输入q、原action/reference、takeover标志与独立50Hz物理高度/膝峰分开。它支持首帧突变和本次降高幅度改善，**不支持所有关节误差、每步变化或动态安全均改善**。

[M腕30s曲线](evidence/final-remote-validation/analysis-grounded/M-grounded-default/stance-wrists.png)、[A腕曲线](evidence/final-remote-validation/analysis-grounded/A-grounded-default/stance-wrists.png)、[M膝踝/支撑](evidence/final-remote-validation/analysis-grounded/M-grounded-default/legs-support.png)、[A膝踝](evidence/final-remote-validation/analysis-grounded/A-grounded-default/legs-support.png)、[双臂腰部](evidence/final-remote-validation/analysis-grounded/M-grounded-default/upper-body.png)。

原始语义已静态核实并由本轮记录复核：14维上身reference顺序每侧肩pitch/roll/yaw、肘、腕roll/pitch/yaw；只求8肩肘，6腕reference恒0，ONNX29仍输出腕Residual。接管结束后 `upper_target=reference14+0.25*clip(action[15:29],−100,100)`；不能把reference0解释成锁腕，也不能把接管混合期间发送目标套入未混合公式。未锁腕、删Residual、改PD/Scale或加全局滤波。

实际scene include `g1_29dof_old_freebase.xml`；36份mesh齐全，29轴定义和URDF与原A一致。URDF每侧rubber-hand 0.170kg，裸wrist-yaw0.08457647kg；MJCF正确合并为0.254576kg，COM `[0.0708244,±0.000191745,0.00161742]`m、主惯性 `[0.000646113,0.000559993,0.000147566]`kg·m²，平行轴重算一致。子hand body的mass0是合并结果，不是丢质量。[静态模型摘要](evidence/final-remote-validation/model-static.json)。用户真实灵巧手型号/质量惯量/机械背隙/腕腰健康未知，不猜测、不改原模型。

## 最少必要异常、退出与保护

| 场景 | 实际结果与证明边界 |
| --- | --- |
| 非中立启动 | M22s/1100周期完成；2.020s中立才armed，2.320s显式初始化，12.320s READY，13.520s ACTIVE；0.2s偏杆初始化未生效 |
| 长按/冲突 | M26s/1300周期；R2持续1s仅切一次walk，未知START+A(260)不改变phase/stand；B+Y持续1s仅一次pause，保持正常PD。此边沿结论读取原timing，不用短段去头0.5s后的空统计冒充 |
| 普通暂停 | M23.020s B+Y→stand0/零速、正常PD保留，30s/1500周期无跌倒；A23.033s→HOLD且Kp/Kd全0，23.371s跌倒。视频保留崩落；最后记录帧23.361s后显式冻结，未伪造随后10ms姿态 |
| 正常退出 | duration退出走finally，shutdown sent与最终接受数一致，自有子进程组清空、无后台续发。遥控未增加退出键；不由进程清理推出固件安全承重 |
| 行走遥控中断 | 19s停止50Hz遥控发布；约19.060s触发`TimeoutError: remote disconnected`，954尝试/953成功，FAULT/退出锁存、无后续新包。但仿真桥保持最后PD，20.089s跌倒；**软件触发通过，物理安全停止FAIL** |
| 恢复旧请求/中立/START | 原case20s旧前进已恢复但20.09s已倒，没到21s中立/22sSTART；补测提前到19.173s恢复，19.373s中立、19.573s START、19.773s中立均实际发出，回调仍953，20.098s跌倒。控制器已FAULT退出，此证据仅证明无后台复发；活Engine拒绝恢复由既有锁存代码/回归佐证，不宣称这次测了live rearm |

[原异常序列](evidence/final-remote-validation/series-summary.json)、[早恢复摘要](evidence/final-remote-validation/M-dropout-early-restore-002/summary.json)、[失联物理曲线](evidence/final-remote-validation/analysis-final/M-dropout/legs-support.png)。第一次early-restore适配因缺multiprocessing入口guard而启动CRASH、0命令/0物理步；保留为无效实验失败，仅修离线适配再跑002，不算保护测试通过。

首帧等待、CRC/HG/29轴映射、状态接收新鲜度、IK异常、SDK失败及最终权限/期限门沿用409回归和前轮故障注入。此次没有重造测试框架或重复全部延迟扫描。遥控和状态现60ms门只限制本地接收年龄；已接受包不可撤回，模拟桥也没有固件watchdog。**不能通过改仿真桥清PD或自动安全姿态来伪造真机失联保护已解决。**目标执行端的watchdog/急停/防跌是实机准入阻断。

## 简明中文操作与未来上层接口

正式入口 `scripts/run.sh` → `sim2real.minimal` → `sim2real.deployment.run_session`，默认 `--sdk-backend cpp_sdk`，无静默Python回退。真实模式`real/real-readonly`必须通过独立签名review-file、允许模式/网卡/domain0/topics及硬件条件审核；`sdk-test`只用于隔离测试，不能当作实机运动许可。当前本轮命令例子只涉及隔离仿真。

默认配置为 `sim2real/config/g1/g1_29dof_falcon.yaml`，模型为 `sim2real/models/falcon/g1_29dof.onnx`；默认NIC是`lo`，不是已批准的真机网卡。现场必须以`--config`选择经审核的NIC/domain/HG模式配置，以`--review-file`选择独立许可；不能把本机mode_machine=5 fixture当固件通用值。默认会话只有24s，`--seconds`须显式匹配审核时长，到期走退出停发，不是永久后台平衡。`--keyboard`默认关闭；本轮遥控验收保持关闭。旧配置`USE_JOYSTICK`是原桥gamepad配置，不是当前C++独立遥控topic/HG来源切换开关；当前没有HG来源选项。安装/构建复用 `scripts/bootstrap.sh` / `scripts/build_sdk.sh` 及 `requirements/conda-linux-64.lock`、runtime/build/sdk锁；本轮未重复安装或修改依赖。

| 操作 | 当前FALCON实际行为 |
| --- | --- |
| 启动先松全部按键、双杆回中 | 解除软件输入锁；初始偏杆不能启动初始化 |
| A+X (1280) | HOLD接受初始化，到原默认关节姿态；501接受样本跨约10s，READY仅PD保持 |
| START (4) | READY启用Policy，经既有短接管到ACTIVE；与初始化分开 |
| R2 (16) 按松 | 切换stand0站姿↔stand1允许步行；切0清速度，切1高度回0.75m |
| 左摇杆前后/左右、右摇杆左右 | vx、vy、yaw，可同时非零；实际消息轴符号以上文为准 |
| 松按钮并摇杆回中 | 速度置0但仍可能是stand1零速步行，不等同站姿 |
| L2 (32) | 清三速度但不切stand，松键且杆仍偏会再次运动 |
| B+Y (2560) | 普通pause：ACTIVE清stand/速度、保留正常PD和Policy平衡，非硬件急停/退出 |
| SELECT单独 | 没有退出映射，不照搬RL Gym或原厂贴纸 |
| 正常结束 | 会话时长到期或Ctrl-C/SIGINT走finally撤权停发；键盘Escape仅在显式启用时可用；遥控无专用shutdown键 |
| FAULT | 坏帧/状态或遥控陈旧/IK/发送/权限门等锁存，停止新包；重发START不自动恢复 |

原厂贴纸舞蹈/握手/模式功能不等于本程序功能。本轮基本运动无需上身操作。原有高度/腰/手组合仍存在，但高度>0.75、非零腰roll/pitch、在线改PD将被门禁拒绝；例如默认0.75再按B+up会FAULT，不作为批准操作推广。停止发包不能撤回SDK已接受包，桥或固件可能保持最后目标；实际固件阻尼/失力/急停须硬件验，不能承诺Ctrl-C安全承重。

未来只使用已有 `sim2real.commands.Command.create` / `CommandChannel.submit`，以 `run_session(command_source=channel)` 接入，控制线程每50Hz drain→apply_command→原IK/ONNX/Engine门。每条lifetime≤60ms，首次提交后需持续更新，不能绕过准入直接写SDK或Policy。

该deadman按**通道最后一次任意提交**计时，不是每个已应用字段独立到期置零；已经应用的速度/reference保持到下次更新、暂停或故障。上层需持续提交当前有效速度，不能仅以其他字段心跳来假定旧速度会自行失效。

| 接口/维度 | 单位、坐标与范围 |
| --- | --- |
| velocity /3 | [vx,vy,yaw_rate]，机身局部m/s,m/s,rad/s，每分量[-1,1]，乘stand；50Hz |
| stand /bool | True=允许步行1，False=站姿0并清速度；名字不能反读 |
| height /1 | 目标基座高度m，0.5..0.75；不是实际高度保证 |
| waist /3 | [yaw,roll,pitch]目标rad，yaw[-1,1]，roll/pitch仅0；影响observation而非直接servo |
| hand_delta /3 | [dx,dy,dz]m，每条abs≤0.05；双手x同增、y镜像、z同增，pelvis固定基URDF坐标；累加waypoint，不是绝对手位或速度接口 |
| reference内部14 | 原双臂关节参考rad，由IK生成；**没有已审核的直接14维Command入口**，不能跨线程直接覆写 |
| initialize/policy/pause/shutdown | 无值事件，仍受状态及FAULT门限制 |

手增量不能每50Hz无限重复当速度，单条范围不限制累计workspace，仍经过IK/可达性/碰撞。现run_session也会处理遥控/可选键盘/脚本，**没有通用跨源自动仲裁**；未来上层接入必须明确唯一速度owner，不能与遥控非中立同时争写。这次未开发上层控制器或中间件。

原训练源码在stance采样降低高度/腰位置；当前Command API只校验上述数值范围，未额外强制stance。数值允许不等于已经验证walk下任意高度/腰组合；本次基本运动保持0.75m/腰0。

## 历史失败、硬件阻断与交付

严格时序继续 **NOT_MET**：前轮真实DDS物理600秒15080/29999间隔>20ms，max24.226321ms，whole计算max8.132241ms、0整周期跳过；严格间隔与计算deadline分开，不换标准冒充PASS。更早VM1797尝试27.4173ms/碰撞20.9338ms失败、前轮固定peer及无DDS物理长测失败原件保留。无Pacer/内核/频率修改。

本轮三条最终M的7099个实际间隔中，分别3665/3619/3628个>20ms，最大20.136968/20.209925/22.954388ms；无整周期跳过。正式whole计算max为5.507616/8.076756/12.042993ms；分析wrapper的max为5.443083/7.993517/11.977919ms（不含最后测量行入队/返回，不替代whole口径），wrapper观测完成时刻未超过下一计划释放。这些只是执行预算描述，不能将严格间隔改判PASS。[最终时序原数值](evidence/final-remote-validation/analysis-grounded/summary.json)。原仓与官方配置支持名义50Hz，未找到官方/训练/目标固件要求每个实际间隔绝对≤20.000ms的依据；官方RL Gym也给[control_dt=0.02](https://github.com/unitreerobotics/unitree_rl_gym/blob/276801e46c5d433564f24658bac64f254b7d2d4b/deploy/deploy_real/configs/g1.yaml)。本机已有25/60ms测试门和实际最大值均不是新的官方安全标准，未据此降低旧验收要求。

历史悬空撤力M短接管50接受周期未收敛、A恢复的反例仍未修复；本轮按作者双脚接地条件测试，不重测自由下落、不删历史失败，也不把近地成功推广为悬空恢复通过。碰撞保护仍只覆盖8轴IK参考，非最终29轴动作/全身/外部环境证明；HG mode与审核配置比、健康门、本机控制锁/启动RPC及本地撤权、首帧/年龄/异常回滚均保留，不承诺检测任意其他主机rawDDS writer。

问题归属沿用前轮实证：原A缺首帧/旧帧/发送结果保护，髋名称元数据错误但数值映射恒等，初始化掺入当前状态、直接接管、pause清PD、IK异常fallback、清理不足；本轮又验证原A也有零速walk漂移、完成初始化后默认姿态PD前倾。新增短接管减小首目标突变，但悬空恢复回归及新的姿态敏感性不能归为全部“原仓问题”。E新增碰撞/重复快照增加过开销，前轮已最小简化为原生布尔短路与唯一周期前快照，保留拒绝回滚/可达性/有界日志；额外检查来源至多追到C轮或更早，e35为根提交，缺历史不编造精确轮次。历史离线消融（仅本地保留：`evidence/minimal-linux/chains/ablation-both-off/replay-comparison.json`，未纳入Git；不是在线链接）与旧20.9338ms失败保留，正式路径未为跑分关闭保护。Linux旧DDS FORTIFY崩溃属于依赖构建/平台问题，已统一固定官方DDS运行库，SDK核心未重写。以上本轮均未再改。

目标机仍需核实：G1 29DoF EDU身份/零位/符号、固件允许模式/电机健康温压、R3-1实际topic/位图/中立/断联、50Hz单次命令及watchdog失联行为、NIC/DDSQoS/控制权冲突与抢占、独立急停及机械防跌、真实手部负载/腕腰状态、承重接管/暂停/退出。没有实验室硬件验收，不授予运动权限。

本轮仅此一份报告。实际视频绝对路径：

- `/home/ivy/robotics/FALCON-deploy/evidence/final-remote-validation/videos/FALCON_FINAL_REMOTE_CONTROL.mp4`
- `/home/ivy/robotics/FALCON-deploy/evidence/final-remote-validation/videos/FALCON_ORIGINAL_VS_MODIFIED.mp4`

两片均1920×1080、30fps、原速1×，时长142.233/172.467s。主片完整连续M-grounded-default，正/侧同时显示；并排片完整A/M同条件主轨迹后，明确标记追加独立pause新实验（实验时钟重启，电影时钟连续），保留A跌倒。暂停附录A/M均沿用11.1s释放条件，与主轨迹11.0s释放不同，未混作同一连续实验。全部仿真结束后按saved-qpos+`mj_forward`离线回放，无新物理步、无速度改动或姿态插值；末帧冻结/FAULT明示。HUD显示时间、phase/支撑、TX/RX原遥控、目标/实际三速度与base高度。视频yaw对wall elapsed求导，数值分析对sim_time；两时钟比例见摘要，不能混称完全同一估计器。[最终视频QA](evidence/final-remote-validation/video-qa.json)验证两片完整解码、38个输入/scene/renderer哈希、NPZ与物理记录一致，并抽查完整全身/HUD画面。

[主视频](evidence/final-remote-validation/videos/FALCON_FINAL_REMOTE_CONTROL.mp4)、[A/M视频](evidence/final-remote-validation/videos/FALCON_ORIGINAL_VS_MODIFIED.mp4)、[视频/输入哈希](evidence/final-remote-validation/videos/manifest.json)、[原始证据清单](evidence/final-remote-validation/raw-artifacts.json)、[实际diff](evidence/final-remote-validation/final-changes.patch)。JSONL/NPZ完整留本机并列SHA/大小，Git收录摘要/spec/必要图/工具和两片；前次11.1s条件视频保留`videos-release-11p1/`，未覆盖当成新数据。

diff对基准8b58a36，包含本报告、两份实验脚本及离线工具，排除数据/媒体及patch自身；完整Git提交还包括选定证据。既有生产源码保持零diff。

本轮复现（须全新output，A改`--variant A`；扰动改initial）：

```bash
unshare -Urn bash -lc '
  ip link set lo up
  source scripts/common.sh
  "$FALCON_PYTHON" scripts/dds_sim2sim.py --variant M --seconds 142 \
    --remote-scenario basic --grounded --initial default \
    --support fixed --release-at 11.0 \
    --output evidence/final-remote-validation/M-grounded-repeat
'
```

输入逐条保存在每case `spec.json.remote_events`，semantic inputs文件为空。异常使用`--remote-scenario nonneutral/held/pause/dropout`（nonneutral release13.5），失联加`--observe-after-s 6`；早恢复由证据目录tools/dropout_recovery.py只调整发布时刻。分析/渲染命令和输入SHA见各manifest；必须全部控制结束后执行，输出不可覆写。历史完整报告由`git show 8b58a36:FINAL_DEPLOYMENT_REPORT.md`读取。

</details>
