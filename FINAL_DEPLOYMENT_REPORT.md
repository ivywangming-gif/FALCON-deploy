# FALCON 最终 Sim2Sim 通信闭环与运动验收

日期：2026-11-29。保护基准 `c30fee2`，验收分支 `verify/dds-physical-sim2sim`；原始 A 固定 `a967a6d8494f57777cf8d266a644ac8e45833301`，E 固定 `e35d262`。两份独立源码及此前全部实验保留。本报告更新同名唯一报告；上一轮完整内容仍可由 `git show c30fee2:FINAL_DEPLOYMENT_REPORT.md` 取得。

| 结论 | 判定与适用范围 |
| --- | --- |
| DEPLOYMENT SOURCE COMPLETENESS | **COMPLETE：离线软件候选**；正式入口、原模型/IK、SDK、状态门、异常/退出链齐全，目标配置仍需审核 |
| SOFTWARE FUNCTIONAL VALIDATION | **PASS（协议/功能回归）；存在未解决的动态接管回归**。模式修复，409用例实际通过；悬空撤力接管失败见第3节 |
| SIM2SIM VALIDATION | **CONDITIONAL**；近地初始化fixture下真实600秒通过；默认弹性带悬空撤力时M失败、A恢复，不能称全条件通过 |
| STRICT TIMING VALIDATION | **NOT_MET**；15080/29999个实际间隔>20ms，max24.226ms；未放宽标准 |
| TARGET HARDWARE VALIDATION | **BLOCKED / 未完成**；固件、NIC、健康/遥控/RPC/失联/急停及承重动态待实验室验证 |
| REAL ROBOT AUTHORIZATION | **NOT AUTHORIZED**；全程无真实控制权释放、无机器人驱动 |

环境仍为原生Linux x86_64、Ryzen9 9950X/32逻辑CPU、RTX5090，内核6.8.0-139、glibc2.39、Python3.11.17、MuJoCo3.2.7、ONNX Runtime1.23.2、Pinocchio3.2.0/CasADi3.6.7。A/M均用CPU单线程ONNX，GPU只用于实验结束后的离线视频。沿用已验证的x86_64安装/构建锁和固定官方DDS库；本轮仅增加 [原桥headless/绘图视频诊断依赖](requirements/sim2sim-diagnostics.lock)，没有重复SDK开发或重编Binding。

## 1. 本轮最小修改与原始策略

本轮唯一实施的生产修复是审核模式不一致；悬空撤力条件下新增接管的恢复回归仍未修复（第3节）。模式问题具体为：`minimal/engine.py:Engine.__init__` 和 `deployment.py:run_session` 的 Watchdog 仍写死允许机型5，配置却允许修改此字段。旧实现会在审核配置6时拒绝反馈6、接受反馈5。现校验 MODE_MACHINE 为严格 uint8、MODE_PR 为整数0，两处门禁使用审核配置值；默认仍为5/PR0，真正 LowCmd 仍使用实际 LowState 模式，native 源帧/最新帧一致性检查保持。没有把任意第一帧模式当允许值。配置SHA已由既有准入签名绑定，无新增授权体系。

生产 diff 仅9行配置校验及2处取值替换。补入两份实验适配脚本，复用原桥/原PD/正式入口；没有重写C++ Binding、SDK、Engine、IK或仿真框架。受影响两份测试50项通过，冻结回归409个独立用例全部实际通过：主作业399通过、10项需显式隔离的native用例跳过，随后显式native作业10/10通过，不能将前一作业说成零跳过。见 [合并覆盖摘要](evidence/dds-sim2sim/final-regression-combined.json)。原生协议20项及安装编译沿用前轮已通过证据，未重复开发/构建。

三份 ONNX 与原仓一致：

| 模型 | SHA-256 |
| --- | --- |
| FALCON G1 | `8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0` |
| FALCON T1 | `164c0c483cce4134afc1aaced28ada8d1c1818d1fead9d3800dbb0cdc238ee21` |
| dec_loco G1 | `ffea7587b53aecc6ea8a3fc48dcb575cc73f347be7e918cc4adf2b2501164a0e` |

115×5/575维 Observation、29维Action、History语义、Scale0.25、正常Kp/Kd、关节数值顺序、IK/Residual数学和50Hz策略均保持。此前1200帧A/E/M同输入的obs/action/reference/target逐值误差0继续有效；本轮模式修复不触及这些公式。见 [原模型对照](evidence/linux-x86_64/models.json) 和 [逐值回放](evidence/linux-x86_64/chains-frozen/replay-comparison.json)。

## 2. 真实通信物理闭环及公平对照边界

M实际进入 `sim2real.deployment.run_session(mode=sdk-test, backend=cpp_sdk)`，执行原IK、obs/history、ONNX、Engine所有保护、C++ HG组包/CRC/Write。模拟端仅从真实SDK DDS subscriber收到LowCmd，调用固定原仓 `BaseSimulator.compute_torques` 推进MuJoCo，再用原 `UnitreeSdk2Bridge.PublishLowState` 发送新的物理状态。没有内存传目标、固定反馈或Python后端回退。

A在新子进程直接导入固定原仓，实际执行原构造、Policy、原RateLimiter、原状态处理器和原Python SDK发送/CRC/Write；检查HEAD与全部导入路径。保留原初始化、直接接管、pause清PD、无运行期状态新鲜度门禁等原行为。适配仅限headless、资源绝对路径、私有DDS配置、CPU单线程ONNX、脚本输入、首帧实验等待及委托测量；此等待是A实验边界，不冒称原部署已有首帧保护。

所有通信作业串行置于独立user/network namespace，仅lo，Domain177，`rt/falcon_round2/*`，未连接真实机器人、未release真实控制权、未修改运动准入或关闭正式保护。正式SDK C++固定 `b7fec6020eb93d4c059a6edf19905e12a75a8d3d`；Binding与c30/e35无diff。

| 对齐项 | 实际核实 |
| --- | --- |
| 模型/索引 | 同一XML，nq/nv/nu=36/35/35；qpos[7:]、qvel[6:]、ctrl[6:]均29轴；actuator trnid为1..29，数值映射恒等，未按原错误髋名称重排 |
| IMU | quaternion为世界姿态wxyz，freejoint角速度qvel[3:6]为局部机体系；原策略逆旋转世界重力得到projected gravity；旋转姿态数值核对见bridge-numerical-contract.json |
| 力矩 | 原式 tau+Kp(qtarget−q)+Kd(dqtarget−dq)，先按原29轴effort clip，再由原XML actuator约束；记录请求、ctrl和actuator_force，不混淆上一子步tau_est |
| 时间/History | 物理步0.005s，桥200Hz、策略名义50Hz；原零History初始、每策略调用滚动115维；相同原参考姿态/IK |
| 输入 | 相同at/kind/value脚本；M使用正式已有input_script。两侧均不另发遥控输入覆盖脚本，遥控专项不由本轮脚本代替 |
| 公平初态 | default为base0.79m+YAML姿态，perturbed加0.015sin关节扰动；xml保留原scene默认base0.793m与全零关节 |
| 公平支撑 | 近地fixed仅在11.1s前逐子步固定base，11.1s后不复位、不自动reset、外力严格清零；这不是原ElasticBand，所有无支撑结论仅取释放后 |
| 原支撑 | 原ElasticBand K200/D100、锚点[0,0,3]、长度0，在XML初态约441.4N向上；原代码关闭band不清xfrc_applied，最后外力会残留。elastic-original保留该问题作诊断；finite-elastic每步清力、到时真实释放，两者单列 |

初始化前为控制器构造提供冻结姿态的新鲜仿真帧并推进tick；物理运动从control-start开始。绝对sim_time含这段启动tick，A/M比较用各自elapsed。固定fixture只是初始化实验条件，不能据此推导真实机械支撑安全。

## 3. 运动、接管、暂停及原始A对照

| 共同条件与场景 | A结果 | M结果 |
| --- | --- | --- |
| default近地fixture，前后/侧向/转向→30s暂停 | 1515次实际Write；30.356s跌倒 | 60s/3000周期通过；同场景600s/30000周期通过 |
| 加0.015sin初态扰动，同motion脚本 | 30.359s暂停后跌倒 | 60s/3000周期通过 |
| 独立重启/接管 | entry短测899次Write通过 | entry重复900周期通过；另有60s和600s独立启动 |
| XML原始全零关节初态、共同近地fixture | 18s通过 | 18s/900周期通过 |
| height/waist/hand专项，34s暂停 | 34.349s暂停后跌倒；此前高度/手目标执行 | 38s/1900周期通过、正常PD保持 |
| XML初态、原弹性带后真正撤力 | 20s恢复站立，34子步力矩裁剪 | **12.10s接管未收敛FAULT**，605接受，11子步裁剪；不是通过 |
| XML初态、原弹性带关闭但残留外力 | 20s未倒，但末高1.788m且仍约344.7N支撑；**不算无支撑运动通过** | 不以此残余力条件掩盖失败 |

原始A的暂停清PD在默认、扰动和专项三次复现后跌倒；M暂停维持原正常PD、零速平衡。case名称与完整结果见 [串行摘要](evidence/dds-sim2sim/series-summary.json)。

[M-dds-600-001原摘要](evidence/dds-sim2sim/M-dds-600-001/summary.json)：30000策略周期、30000接受/History提交、30000逐条命令回调，0失败/0跳过；MuJoCo120040子步（600.2s，末尾约0.2s为控制器关闭后的观测），全部子步力矩clip计数0，日志无溢出/错误。11.1s后外部支撑力为0，无姿态重置；185个脚本事件含前后/侧向/转向/暂停及高度/腰/手目标。采样高度最小0.699955m（主动0.70高度段），最大|roll|0.057888、|pitch|0.045514rad。原始策略持续产生行走/转向响应且暂停后平衡，没有跌倒；这不是速度跟踪精度认证。

命令发送与回调CRC按顺序全部30000匹配，重复CRC保留歧义检查，无未匹配记录；这证明本次观测链完整，不能推广为真实网络零丢包保证。每条回调独立记录，避免前轮latest快照只存29996条却被误当接收丢包。实际PD由同一DDS命令快照计算/记录，采样点请求重算与effort clip最大误差均0。详见 [机器分析](evidence/dds-sim2sim/analysis-main/M-dds-600-001-metrics.json)、[600秒运动曲线](evidence/dds-sim2sim/analysis-main/M-dds-600-001-motion.png)。

同近地fixture实际首ACTIVE发送步长：A约1.223206rad（左腕pitch），M60/M600均约0.008868rad。M600第23个接受接管周期、约11.540s接上原策略；仅这23步内最大约0.20000003rad（float32量化），之后恢复原动态响应。共同11.1–11.6s窗口的max输入跟踪误差：A1.223206、M60为0.989100、M600为0.982787rad。共同11.6–30s暂停前max误差A0.480878/M60 0.529145/M600 0.542683rad，最大目标步长A0.430536/M60 0.425233rad。**没有证据说M所有动态误差都更小**；有证据说首目标突变及普通暂停行为改善，且原策略快速平衡动作仍在。[同fixture控制输入曲线](evidence/dds-sim2sim/extrema-common/actual-control-input-comparison.png)。

默认弹性带是重要反例：撤力前A/M base均约1.277m、双脚无接触，支撑约345N；撤力后约0.3s自由下落到脚接触。M在50接受周期后仍未接轨，最后左髋pitch距当周期原目标约0.798rad，12.10s故障停发；A该次恢复到0.742m。**这是新增短接管的恢复能力边界，不能全归为“保护暴露原有问题”**。原始过强支撑制造悬空初态是另一问题。当前M不得用于这种未验证的悬空撤力/着陆条件；本轮保留失败，不放宽50/0.2、不关闭保护或改PD/Scale来强行通过。推荐的后续部署前提是经同条件验证的近地机械支撑/释放方案，仍须实验室确认；不将本机fixture参数直接当实机安全方案。

专项并非只看“没倒”：共同14.5–18s的0.70m指令，A/M实际平均高度0.700550/0.700149m，双膝约1.07–1.08rad；18.5–22s的0.75m指令，实际均值0.742189/0.741600m，双膝均值A为0.7825/0.7924、M为0.7870/0.7960rad。0.75m是指令，不能写成实际精准保持0.75m。接管11.1–12.1s最低高度A0.7123/M0.7337m，左/右膝峰A1.0772/1.0081、M0.9784/0.9491rad，可见短暂下沉/屈膝，但不能证明与现场“下顿”是同一故障。

腰yaw仅测0→0.1→0rad，双手仅测x±0.01m，均由原IK产生14维reference；保留双肩肘腕目标/实测、action29、contact和同包PD数据。接管后的专项没有复现持续不规律的手臂摆动；A首左腕目标到−1.2232rad，M到约−0.5050rad，两侧实测受动力学影响，不能只看目标就推断现场力矩。未测试全部手部方向/工作空间。[专项对照曲线](evidence/dds-sim2sim/special-plots/A-M-special-comparison.png)、[窗口量化](evidence/dds-sim2sim/selected-dynamics.json)。

同fixture暂停前的运动响应亦相近：前进段沿机身方向平均速度A/M约+0.0440/+0.0375m/s，后退−0.1578/−0.1623m/s，侧移横向+0.0509/+0.0516m/s，转向段yaw累计约+0.731/+0.727rad。也有横向串扰和无指令yaw漂移，不能称精准跟踪0.1m/s。由此仅支持这些小幅脚本下原运动响应大体保留；悬空反例说明恢复能力未全面保留。

原始ElasticBand残余力是原仓仿真缺陷；正式M生产源码没有ElasticBand逻辑，本轮未为让A通过而改A。未在仿真中复现的现场现象必须写未复现；本轮不推断发软、膝盖下顿或手臂异常的唯一实机根因。

## 4. 旧0.966rad与0.4345rad究竟是什么

读取旧600秒逐周期trace后，0.9659638rad发生在cycle518、sim10.34s，右踝俯仰(index10)，ACTIVE接管第17周期、支撑已撤除，最近输入为暂停零速平衡。目标+0.4796413、实际−0.4863225rad、dq−1.08589rad/s；原action+3.545204、原未混合目标+0.686301。Kp20/Kd0.2，按记录状态及原PD源码重算的下一首5ms子步请求/限幅结果均+19.53645Nm，未触50Nm限幅；旧日志未直接记录该未来子步的实际执行力矩。>0.9rad仅两个20ms采样点，>0.5rad八点；分别是40/160ms采样支持时长，非精确连续越界时长。日志tau_est18.78891是上一子步，不能标为新目标力矩。

0.4344732rad单步发生在cycle2081、sim41.6s，左膝(index3)，接管已结束的后退段；目标0.525784→0.960257，实际0.607246、dq−0.416956、原action2.641029。Kp200/Kd5，按记录状态及原PD源码重算首子步请求/限幅结果72.68706Nm，低于139Nm限幅，是原策略较大的平衡动作及力矩方向变化。它既不是入口限速残留，也不能因未触限位就说动态安全。

旧同场景11.0–11.5s A/M接管窗口max error为1.352146/0.932994rad，M峰值延后到11.36s踝轴；11.5–18s暂停前窗口A/M为0.420450/0.421488，量级接近。短接管确实减小首目标突变，但仍可出现延后的踝动态误差，不能只用0.00878首步宣称所有风险已解决。保留20接受周期smoothstep、入口0.2rad/周期、最多50接受周期收敛，未改Scale/PD或加全程限速；这些是仿真经验参数，不是硬件安全界限。

新DDS600秒在实际Engine输入口径也复现了同类踝动态滞后：11.440s左踝pitch误差0.982787rad，q−0.479448、target+0.503339、dq−0.366339，action3.733114、Kp20/Kd0.2，仍处接管。>0.9rad三个样本、首末跨度约39.99ms，名义采样支持60ms；>0.5rad八样本。相邻物理测量的同目标请求约19.759Nm且无clip，50Hz物理记录不是全部200Hz峰值。新全程每发送最大步长0.454048rad在144.000s左膝、接管结束，action2.756958，属于原策略输出。原始A暂停前也有约0.4305rad膝目标步长，支持大步长并非全由新增过渡产生；异步物理轨迹不应逐帧期待数值相等。

[新极值摘要](evidence/dds-sim2sim/extrema/M600-extrema.json)保留极值轴q/dq/action、ref14、极值CSV及可匹配同目标/PD/CRC的物理记录；完整29维输入见 [原始控制trace](evidence/dds-sim2sim/M-dds-600-001/M-control.jsonl)。新踝峰对应物理采样比策略输入晚约22.276ms；重复payload/CRC不能在一般情形唯一证明包身份，部分极值也没有匹配物理行，不将相邻同目标力矩说成完全同时的精确峰值。A精确推理输入q已记录，精确该帧dq与callback metadata原子关联未记录，保留缺失，绝不把command_dq=0冒充实际速度。

机器摘要及窗口CSV/原始图见 [旧轨迹审计](evidence/sim2sim-final-20261129/trace-audit/motion-extrema-summary.json)。

## 5. 600秒严格实时性与独立工程测量

| 同一次600秒DDS物理闭环 | P50 ms | P99 ms | 最大 ms / 计数 |
| --- | --- | --- | --- |
| 正式whole_control_cycle，含测量记录返回 | 2.512488 | 3.855226 | 8.132241；0次>20ms |
| actual start-to-start | 20.000025 | 20.028783 | 24.226321；15080/29999次>20ms |
| Pacer.wait实际返回−计划释放 | 0.055074 | 0.073010 | 5.130467 |
| 正式周期开始−计划释放 | 0.070102 | 0.103887 | 5.147120 |
| 实际策略输入帧接收年龄 | 2.863979 | 3.026863 | 7.878012 |
| C++ transport调用开始→命令回调的延迟上界 | 0.478335 | 0.947908 | 6.576591 |
| 状态SDK发布边界→对应被采样native回调 | 0.198255 | 0.443158 | 3.958406 |

计划释放逐次20ms，Pacer跳过总数0；有29999个真实计划释放关联周期，首周期不造计划时间。wrapper在测量记录入队前的完成时刻均早于下一计划释放，最小测得余量8.587ms；正式全周期最大8.132ms与最大开始延迟5.147ms的保守和13.279ms亦小于20ms。它们说明此样本执行预算足够，**不把严格间隔失败改称新实时等级PASS**。[时序曲线](evidence/dds-sim2sim/analysis-main/M-dds-600-001-timing.png)。

旧严格失败完整保留：VM第1797次完整周期27.4173ms、碰撞20.9338ms、仅1796成功；前轮冻结C++压力600秒30000成功但14897/29999间隔>20ms、max22.902157ms；前轮无DDS物理600秒15119/29999>20ms、max24.4336ms。它们都不是本轮真实DDS物理闭环。

旧压力尖峰前周期计算仅4.713ms，随后17.092ms间隔回到20ms网格；首尾累计漂移−0.1062ms。Pacer逐次deadline+=0.02、睡剩余时间，维持绝对网格，无持续相对sleep漂移证据。旧trace缺真实epoch/sleep-enter/wake，不能把重建网格称精确唤醒延迟。原A RateLimiter每次醒来重设next_tick，反而会累计唤醒超时；原A从未证明每间隔≤20ms。

新trace首尾599.979966s对名义599.980s，差−0.03375ms。最长连续“间隔>20ms”为7个，但Pacer漏过整周期及连续漏期均0；两种计数不能混为一谈。最大24.226ms间隔发生于cycle17553：前周期wrapper计算仅2.803ms，距下一计划释放仍有17.129ms；本周期开始晚4.294ms，下一间隔15.774ms回到网格，说明该尖峰不是前周期计算占满预算造成。具体线程/GIL/系统调用/CPU调度贡献未由本trace唯一分离，不把所有wall−thread CPU差都归因内核。[连续计数与尖峰明细](evidence/dds-sim2sim/timing-detail.json)。

记录边界也已分开：wrapper完成不含最后测量行入队；其均值2.55936ms，正式whole均值2.60247ms，差约0.04311ms为该记录/返回路径实测均值开销。正式whole作为计算判定口径，没有用较短wrapper数值替代。C++ transport发送前后均记时间并保留native elapsed/write_ns，但表中的“延迟上界”从Python transport调用开始计，含验证/绑定及回调调度，非精确native Write瞬间或纯DDS网络延迟。反馈延迟只关联30000个实际被策略取样的native快照，不声称记录了全部200Hz回调或可据此证明全链路无丢包。

正常600s内，物理应用时已接收命令年龄P50/P99/max为19.610/20.375/21.574ms；全文件max199.374ms出现在控制器关闭后约0.182s，原桥继续保持最后PD包的末尾观测，单独保留，不能删去也不当成正常通信延迟。该现象正说明停发不等于执行端清包或安全停机。

另用系统Python3.14.7（Anaconda，正式控制为venv3.11.17）、普通用户SCHED_OTHER串行采1000×20ms；enter/wake在Python边界测量，含Python/ctypes返回开销：复现Pacer算法max唤醒延迟78.663µs、max间隔20.046516ms，425/999间隔>20ms；CLOCK_MONOTONIC绝对clock_nanosleep分别89.264µs、20.057258ms、466/999，均0漏周期。两者都可出现超过严格20ms的相邻间隔；这组短测不足以证明更换Pacer能消除完整系统尾延迟，也不足以评价所有调度优化。cyclictest未安装，官方wiki未能读取；这是标准库/ctypes独立探针，不冒称cyclictest或实时内核鉴定。没有修改内核、优先级、亲和性或终止其他用户任务；安静短测也不足以解释完整系统偶发5ms级尾部。[原始探针结果](evidence/dds-sim2sim/scheduler-probe.json)。

`clock_nanosleep`文档明确到期后仍可能等待CPU，绝对定时避免漂移不保证零抖动。[Linux手册](https://man7.org/linux/man-pages/man2/clock_nanosleep.2.html)。官方/训练能支持名义50Hz，未找到每个实际唤醒绝对≤20.000ms的固件保证。仍保留旧判定；25ms采样门、60ms反馈门以及本机实测最大值均不被改称新安全标准。

隔离DDS延迟从16s起按队列实际延后发布状态或应用命令，不改正式门限：

| 注入条件 | 静止entry（25s） | 同motion行走（32s） |
| --- | --- | --- |
| 状态+5ms | 1250周期通过 | 1600周期通过 |
| 状态+20ms | 1250周期通过 | 1600周期通过 |
| 状态+80ms | 803接受后陈旧状态FAULT | 未重复相同失帧场景 |
| 命令+20ms | 1250周期通过 | 1600周期通过 |
| 命令+80ms | 1250周期通过 | **873接受后状态物理边界FAULT** |

行走80ms命令延后时，故障帧右膝(index9)实际dq31.6527rad/s，超过保留的20rad/s测试门限，q1.109rad仍在范围内；终止时base已降到约0.510m，记录49个clip子步，不能因记录停止前未触fall高度门就称稳定。静止通过不能推导动态延迟可接受。状态80ms在延迟队列填满前形成接收空窗而触发新鲜度门；稳定延后的帧一经收到，其rx年龄又很小，因此现60ms门保护的是接收新鲜度，不能保证物理生成→动作应用端到端年龄≤60ms。5/20ms短样本通过仅是敏感性证据，不是新的安全预算。[全部串行结果](evidence/dds-sim2sim/series-summary.json)、[行走补测](evidence/dds-sim2sim/walk-delay-summary.json)。

## 6. 现有保护的真实范围及硬件阻断

| 项目 | 已有软件保护及未证明部分 |
| --- | --- |
| HG模式/健康 | actual mode由LowState取得、与审核配置比、发包再次核对；CRC/finite/quat/源tick/前29轴motorstate=0等已有验证。未取得固件motor_mode允许状态、motorstate故障位定义及温度/电压阈值，finite不等于不过热；mode_machine为G1类型字段，不等于取得控制权 |
| 遥控 | 正式native读取独立rt/wirelesscontroller；原A/bridge同接口。官方RL Gym/G1例程另从HG wireless_remote[40]解析，不能假设所有固件均广播独立topic。断连、长按、冲突、重复/回退时间戳已有独立回归，真实断线后是否继续广播旧值仍未验 |
| 控制权 | 启动MotionSwitcher查询、独立签名准入、本机锁、运行本地revoke/cancel/期限/完整性门有效。没有运行期全网writer排他检测，任意其他主机rawDDS writer也非周期RPC能查全，仍需现场排他/硬件抢占验证 |
| 暂停/退出 | ACTIVE普通pause保持正常PD和零速平衡。shutdown/异常/通信故障锁存撤权、停止新包并清理，无旧目标后台重发/自动恢复。已接受包不可撤回；停发后的真实保持/阻尼/失力由固件决定，不等于硬件安全停机 |
| 碰撞 | 只检查8肩肘IK参考轴，其余21轴锁零，不覆盖最终29轴residual、真实全身、插值路径或环境障碍物；保留原生short-circuit、可达性和单快照回滚，不新增全身框架 |
| 首帧/IK/SDK | 沿用有效首帧等待、源年龄/坏帧撤权、IK异常抛出、发送匹配/结果/期限/接受账本与finally监督；本轮完整回归实际复测，未重新实现 |

固定原始A的Python sender每次policy_action只Write一次，名义50Hz，**没有500Hz后台发送**。500Hz来自另一个hang0610 C++参考及本机deploy_student。官方SDK G1示例为2ms，但官方RL Gym固定g1.yaml为control_dt0.02，run每次推理后单次send+sleep；官方存在不同组织方式，不能强迫整个策略改500Hz，也不能据50Hz示例宣布所有固件兼容。[固定SDK例程](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/example/g1/low_level/g1_ankle_swing_example.cpp)、[固定RL Gym配置](https://github.com/unitreerobotics/unitree_rl_gym/blob/276801e46c5d433564f24658bac64f254b7d2d4b/deploy/deploy_real/configs/g1.yaml)、[控制循环](https://github.com/unitreerobotics/unitree_rl_gym/blob/276801e46c5d433564f24658bac64f254b7d2d4b/deploy/deploy_real/deploy_real.py)。没有可靠目标固件最低命令频率、watchdog超时、失联响应规格，相关准入项继续BLOCKED。

本机deploy_student仅参考必要状态/首帧/warmup/组织方式；FALCON现有哈希/契约/self-check继续复用，没有移植其另一模型/15DoF/导航/触觉功能。

## 7. 问题归属、保留与简化

原始A已有：无首帧/陈旧/通信结果防护、髋名称元数据错误、当前状态参与的初始化、直接接管、pause清PD、IK有限fallback、异常清理不足，以及本轮确认的ElasticBand残余外力。数值髋映射原本恒等，不能说A实际交换电机。

新增修改引入：E外层碰撞与重复快照增加开销，覆盖却有限；前轮已改为Pinocchio原生布尔短路、单份周期前快照并保留所有拒绝回滚。其首次来源最多能追到C轮或更早，e35为根提交缺连续历史，无法编造精确轮次。历史20.9338ms失败及离线消融保留。新增保护暴露的旧问题包括原接管目标突变/IK fallback；本机旧DDS snprintf FORTIFY崩溃属于依赖/编译平台问题，已统一使用同固定官方DDS库，未改SDK/Binding。

前轮完全离线1200帧逐项消融仍保留：[碰撞关闭](evidence/minimal-linux/chains/ablation-collision-off/replay-comparison.json)、[可达性关闭](evidence/minimal-linux/chains/ablation-reachability-off/replay-comparison.json)、[两者关闭](evidence/minimal-linux/chains/ablation-both-off/replay-comparison.json)，E/M全链P50分别1.174/1.163、1.802/1.346、1.164/1.136ms，数值均与A相等；跨运行噪声使这些差不能当严格因果上界，双关时A仍有72.067ms的IK尾延迟。正式路径没有关闭开关。当前DDS600秒的碰撞、唯一前快照、可达性、前台日志记录P50/max依次为0.267/0.769、0.025/3.586、0.028/0.747、0.120/3.291ms。保留快照是为了拒发/异常/迟到时回滚History和接管进度；保留小成本位置可达性检查只拒绝当前插值双手位置残差>0.05m，不验证朝向或远端waypoint。有界日志保留深拷贝隔离/健康和预算门；初始化/HOLD仍运行原IK/ONNX，推理后的新鲜度/权限复核也保留，避免用旧状态或推理期间已撤销权限继续发包。

本轮剩余生产修复只有审核允许模式与两处硬编码不一致。实验适配曾出现相对导入启动错误、并行写A脚本导致完整性保护正确中止、neutral remote覆盖速度和M预周期测量错帧；均保留失败/无效数据，修正后冻结重测，不归咎原策略或宣称旧轮运动通过。

## 8. 复现、数据和交付

生产/实验适配源码冻结摘要为 [frozen-source-v2.json](evidence/dds-sim2sim/frozen-source-v2.json)，deployment SHA-256 `bed97ea75f8f0c318a01be0c0eda2d12cb191f4372ccda797c5518263d86bd3f`；最终静态复核见 [交付核对](evidence/dds-sim2sim/final-integrity.json)。模型、Binding及原仓保持不变，最终600秒与有效串行补测期间未改冻结源码。早期两个启动/完整性失败及无效的neutral-remote motion实验仍留存，未拼入通过数据。

沿用 `scripts/bootstrap.sh`、`scripts/build_sdk.sh` 与Linux x86_64依赖锁（本轮不重装/重建已验证SDK）。诊断额外依赖按sim2sim-diagnostics.lock安装，完整环境见 [pip freeze](evidence/dds-sim2sim/diagnostic-pip-freeze.txt)。在当前工作区，已固定原仓位于相邻FALCON-original目录。每次选择**全新输出目录**；脚本拒绝覆写，以下例子只演示本机隔离复现：

```bash
unshare -Urn bash -lc '
  set -euo pipefail
  ip link set lo up
  source scripts/common.sh
  "$FALCON_PYTHON" scripts/dds_sim2sim.py --variant M --seconds 600 \
    --scenario motion --initial default --support fixed --release-at 11.1 \
    --output evidence/dds-sim2sim/M-dds-600-repeat
'
```

A/M公平短对照分别用 `--variant A` / `M`、`--seconds 60 --scenario motion`；专项用 `--seconds 38 --scenario special`，扰动用 `--initial perturbed`，弹性带反例用 `--initial xml --support elastic --seconds 20 --scenario entry`，原残留力诊断用 `--support elastic-original`。延迟只选一个 `--state-delay-ms` 或 `--command-delay-ms`，`--delay-at 16`。全部串行执行，禁止在测试期间生成/编辑部署指纹涵盖的源码。

本轮回归原命令为 `scripts/test.sh --split-files --output-dir evidence/dds-sim2sim/final-regression -- -q`，随后在同样仅lo的namespace显式 `FALCON_NATIVE_TESTS=1 scripts/test.sh tests/test_native_production.py -q --junitxml=evidence/dds-sim2sim/final-native-production.xml`；首次作业未设置native开关，10个跳过在第二作业补齐。

| 交付证据 | 内容 |
| --- | --- |
| [原始数据清单](evidence/dds-sim2sim/raw-artifacts.json) | 所有case逐周期JSONL/物理NPZ、故障摘要和日志的路径、大小、SHA-256；大文件保留当前工作区，未塞入Git |
| [结果汇总](evidence/dds-sim2sim/series-summary.json) / [600秒原摘要](evidence/dds-sim2sim/M-dds-600-001/summary.json) | 每次实际结果、elapsed、参数及源哈希；case目录含spec和inputs；不把summary中有限仿真PASS等同硬件通过 |
| [旧0.966轨迹](evidence/sim2sim-final-20261129/trace-audit/motion-extrema-summary.json) / [新极值](evidence/dds-sim2sim/extrema/M600-extrema.json) | 原始极值定位、29action/14reference/PD、窗口CSV，严格区分策略输入和物理应用测量边界 |
| [A/M同场景控制曲线](evidence/dds-sim2sim/extrema-common/actual-control-input-comparison.png) / [膝踝双臂专项](evidence/dds-sim2sim/special-plots/A-M-special-comparison.png) | 共同条件/时间窗口，不用A跌倒后的极值与M正常行走比较 |
| [600秒时序图](evidence/dds-sim2sim/analysis-main/M-dds-600-001-timing.png) / [运动图](evidence/dds-sim2sim/analysis-main/M-dds-600-001-motion.png) | 严格间隔失败、实际release/wake/compute/age及物理运动；图中按50Hz物理采样差分可跨多个命令，每发送步长以控制trace为准 |
| [M接管→行走→暂停视频](evidence/dds-sim2sim/videos-001/M-dds-600-001.mp4) / [A暂停跌倒](evidence/dds-sim2sim/videos-001/A-motion-001.mp4) / [M高度和上身专项](evidence/dds-sim2sim/videos-001/M-special-001.mp4) | 640×480、25fps、原速，实验结束后用记录qpos和mj_forward回放，非重跑或控制输入；[渲染清单](evidence/dds-sim2sim/videos-001/manifest.json)记录范围/源/scene SHA |
| [分析工具](evidence/dds-sim2sim/tools/) / [实际源码差异](evidence/dds-sim2sim/final-changes.patch) | 仅离线数据处理/绘图/回放；patch对c30fee2，包含本报告与必要源码/测试/锁，不含证据自身，避免递归diff |

Git提交包含上述摘要、分析工具、窗口CSV、关键图、3个代表视频及全部case的spec/inputs/summary；原始JSONL/NPZ和完整测试临时目录按清单留在本机。既有evidence不搬动、不覆盖。

全部必要原始数据留在本机evidence；大体积JSONL/视频按清单标明是否加入Git。保留c30/e35旧失败原件，没有删除失败、隐藏超时或重启拼接600秒。当前源码是可复现的离线软件候选；目标G1、最终控制电脑/NIC/网络负载、固件模式/健康/遥控、真实RPC争用、关节零位/符号、急停/失联行为、机械支撑撤除及承重动态尚未完成，不能授予真实机器人运动权限。
