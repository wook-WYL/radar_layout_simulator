# 需求追溯与验收证据（v4.2）

本文件把任务书 + v2 + v3 追加要求映射到实现、验证和交付证据。长度 mm、角度 deg。总入口/运行见 [README](../README.md)；阶段1审查见 [01_existing_code_audit.md](01_existing_code_audit.md)（历史 v1 审计）；协议/跟踪/ROI细节见 [03_serial_protocol.md](03_serial_protocol.md)、[04_tracking_algorithm.md](04_tracking_algorithm.md)、[05_roi_optimization.md](05_roi_optimization.md)；最新自动测试见 [test_report.md](test_report.md)。

## v3 追加要求（本轮重点）

| 用户要求 | 实现位置 | 验证/证据 |
|---|---|---|
| 1. 仿真每次路径随机 | `+track/randomPath.m`；`track.defaultConfig.randomizePath=true,pathSeed=[]`；`track.simulate`先选runSeed→在包络内随机中心/幅值/频率/相位→用同seed生成测量噪声；记录 `pathSeed/pathConfig`，可指定pathSeed复现 | 组7（32断言）：连续两次默认仿真不同seed/路径/真值；路径全程在v4包络内；同seed完全复现；自定义包络/速度倍率生效；越界包络拒绝；随机路径仍满足检测/RMS/ACK阈值。组8 GUI默认运行`randomizedPath=true`。`output/tracking_demo.json`记录演示seed=20261218；CSV含path_seed |
| 2. 仿真时左侧大图实时显示点位 | `drawTrackingOverlayOnMain`、`deleteTrackingOverlay`、`renderTrackingFrame`、`refreshAll`；主图叠加灰真值/紫估计/青预测轨迹与当前点，跟踪时隐藏静态目标；改变布局清旧结果/overlay | 组8（68断言）：`overlayCount>0`、主图标题含“实时”、回放tick更新、布局变化后`overlayCount=0`；截图 [05_tracking_serial.png](../screenshots/05_tracking_serial.png) |
| 3. 可选调用串口实时发送，无硬件可运行 | `+gimbal/SerialTransport.m`（真实`serialport`写COM / Loopback测试后端）；GUI跟踪页“物理串口发送”复选框/COM输入/检测端口；`runTrackingSimulation`只在勾选时打开，回放每帧写同一PAN_SET，末帧后STOP，失败自动取消勾选并回退虚拟；未勾选绝不访问COM | 组6（34断言）：Loopback发送PAN_SET/STOP原始字节/帧数/字节数/关闭拒发+串口检测排序+DTR/RTS安全顺序；组8（68）：默认`getSerialState.open=false`、握手控件默认开/等待1.5s；无效COM999时 `runTracking`仍返回随机闭环结果、启用复位false/open=false、状态提示失败、overlay仍显示。真实硬件发送未在本机实测，限界已文档化 |
| 4. ROI大小设定优化并解释 | `P.roiSearch` + `+radar/optimizeROI.m` + `+radar/optimizeLayoutAndROI.m`；默认ROI`[-4000,4000]×[0,5000]`40m²；原则=包含优先走廊/舵机可达/覆盖率≥98.5%下最大化实际覆盖面积；v3布局在新ROI下重新优化 | 组4（15）：对推荐布局ROI搜索回到同一稳定解、覆盖率≥98.5%、候选713/可行208、必须含优先走廊、统计可复算；组3/8/9基线更新；[05_roi_optimization.md](05_roi_optimization.md)、[output/roi_optimization.json](../output/roi_optimization.json)（含旧v2 ROI对比） |

## v4 本轮追加要求

| 用户要求 | 实现位置 | 验证/证据 |
|---|---|---|
| 当前随机轨迹很小，将轨迹范围放大 | `track.defaultConfig`: 包络`pathEnvelopeX_mm=[-2800 2800]`,`pathEnvelopeY_mm=[600 4500]`（宽5600×高3900，约v3的1.9倍宽/1.5倍高）；`randomPath`按包络中心±抖动、幅值比例与可调速度倍率生成；默认速度倍率0.70 | 组7（32断言）：默认包络精确值、真值全程在包络内、包络跨度≥5000×3500；推荐布局seed20261218闭环指标写入 [tracking_demo.json](../output/tracking_demo.json)；截图05/06 |
| 加入随机轨迹参数调节 | 新第5个“轨迹”页：包络中心X/Y、X半宽、Y半高、速度倍率、固定随机seed（0自动）滑块+数值域；实时摘要；应用并运行/恢复默认；`runTrackingSimulation`每次自动读取；API `getPathConfig/applyPathConfig/resetPathConfig`；`pathConfig`记录envelope/speedScale | 组7：自定义包络[-2000,2000]×[1000,4200]、scale0.8实际生效、ω按比例缩放、轨迹在自定义包络内、越ROI包络被拒绝；组8（68断言）：6标签含轨迹页、默认控件值、逐字段回调生成[-1680,1920]×[1150,3750]/scale0.60/seed20261218、摘要“宽3600×高2600”+固定seed、恢复默认、固定seed实际运行且真值在放大包络内；截图 [06_trajectory_params.png](../screenshots/06_trajectory_params.png) |

## v4.1 串口检测修复

| 问题 | 根因 | 修复与验证 |
|---|---|---|
| 检测不到实际串口（实际COM11，却选错COM1等） | `refreshSerialPorts`只读`serialportlist('available')`并盲取`ports{1}`；COM1/COM2为ELTIMA虚拟口，实际COM11排列其后；也不识别USB/虚拟设备 | 新增`gimbal.listSerialPorts`合并available/all、Windows SERIALCOMM注册表、PnP设备描述；`gimbal.rankSerialPorts`按USB适配器>未知实际口>一般系统口>ELTIMA/VSBC/Bluetooth虚拟口评分，同分COM数字降序；GUI显示已选/候选/tooltip。组6（34断言）：CH340 COM11首选、PnP缺名COM11仍优先、COM10>COM2>COM1、真实环境枚举；组8（68）：检测按钮选择details(1)、输入框/状态/页脚/tooltip一致。详见 [06_serial_port_detection.md](06_serial_port_detection.md) |

## v4.2 DTR/RTS防锁死优化

| 问题 | 根因/参考 | 修复与验证 |
|---|---|---|
| 一开始给下位机发数据/打开串口，下位机锁死 | 参考 `CASE_2026-11-15_MATLAB_IMU_DEBUGGER.md` 与 `MPU6050_IMU_Debugger_v2.m` 的串口连接：MATLAB `serialport`打开时拉高DTR/RTS；若DTR→NRST、RTS→BOOT0会复位或进BOOT。原`SerialTransport.open`未释放握手线、未等待启动，GUI首帧即发 | 真实open后先`setDTR(false)`再`setRTS(false)`，`flush→pause(1.5)→flush`后才IsOpen/首帧；属性ReleaseDTR/ReleaseRTS/BootDelay_s默认true/true/1.5，HandshakeWarning/OpenTrace诊断；GUI跟踪页新增释放DTR/RTS复选框+启动等待s(默认1.5)；失败警告不静默；Loopback不触碰硬件。组6（34）：精确顺序/默认值/高级关闭/非法等待/Loopback；组8（68）：默认控件/状态字段。docs [07_serial_dtr_rts_safe_open.md](07_serial_dtr_rts_safe_open.md)。虚拟COM1真实open验证DTR/RTS释放成功，真实下位机硬件在环未做 |

## 0. v2 追加要求（本轮重点）

| 用户要求 | 实现位置 | 验证 | 交付/证据 |
|---|---|---|---|
| 1. 尺寸按官方 15×44 mm | `+radar/defaultParams.m`: `packageLength_mm=44`（长边前向）、`packageWidth_mm=15`；所有几何从P派生，探测前端偏移22mm；GUI/报告/推荐重新生成 | 组1/2/3/4/8/9 数值基线全部改为44×15：初始间隙258.28069991mm、前端原点偏移22、初值覆盖率96.0622%、推荐布局/评分/截图 | README §2/§6；五张旧截图重生成；`recommended_layout.*` |
| 2. 按官方材料串口协议做模拟数据测试 | 官方V1.03协议：`+ld2450/*` 编解码+流式解析；`track.simulate`每帧生成30B原始帧，再经解析/局部→全局才进Kalman；测试官方示例/多目标/缺失槽/分片/坏帧尾 | 组5 LD2450协议 **23**断言；组7跟踪闭环 **21**断言（原始帧、槽数一致、解析全帧无错）；官方示例 `AA FF…0E 03 B1 86…`→x=-782,y=1713,speed=-16,res=320且重编码逐字节相同 | README §4；[03_serial_protocol.md](03_serial_protocol.md)；官方PDF归档 `docs/references/LD2450_serial_protocol_V1.03_official.pdf`；`output/tracking_serial_*` |
| 3. 设计目标跟踪算法、预测动态信息控制云台 | `+track`: CV Kalman[x,y,vx,vy]、卡方门限、最近邻+同帧双雷达融合、遮挡滑行、丢失撤销/重捕、`predictAt` 0.18s；`+gimbal/controllerStep`把预测方位变成270°行程/PWM | 组7：初始布局任一检测93.78%、航迹可用100%、位置RMS55.69mm、预测RMS89.00mm、速度误差158.2mm/s、241/241 ACK；离群拒绝/丢失/重捕；组6控制限幅/限速/保持 | README §5；[04_tracking_algorithm.md](04_tracking_algorithm.md)；`output/tracking_demo.json`；截图05；`output/tracking_serial_log.csv/.hex` |
| 4. 设计串口通讯协议并说明，便于下位机；当前仅Y平面270°舵机 | 自定义115200 8N1二进制帧：`A5 5A|VER|TYPE|SEQ|LEN|PAYLOAD|CRC16-CCITT-FALSE`；`PAN_SET`/`STOP`/`ACK`；270°映射中位135°/[-135,+135]°/限幅/180°s限速/TTL350ms；`VirtualServo`回环；下位机C CRC/解析伪代码/字段表/TTL/接线说明 | 组6 **21**断言：CRC标准向量0x29B1、方位↔行程↔PWM、限幅/限速、SET/ACK/STOP固定hex、坏CRC/长度/角度拒绝、虚拟舵机 | [03_serial_protocol.md](03_serial_protocol.md)（§2完整开发说明）；README §5.3/§9；GUI“跟踪串口” |
| 5. 退出键无法退出修复 | `onCloseRequest(varargin)`接受`(src,event)`；独立try/catch停止/删除 cruise/track timers、finally delete(fig)；新增`KeyPressFcn=@onKeyPress`支持Esc/Ctrl+Q；`apiClose`调用带参路径 | 组8 **54**断言含实际`hFig.KeyPressFcn(hFig,{Key:'escape'})` 后图窗销毁；第二实例 `h2.CloseRequestFcn(h2,[])` 双参数调用销毁 | README §1“退出键修复”；GUI测试 |

## 1. 初始任务书 P0/P1 需求（v2 仍满足）

| 要求 | 实现 | 验证/证据 |
|---|---|---|
| 在初版基础上审查/修正，不直接重写 | 保留单入口、集中P、旋转矩阵/SAT/颜色思路；初版原样归档 + 逐项审查 | `docs/01_existing_code_audit.md`；`docs/original_radar_layout_simulator_2.m`（SHA核对一致） |
| 参数集中、单位明确 | `+radar/defaultParams.m`，所有 `*_mm`/`*_deg`；`validateParams` 校验 | README §2.2；组1末非法参数、组9非法协议符号 |
| 旋转矩形封装400→v2官方44×15、长边前向、随yaw旋转 | `poseToGeometry`、`rectVertices`、`rotateYaw` | 组1并排85mm、前后456mm、交叉90°170.5mm、初值间隙258.28069991mm；截图01/03/06 |
| 不可碰撞、真实最小间隙≥5、非保守膨胀近似 | SAT判接触/交；4×4边对 segmentDistance 求精确最短欧氏距离 | 组1 gap=5合法、4.9不合法、接触gap0碰撞、中心距300≠真实间隙258.28 |
| 底板边界、偏航范围 | 四旋转顶点算每边余量；`yawRange_deg`；优化候选额外≥5mm装配余量 | 组1 x345越界2.5mm、旋转小底板越界、yaw超界；组4要求板边余量≥5 |
| 全局X右/Y前/局部x右/y前/yaw零+Y正向右/R矩阵/正反转换 | `rotateYaw`, `poseToGeometry`, `localToGlobal`, `globalToLocal` | 组2：yaw0/+90已知点，前端偏移22，往返最大9.375e-13mm，双雷达回算约2e-13mm |
| 统一探测原点（不混中心/前端） | 全工具唯一`poseToGeometry`：O=C+R*[0;L/2]；只允许frontCenter；覆盖/绘图/跟踪都调用 | 组2/3/7；README §2.1；无重复判定公式 |
| 水平FOV120、min/max距离可配、边界含/排除测试 | `coveragePoints`用局部`atan2d(x,y)`/hypot；1e-9容差；内弧绘制 | 组3（37）：正前、±60边界、60.01外、min/max各0.1mm内外、后180°、重叠/盲区点 |
| 动态目标（滑块/数值域/预设/自动巡航），显示双局部坐标/状态/共识/方位角 | GUI目标页、`analyzeTarget`、`gimbalBearing` | 组8：真实滑块/域回调、预设代表点、巡航移动/暂停不漂移、双估计残差~e-13、盲区标签 |
| 覆盖/重叠/盲区/并集面积、覆盖率/盲区率/重叠占覆盖比、ROI明确 | `coverageStats`显式ROI/优先区25/20mm栅格；面积守恒；view不入分母 | 组3/README§3.2：ROI36m²、视野改变面积差<1e-9、守恒、解析扇区误差0.004%、20/10mm收敛<0.05% |
| 不依赖未确认工具箱 | 仅基础MATLAB（uifigure/uiaxes/timer/jsonencode/uiprogressdlg/serial无关） | 本机R2024a实测；无第三方安装 |
| 自动布局搜索，Score权重可配，不盲目重叠 | `optimizeLayout`双对称族粗搜+6DOF精修+终评；score三项；有效重叠仅优先走廊；GUI权重/摘要；v3 ROI下重优化 | 组4（v3）：13300候选/10110可行/14336评估，score0.684083→0.728371，+0.044288，合法且板边余量119.675mm；组8权重→公式标签→优化采用 |
| 推荐参数保存/评价依据/结果输出 | `recommended_layout.json/.m/_report.md`；`saveRecommendation`、`exportCurrentResult`、`track.exportLog`、`build_deliverables` | 组8/9：推荐三产物、根目录JSON/.m一致、当前快照、推荐报告结构、跟踪日志CSV/HEX |
| GUI美化 | 顶部品牌栏、4KPI卡、ROI/优先区/完整扇区线/旋转封装主图、细节放大图、5标签卡片式配色 | 6张真实1560×932截图 |

## 2. 测试1–5 对照（v2）

最新 [test_report.md](test_report.md)：**9/9 组通过，270 项断言，约47 s**（v4.2精确用时以报告首部为准）。

| 任务书测试 | 自动测试组（断言） | 关键实测 |
|---|---|---|
| 测试1 封装几何 | 组1（23） | 并排85mm；前后456mm；交叉90°170.5mm；重叠/接触碰撞gap0；gap5/4.9阈值；初值258.28069991mm且合法；x越界2.5mm；旋转小底板越界；yaw越界；非法参数 |
| 测试2 坐标转换 | 组2（22） | yaw0/+90已知点、yaw-45原点(-165.556,15.556)、22mm偏移、多角度往返9.375e-13mm、双雷达共识约2e-13mm、协议符号、方位角 |
| 测试3 探测覆盖 | 组3（37） | 新40m² ROI下正前/±60边界/min/max边界/后180°/重叠盲区/守恒/解析面积/栅格收敛1.51e-5 |
| 测试4 动态仿真 | 组8（68，真实GUI回调）+ 组7（32，跟踪闭环） | 参数滑块/域/目标/预设/巡航/权重/优化/保存载入/导出；放大可调随机路径/轨迹页/主图overlay/跟踪回放暂停日志；默认串口关闭/无效COM回退/串口检测排序/DTR/RTS握手默认；Esc/CloseRequestFcn退出；固定回归及随机路径跟踪阈值 |
| 测试5 结果输出 | 组4（15）+组6（34）+组9（16） | 推荐v3可行/评分基线/ROI稳定解/板边余量/内聚对称；SerialTransport回环发送/DTR-RTS安全顺序；v4.1串口检测排序；云台协议固定hex与CRC；推荐JSON/.m/MD一致；跟踪指标/日志；当前快照可复算 |

## 3. 范围、假设与未实现

- **已改尺寸**：44×15 mm 官方裸模块为默认；不再有400mm矛盾。如果实际装壳，尺寸必须由用户统一修改并重建。
- **仿真参数**：minRange200、maxRange6000、FOV120°/70°、底板±350/±300、ROI/优先区、噪声35mm/滤波假设55mm、丢弃窗口、轨迹、舵机PWM500–2500us等均为任务仿真初值/假设，不是厂家逐台保证或实测机械图。
- **官方协议**：上报帧无CRC；本项目只实现上报帧编解码/流式解析；雷达配置命令（FD FC…）未实现（只在官方文档/参考中）；解析不了载荷翻转。 
- **未实现**：完整ESP32固件/真实UART驱动/硬件在环；真实舵机PWM/电流/速度闭环/限位/TTL回中；俯仰轴；多目标多航迹/完整数据关联；相机/视觉；串口原始配置命令。仿真中 `VirtualServo` 只做协议/行程/ACK，不模拟真实PWM定时和TTL看门狗；下位机必须按 docs/03 §2.6 实现。
- 2D俯视不含垂直视场遮挡、高度、多径、RCS、雨雾/温湿度/震动、检测概率/虚警；优化是确定性启发式非全局最优证明。
