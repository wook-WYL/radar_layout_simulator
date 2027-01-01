# 双 LD2450 毫米波雷达安装布局、覆盖仿真与云台跟踪（v4.2）

MATLAB R2024a 基础功能实现：双雷达二维几何/封装约束、显式 ROI 覆盖分析、官方 LD2450 30 字节串口协议模拟、Kalman 跟踪预测、270° 水平云台控制协议与闭环仿真。v3 在 v2 上按追加要求完成：

1. **每次仿真随机路径**：在优先目标走廊内随机生成平滑 Lissajous 曲线（形状/幅值/频率/相位/中心均随机）；记录实际 `pathSeed`，可用同 seed 完全复现。
2. **左侧覆盖大图实时叠加点位**：跟踪回放时在左侧主图叠加灰真值、紫估计、青预测轨迹与当前真值/估计/预测标记；原静态演示目标在跟踪模式下隐藏，避免混淆。
3. **可选真实串口实时发送**：跟踪页新增“物理串口发送”、COM 口输入与“检测端口”。**默认关闭，不访问任何串口，无硬件可完整运行虚拟闭环**；启用后在回放每一帧通过基础 MATLAB `serialport` 把同一 `PAN_SET` 命令实时写出，结束发送 `STOP`。端口不存在/打开或发送失败自动回退仅虚拟模式，不阻断仿真。
4. **ROI 大小联合优化**：默认 ROI 由任意初值 `[-3000,3000]×[0,6000]` 36 m² 优化为 **`[-4000,4000]×[0,5000]` = 40 m²（8000×5000 mm）**；布局也在此 ROI 下重新优化为 v3 稳定解。原则、搜索与对比解释见 §6/§7 与 [docs/05_roi_optimization.md](docs/05_roi_optimization.md)。
5. 保留并增强 v2 的官方 44×15 mm 尺寸、官方协议模拟、跟踪/预测、270° 舵机、**Esc/窗口关闭退出修复**。

**v4（本轮）：放大随机轨迹并开放参数调节。** 默认轨迹包络由 v3 的 priority 小走廊（实际约 X±1500、Y1700..4300 mm）放大到 **X[-2800,2800] × Y[600,4500] mm**（宽5600×高3900，约1.9倍宽、1.5倍高），中心/幅值/频率/相位仍随机。新增第5个 **“轨迹”** 页：可调包络中心 X/Y、X半宽、Y半高、速度倍率、固定随机种子（0=自动），实时预览随机幅值/频率/最大范围；默认速度倍率0.70以保持大范围运动的跟踪精度。“应用参数并运行仿真”直接生效，也可修改后回“跟踪”页运行（每次运行自动应用当前轨迹参数）。

**v4.1：优化物理串口检测。** 不再使用`serialportlist('available')`的第一个端口（原实现会误选COM1等虚拟口），改为合并`serialportlist('available'/'all')`、Windows `SERIALCOMM`注册表与PnP设备描述，按“USB转串口/实际适配器 > PnP未命名的可用实际口 > 一般系统端口 > ELTIMA/VSBC/Virtual/Bluetooth虚拟口”评分；同分按COM数值降序（COM11>COM2>COM1），典型环境`COM1/COM2(ELTIMA)+COM11(实际)`会优先选中**COM11**。检测显示“已选COMxx”及候选列表，tooltip给出每口分数/分类/依据，便于人工核对。实现见 [+gimbal/listSerialPorts.m](+gimbal/listSerialPorts.m) 与 [+gimbal/rankSerialPorts.m](+gimbal/rankSerialPorts.m)。

**v4.2：物理串口防锁死（DTR/RTS安全打开）。** 参考 `D:\ZILIAO\STM32\CUP_1_CMAKE\Docs\Troubleshooting\CASE_2026-11-15_MATLAB_IMU_DEBUGGER.md` 与 `D:\ZILIAO\MATELAB\MPU6050_IMU_Debugger_v2.m`：MATLAB `serialport`打开时把DTR/RTS拉高，若DTR→NRST、RTS→BOOT0会复位/锁在BOOT。现在真实打开后立即 **先`setDTR(false)`、后`setRTS(false)`**，再`flush→pause(1.5s)→flush`，之后才允许首帧发送；默认`ReleaseDTR=true,ReleaseRTS=true,BootDelay_s=1.5`，且不设置Terminator。GUI跟踪页新增“释放DTR”“释放RTS”复选框和“启动等待s”数值域（0..10，默认1.5），status/tooltip/页脚显示实际握手步骤或setDTR/setRTS失败警告。Loopback不触碰DTR/RTS，不影响自动测试。详见 [docs/07_serial_dtr_rts_safe_open.md](docs/07_serial_dtr_rts_safe_open.md)。

![v4 初始布局界面](screenshots/01_overview_initial.png)

> 真实 MATLAB R2024a `exportapp` 渲染。`screenshots/05_tracking_serial.png` 展示放大随机路径回放、左侧主图实时点位叠加、右侧跟踪/舵机/串口状态；`screenshots/06_trajectory_params.png` 展示新增的轨迹参数页。

---

## 1. 快速运行

环境：MATLAB R2024a（Windows 实测），基础 MATLAB：`uifigure/uiaxes`、`timer`、`jsonencode`、`uiprogressdlg`、`serialport`。无附加工具箱、无 Python、无硬件依赖。

```matlab
cd('D:\ZILIAO\MATELAB\radar_layout_simulator_2')
radar_layout_simulator
```

```matlab
% 完整自动测试：v4.2 当前 9组 / 270项断言 / 约47s
addpath('tests'); run_all_tests;

% 重建推荐布局、ROI优化、备选、跟踪串口日志与7张截图
addpath('scripts'); build_deliverables;

% 载入已保存推荐姿态启动
radar_layout_simulator('InitialLayout','recommended');

% 无界面 API：真实 uifigure 回调链
app = radar_layout_simulator('Visible','off');
app.optimize();                   % v3 ROI/layout
app.runTracking();                % 每次随机路径 + 自动回放 + 左侧主图叠加点位
tr = app.getTrackingResult();     % 包含 pathSeed/pathConfig/原始帧/估计/预测/命令帧
cfgPath = app.getPathConfig();    % v4：当前随机包络/速度倍率/seed（默认 X±2800,Y600..4500,×0.70）
files = app.exportTracking();     % CSV/HEX逐帧日志（CSV含path_seed）
app.stopTracking();               % 暂停回放（虚拟串口不关闭；物理串口暂停不自动STOP）
app.close();                      % 修复后的 CloseRequestFcn 路径
```

### 页面操作（6 个标签：安装布局 / 目标 / 优化 / 跟踪 / 轨迹 / 说明）

| 页面 | v4 操作说明 |
|---|---|
| 安装布局 | 两雷达 X/Y/偏航角滑块 + 数值域；实时 KPI/状态/覆盖主图/安装细节。ROI 边框现在为 8000×5000 mm；非法布局红框/红色原因；自动优化候选额外≥5 mm 板边装配余量。 |
| 目标 | 全局目标滑块/数值域、重叠区/盲区/仅R1/仅R2代表点、Lissajous 手动巡航；显示两雷达局部读数、回算全局、共识差、云台水平方位角。 |
| 优化 | 编辑权重；自动优化布局（在 v3 ROI 下）；保存/载入推荐；查看评价依据、搜索统计、板边余量。 |
| 跟踪 | “运行跟踪仿真”：按轨迹页当前参数生成**放大随机路径** + 241 帧官方原始串口数据 → 流式解析 → Kalman/预测 → 270° 舵机 → CRC/ACK 虚拟回环；自动回放，**左侧大图和右侧轨迹图同时实时更新点位**；可暂停、导出 CSV/HEX。顶部有“物理串口发送/COM口/检测端口”可选项；v4.2新增“释放DTR/释放RTS/启动等待s”防锁死握手；默认“仅虚拟（默认）”。 |
| 轨迹（v4新增） | 6个可调参数：包络中心X/Y、X半宽、Y半高、速度倍率、固定随机种子（0=自动）。前5项同时提供滑块+数值域；输入中心改变时半宽/半高上限自动适配ROI边界。摘要实时显示包络宽高、随机幅值范围、中心抖动、ω范围、随机轨迹最大范围、当前seed。按钮：“应用参数并运行仿真”、“恢复默认随机轨迹”。 |
| 说明 | 模型、官方协议、跟踪、云台映射、ROI/放大随机路径/可选真实串口与假设的界面内摘要。 |

### 退出（v2修复，v3回归保留）

`onCloseRequest(varargin)` 接收 `(src,event)`；独立 `try/catch` 停止/删除巡航与跟踪计时器、关闭物理串口并发送 STOP，最后 `delete(fig)`。支持 **Esc / Ctrl+Q / 窗口关闭按钮 / `app.close()`**。v3自动测试用真实 `KeyPressFcn(Esc)` 和 `CloseRequestFcn(h2,[])` 验证图窗销毁。

### 物理串口怎么选（默认不用硬件也能跑）

- 默认：`物理串口发送` 未勾选 → `getSerialState.open=false`，**不调用也不打开串口**，虚拟串口/ACK回环完整工作。
- 有硬件：连接下位机 UART（建议115200 8N1、共地、3.3V TTL）→ 点击“检测端口”或手动输入 COM 号（如 `COM11`）→ 勾选“物理串口发送” → “运行跟踪仿真”。**检测会按PnP/虚拟口识别排序并自动选最可能的实际串口**，例如`COM1/COM2(ELTIMA虚拟)+COM11(实际CH340/USB或PnP缺失的实际口)`优先选`COM11`，不再盲取COM1；页脚显示全部候选，状态tooltip显示评分/分类/依据。程序打开串口后，回放的每个有效 `PAN_SET` 帧实时写出；回放结束自动发送 `STOP`；关闭图窗/恢复初始/切换布局会发送 STOP 并关闭串口。
- 没硬件/错口：勾选并运行会尝试打开，失败时状态/页脚提示并自动取消勾选、回退仅虚拟；不会阻断仿真。测试用无效`COM999`覆盖此回退。
- `+gimbal/SerialTransport.m` 封装 `serialport`，默认 fire-and-forget 写命令并尽力非阻塞读取下位机 ACK 字节；**v4.2真实打开后先释放DTR再释放RTS、flush、等待1.5s、再flush，之后才发首帧**；setDTR/setRTS失败写入`HandshakeWarning`并在界面警告。`Loopback=true`为无硬件自动测试后端，不访问真实COM/DTR/RTS。
- **防锁死排查**：若打开/首帧仍锁死，先取消物理发送、拔插/按板复位；用VOFA+正常即固件没死，重点查DTR/RTS是否接NRST/BOOT0或换无自动下载电路USB-TTL。`serialport`构造瞬间可能仍拉高一次，工具释放后给1.5s启动窗口；必要时把“启动等待s”加大到2.5~3s，具体见 [docs/07_serial_dtr_rts_safe_open.md](docs/07_serial_dtr_rts_safe_open.md)。
- 真实串口链路当前未在本机硬件上实测；协议文档、字段、CRC、伪代码、TTL/标定见 [docs/03_serial_protocol.md](docs/03_serial_protocol.md)。

---

## 2. 坐标系统、官方 44×15 mm 与探测原点

- 长度 mm、角度 deg；全局 X右/Y前；局部 x右/y前；`atan2d(x_local,y_local)`（0°=正前，右正左负）。
- `yaw=0` 朝+Y，正 yaw 向右：`R=[cosd(yaw) sind(yaw); -sind(yaw) cosd(yaw)]`。
- 滑块/保存参数 `x,y` 是**封装几何中心 C**；探测原点**全工具唯一**为封装前端面中心：

```text
O = C + R*[0; L/2]                 % L=44 mm -> 前向偏移22 mm
P_local = R' * (P_global - O)
P_global = O + R * P_local
```

`radar.poseToGeometry` 是唯一来源；覆盖、统计、绘图、目标分析、跟踪仿真均调用它，`sensorOriginMode`只允许 `'frontCenter'`。v2 已把尺寸按官方裸模块修正为 **44 mm（长边前向）×15 mm（宽）**，早期400×15/40 mm假设废弃。

唯一参数源：[+radar/defaultParams.m](+radar/defaultParams.m)：

| 字段 | v3默认 | 说明 |
|---|---:|---|
| `packageLength_mm`,`packageWidth_mm` | 44,15 | 官方裸模块 |
| `minGap_mm` | 5 | 精确最小欧氏间隙 |
| `fov_deg`,`verticalFov_deg` | 120°,70° | 二维只用水平 |
| `minRange_mm`,`maxRange_mm` | 200,6000 | 仿真假设，非厂家逐台保证 |
| `boardX_mm`,`boardY_mm` | [-350,350],[-300,300] | 底板边界，旋转后四顶点检查 |
| `yawRange_deg` | [-180,180] | 允许偏航 |
| `roiX_mm`,`roiY_mm` | **[-4000,4000]**,**[0,5000]** | v3优化ROI：8000×5000 mm=40 m² |
| `priorityX_mm`,`priorityY_mm` | [-1500,1500],[1000,5000] | 优先目标走廊12 m²；ROI优化必须包含它 |
| `gridStep_mm` | 20 | ROI/优先区/ROI搜索统一栅格 |
| `roiSearch` | width 3000..9000 step200；depth 5000..7200 step100；yMin0；minCoverageRatio **0.985** | v3 ROI搜索范围/质量阈值 |
| `viewX_mm`,`viewY_mm` | [-5400,5400],[-1200,6900] | 仅绘图视野 |
| `weights` | 0.65/0.25/0.10 | 覆盖/盲区/有效重叠 |
| `search.minBoardMargin_mm` | 5 | 自动优化装配板边余量偏好 |
| `protocol.xSign/ySign` | +1/+1 | LD2450局部符号标定 |

---

## 3. 机械约束/探测/面积验证

- 旋转矩形44×15：`rectVertices`、`satIntersect`（重叠/接触均碰撞）、`rectGap`（SAT + 4×4边对精确最短欧氏距离，不是膨胀SAT）；`validateLayout`返回间隙/板内余量/越界量/原因/角度合法性。
- 初始布局：精确间隙 **258.28069991 mm**，板内余量 **179.14/179.14 mm**，合法。已知测试：并排85 mm、前后456 mm、交叉90°170.5 mm、gap5合法/4.9不合法、中心距300≠真实间隙258.28。
- 单雷达探测条件 `minRange ≤ hypot(x,y) ≤ maxRange` 且 `|atan2d(x,y)| ≤ FOV/2`；边界1e-9容差；完整内外弧/径向边；覆盖统计只在显式ROI内。
- 面积（v3 ROI40m²，初始布局20mm栅格）：覆盖39.6360m²、R1=22.3724m²、R2=22.3724m²、重叠5.1088m²、盲区0.3640m²；覆盖率 **99.0900%**、盲区率 **0.9100%**、重叠/覆盖12.8893%、优先走廊覆盖率100%、有效重叠率42.2733%。`covered+blind=roi`、`r1+r2=covered+overlap`、`coverageRatio+blindRatio=1`；改变view不改变面积。20→10mm：覆盖面积相对变化1.51e-5、重叠3.91e-5。单雷达1500mm/200mm/120°解析面积2,314,306.59mm²，10mm估计2,314,400mm²，误差0.004%。
- 坐标/动态目标：组2往返最大9.375e-13mm、双雷达回算约2e-13mm；`analyzeTarget`显示双局部读数/距离/角度/回算全局/共识差；盲区/未探测不参与共识。`protocolToLocal`支持xSign/ySign镜像标定。

---

## 4. 官方 LD2450 串口协议模拟（v2实现，v3继续使用）

官方V1.03（[归档PDF](docs/references/LD2450_serial_protocol_V1.03_official.pdf)）：

```text
AA FF 03 00 | 目标1 8B | 目标2 8B | 目标3 8B | 55 CC        共30字节，10Hz，256000 8N1，无CRC
每个槽（小端）：X(2B) Y(2B) speed(2B) distance_resolution(2B)
X/Y: 非补码符号位；最高位1 -> raw-0x8000，0 -> -raw；单位mm
speed: 同编码，cm/s，正=远离；resolution: uint16 mm；缺失槽=8个0x00
```

- 官方示例 `AA FF 03 00 0E 03 B1 86 10 00 40 01 … 55 CC` → `x=-782mm,y=1713mm,speed=-16cm/s,res=320mm`，重编码逐字节一致（测试）。
- `+ld2450/encodeSigned/decodeSigned`、`encodeReportFrame/decodeReportFrame`、`StreamParser`支持多目标/中间缺失槽/任意分片/多帧/垃圾字节/跨chunk帧头前缀/坏帧尾重同步计数。官方帧无CRC，载荷位翻转无法由协议本身发现。
- `track.simulate`每帧真实生成30字节原始帧 → `StreamParser`解码 → `protocolToLocal` → `localToGlobal` → 跟踪；**不直接喂真值**。241帧全部无错解析、解析槽数等于模拟探测帧。

---

## 5. 目标跟踪、随机路径、实时大图点位与 270° 舵机

### 5.1 Kalman 跟踪/预测（docs/04）

- 状态 `[X;Y;VX;VY]` 全局mm/(mm/s)；CV模型F/Q；H位置，R=σm²I（σm=55mm；模拟雷达噪声σ=35mm）。
- 起始：未建航迹选靠近 `[0,3000]` 的观测；速度初值0，速度方差大。
- 关联：卡方门限 `d²≤13.816`（2DOF99.9%）；最近邻 + 同帧融合半径350mm内观测等权平均 `R_eff=R/m`；Joseph协方差更新。
- 无观测仅预测 `coasting`，仍用预测控制；连续丢失>10帧（1s）→`lost`、不下发；下一有效观测自动重捕。
- 预测：`p(t+0.18s)=[X+VX*0.18; Y+VY*0.18]`；方位 `atan2d(Xp-Xcam,Yp-Ycam)`。
- 默认24s=241帧@10Hz；三段遮挡 `[7.4,7.9]s,[15.2,15.6]s,[20.3,20.9]s`；遮挡期目标槽全零，不是伪造坐标。单帧6000mm离群必须被卡方拒绝，后续丢失/重捕有测试。

### 5.2 v4 放大且可调的随机路径

[+track/randomPath.m](+track/randomPath.m) 每次默认 `randomizePath=true`：

```text
默认包络: ex=[-2800,2800], ey=[600,4500] mm -> cx0=0,cy0=2550,hx=2800,hy=1950
中心: cx=cx0±0.05*hx (默认±140), cy=cy0±0.05*hy (默认±97.5)
幅值: Ax=hx*(0.65..0.94)=1820..2632mm, Ay=hy*(0.55..0.92)=1072..1794mm
角频率: wx=(0.35..0.65)*scale, wy=(0.24..0.48)*scale；默认scale=0.70
        -> wx=0.245..0.455, wy=0.168..0.336 rad/s；相位±π随机
轨迹: X=cx+Ax*sin(wx*t+phx), Y=cy+Ay*sin(wy*t+phy)
```

- 默认包络 `X[-2800,2800]×Y[600,4500]` 面积21.84m²，宽5600×高3900mm；相比v3约X±1500/Y1700..4300的小轨迹约1.9倍宽、1.5倍高，覆盖优先走廊之外、ROI内更多可用跟踪区。理论最大使用范围约 `X[-2772,2772], Y[658,4442]mm`，实际每次中心/幅值/频率/相位不同。
- 数学上全程保持在用户包络内，包络必须在监测ROI内（`randomPath`会拒绝越界包络）；速度和端点由解析导数给出。
- 每次记录 `result.pathSeed`，`config.path` 保存实际中心/幅值/频率/相位、`envelopeX_mm/envelopeY_mm/speedScale`；`cfg.randomizePath=false`时使用固定回归路径；`cfg.pathSeed=NUM`可完全复现。 
- **v4轨迹页参数**：包络中心X/Y（可调范围ROI内并自动限制半宽/半高上限，保证包络不越ROI）、X半宽、Y半高、速度倍率0.20..2.00、固定种子0..2147483646（0=每次自动随机）；前5项有滑块+数值域。修改后摘要即时重算并显示；`runTrackingSimulation`每次运行前自动读取当前控件，也可在轨迹页直接“应用参数并运行仿真”；“恢复默认随机轨迹”恢复默认包络/速度0.70/自动seed。用无效包络超出ROI、幅值/抖动比例和>1等会由`randomPath`拒绝。
- 随机路径的测量噪声也用同一 runSeed，故日志可重放；`tracking_serial_log.csv` 含 `path_seed` 列，`tracking_demo.json` 含`pathSeed/pathConfig`。
- 默认自动随机（`pathSeed=[]`）通过打乱RNG取种子并避免与上一次自动种子重复；连续两次GUI/测试仿真路径不同。
- 固定seed的数值基线只用于回归（组7），不能当作“GUI每次都一样”；GUI默认随机，截图也会随运行而变。

### 5.3 左侧大图实时点位（v3）

`renderTrackingFrame` 每帧调用 `drawTrackingOverlayOnMain`，在左侧覆盖大图叠加：

- 灰色虚线：整条真值轨迹；紫色实线：Kalman估计轨迹（到当前帧加粗）；青色点线：提前0.18s预测轨迹；
- 当前真值深灰星、当前估计白心紫圈、当前预测白心青三角、估计→预测短线、`t=xx s 实时跟踪点`标签；
- 每个回放tick只删除/重建 overlay 图形句柄，不重算覆盖栅格；`refreshAll`/目标/权重改变时也会按最新底图重绘 overlay。改变布局会清空旧跟踪结果及overlay，防止旧点位叠加到新布局。
- 跟踪模式下隐藏原静态演示目标；退出跟踪/清空后恢复静态目标。左侧大图标题切换为“ROI 内覆盖 + 跟踪实时点位：灰真值 / 紫估计 / 青预测”。
- 自动测试检查 `overlayCount>0`、主图标题含“实时”、清空后`overlayCount=0`且按钮复位。

### 5.4 270°水平舵机/上下位机协议

默认：行程0..270°，中位135°=+Y；方位范围[-135°,+135°]；行程增大→向右；PWM500..2500µs；限速180°/s（10Hz每帧≤18°）；启动中位；lookahead0.18s；TTL350ms。控制：

```text
target_travel = clamp(135° + direction*bearing_limited,0°,270°)
travel_next = previous + clamp(target_travel-previous, ±180°/s*dt)
pwm_us = round(500 + travel_next/270*(2500-500))
```

无有效目标：`valid=false`，保持行程不发新帧。仅控制 **Y平面水平（方位）舵机**，不含俯仰/PID/电流环。真实舵机PWM端点须标定。

自定义上位机↔MCU协议（115200 8N1，CRC16-CCITT-FALSE，poly1021/initFFFF/no xor；`"123456789"→0x29B1`）：

```text
A5 5A | VER=01 | TYPE | SEQ(u16LE) | LEN(u16LE) | PAYLOAD | CRC16(u16LE)
0x01 PAN_SET LEN6: angle_cdeg u16LE(0..27000) | flags u8(bit0=enable) | ttl_ms u16LE | reserved=0
0x02 STOP    LEN0: 关闭PWM/释放，需下一显式enable恢复
0x81 ACK     LEN4: acked_type u8 | status u8(0成功1CRC错2类型/长度3越界4未就绪) | applied_angle_cdeg u16LE
```

示例（MATLAB实际构造/校验）：

```text
PAN_SET seq1,180.00°,enable1,TTL350ms: A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C
ACK seq1,acked01,status0,180.00°:       A5 5A 01 81 01 00 04 00 01 00 50 46 96 CB
STOP seq2:                               A5 5A 01 02 02 00 00 00 5B E2
```

下位机字段表、CRC C代码、解析伪代码、失败ACK/状态机、TTL看门狗回中、PWM标定、电气/接线说明见 [docs/03_serial_protocol.md](docs/03_serial_protocol.md)。v3新增 `gimbal.SerialTransport`：`serialport`写真实COM / `Loopback=true`无硬件测试；`VirtualServo`只做协议/ACK回环，不模拟真实PWM定时和TTL。

### 5.5 跟踪闭环指标（v4）

| 指标 | 固定回归路径（初始布局，randomize=false） | **推荐v3布局 + v4默认放大随机路径 seed=20261218** |
|---|---:|---:|
| R1 / R2 检测率 | 58.92% / 62.24% | **91.70% / 64.73%** |
| 任一检测 / 双雷达同时 | 93.78% / 27.38% | **93.78% / 62.66%** |
| 平均 / RMS / P95 / 最大位置误差 | 47.75 / 55.69 / 88.58 / 216.97 mm | **37.56 / 45.56 / 81.44 / 205.15 mm** |
| 平均速度误差 | 158.19 mm/s | **121.70 mm/s** |
| 0.18s预测误差 平均 / RMS | 78.60 / 89.00 mm | **61.09 / 72.26 mm** |
| 舵机行程范围 / PWM范围 | 102.11–170.99° / 1256–1767 µs | 101.88–203.30° / 1255–2006 µs |
| PAN_SET / ACK成功 / STOP | 241 / 241 / OK | **241 / 241 / OK** |
| 饱和帧 / 限速帧 | 0 / 0 | 0 / 1 |

GUI/自动随机路径每次不同。v4默认放大包络下抽样推荐v3布局12个固定种子：任一检测率均93.78%、双雷达同时至少约41.5%、位置RMS约39–66mm、预测RMS约60–109mm、全部241/241命令ACK、无饱和、限速≤3帧；初始布局随机测试RMS约40–69mm（阈值<150mm）。大范围随机轨迹比v3小轨迹穿越更多单雷达区/遮挡边界，所以位置/预测RMS比v3演示高但仍满足工程阈值；速度倍率0.70是范围与可跟踪性的默认折衷，可在轨迹页调低/调高。这是二维仿真/固定噪声/轨迹分布下的统计，不是对真实人体的精度承诺。完整推荐演示指标见 [output/tracking_demo.json](output/tracking_demo.json)，逐帧日志见 `output/tracking_serial_log.csv` / `.hex.txt`。

---

## 6. v3 ROI 大小优化与联合布局（问题4）

完整解释见 [docs/05_roi_optimization.md](docs/05_roi_optimization.md)，实现 [radar.optimizeROI](+radar/optimizeROI.m)、[radar.optimizeLayoutAndROI](+radar/optimizeLayoutAndROI.m)，机器结果 [output/roi_optimization.json](output/roi_optimization.json)。

### 6.1 为什么要“优化ROI”，不能把ROI任意缩小

覆盖率/盲区率分母都是ROI面积；如果只把ROI缩到一个全被覆盖的小块，覆盖率可以“刷到100%”，却丢掉了真正要监视的目标区域，这是指标游戏。v3把ROI当作**监测合同**：

- ROI形式：`[xSym-W/2, xSym+W/2] × [yMin, yMin+D]`，`xSym=mean(priorityX)`，`yMin=0`；
- **硬条件**：必须完整包含优先目标走廊 `X[-1500,1500],Y[1000,5000]`；四个ROI角点的水平方位必须在270°舵机可达范围±135°内；并集覆盖率必须≥ **98.5%**；
- **优化目标**：满足硬条件时最大化 **被至少一部雷达覆盖的绝对面积 coveredArea（m²）**——不是最大化覆盖率比例；并列取覆盖率更高、ROI更小；
- 候选：`W=3000:200:9000mm`，`D=5000:100:7200mm`，共713个；在20mm栅格上用积分图精确/快速计数；可行208个；
- 该问题与布局耦合：`optimizeLayoutAndROI` 交替“布局优化→固定布局下ROI优化→新ROI下布局优化”直到ROI不变。默认P已是稳定解：8000×5000mm、布局R1(-212.5,6.25,+31.25°)/R2(212.5,6.25,-31.25°)。这是确定性工程启发式，不是全局最优证明，依赖权重/质量阈值/40m²等。

### 6.2 ROI优化结果与解释

| 同一推荐v3布局下的指标 | 旧v2默认ROI `[-3000,3000]×[0,6000]`（36m²） | **v3优化ROI `[-4000,4000]×[0,5000]`（40m²）** |
|---|---:|---:|
| 覆盖面积 | 34.8408 m² | **39.4328 m²**（+4.5920） |
| 盲区面积 | 1.1592 m² | **0.5672 m²**（−0.5920） |
| ROI覆盖率 | 96.78% | **98.582%** |
| ROI盲区率 | 3.22% | **1.418%** |
| ROI面积 | 36 m² | 40 m²（更宽±4000、较浅0..5000） |
| 优先走廊有效重叠率 | 91.1333% | **91.1333%**（优先区未变） |

解释：v3 ROI变得更**宽而浅**，把旧前后方向6000mm远端/上方盲角多的一段（5000–6000mm）裁掉，换取向横向±4000mm扩展。对于左右内聚的44mm小封装雷达，这个形状同时获得更大的绝对覆盖（+4.59m²）、更小的盲区（−0.59m²）、更高的覆盖率和盲区率；并非靠缩小总面积（反而从36→40m²）。代价是监测纵深从6000降到5000mm（不再承诺0–6000全深），旧ROI在远端有更多重叠（19.72m² vs 15.50m²）但盲区/覆盖面积更差；若工程合同必须覆盖到Y=6000mm，应把`roiY_mm=[0 6000]`（或增加`roiSearch.depthMin_mm=6000`）并重新优化布局，不能默认套用v3结果。

### 6.3 v3 布局推荐（在v3 ROI下重新优化）

搜索：外展+内聚两对称族粗搜13300候选（25mm位置步长/5°偏航步长）→过滤碰撞/间隙/板内/偏航/≥5mm板边余量→10110可行 →top差异化6种子+初始=7种子做6DOF精修 →全部回20mm栅格复评。默认14237次评估，约5–7s。保存于 [recommended_layout.json](recommended_layout.json)/[.m](recommended_layout.m)/[报告](recommended_layout_report.md)。

| 参数 | 初始布局 | **v3推荐（默认权重）** |
|---|---:|---:|
| R1 中心 / yaw | (-150,0) / -45° | **(-212.5, 6.25) / +31.25°** |
| R2 中心 / yaw | (150,0) / +45° | **(212.5, 6.25) / -31.25°** |
| R1/R2 探测前端原点 | (-165.556,15.556)/(165.556,15.556) | **(-201.087,25.058)/(201.087,25.058)** |
| 精确间隙 | 258.2807 mm | **389.3503 mm** |
| 底板内最小余量 | 179.14/179.14 mm | **119.675/119.675 mm** |
| 覆盖 / 重叠 / 盲区面积 | 39.6360 / 5.1088 / 0.3640 m² | **39.4328 / 15.4960 / 0.5672 m²** |
| 覆盖率 / 盲区率 | 99.09% / 0.91% | **98.582% / 1.418%** |
| 重叠/总覆盖 | 12.8893% | **39.2972%** |
| 优先走廊有效重叠率 | 42.2733% | **91.1333%** |
| 评分 w=0.65/0.25/0.10 | 0.6840833 | **0.7283713**（+0.0442880） |

推荐解为左右镜像内聚（R1在左朝右前，R2在右朝左前），在更宽的新ROI内提高实际覆盖/保留优先走廊重叠冗余、盲区更小；初始布局在新ROI本身覆盖也高，但优先走廊冗余明显更低（42.3% vs91.1%）。默认权重的取舍仍可改：例如覆盖率优先 w=[1,0,0] 在新ROI下得到 R1=(-175,275,+62.5°)、R2=(175,275,-60°)，间隙304.2217mm、板边余量8.189/7.505mm、覆盖率99.4%、盲区0.6%、覆盖39.76m²、重叠0.9476m²、盲区0.24m²、有效重叠6.5733%；其代价是重叠/总覆盖仅2.3833%，见 [output/optimizer_alternatives.json](output/optimizer_alternatives.json)。权重/目标变则推荐变，没有唯一答案。

---

## 7. 自动验证与交付

```matlab
addpath('tests'); run_all_tests;
```

v4.2 当前：**9/9组通过、270项断言**，本机约47s（精确见 [docs/test_report.md](docs/test_report.md) 首行与 [output/test_report.json](output/test_report.json)）。

| 组 | 断言 | v3/v4新增覆盖 |
|---|---:|---|
| 封装几何约束 | 23 | 44×15、精确间隙/板边/越界/间隙阈值 |
| 坐标转换与协议符号适配 | 22 | 前端偏移22、往返误差、双雷达共识、符号标定 |
| 探测区域、ROI面积与栅格收敛 | 37 | 新ROI40m²、边界/守恒/解析/收敛 |
| 自动布局优化与推荐可行性 | 15 | 新v3基线、质量约束、优先走廊包含、ROI稳定解 |
| LD2450官方串口帧编解码与流式解析 | 23 | 官方示例/符号位/多目标/缺失/分片/坏帧重同步 |
| 270°云台映射、CRC与上下位机帧协议 | 34 | 含**SerialTransport回环发送/关闭拒发**、CRC/固定向量、**v4.1 COM11 USB口优先于COM1/2虚拟口/PnP缺名/自然数排序/真实环境listSerialPorts、v4.2 DTR→RTS→flush→等待1.5s→flush安全顺序/可选关闭/非法等待拒绝/Loopback不触碰握手** |
| 目标跟踪/预测与串口闭环仿真 | 32 | 固定回归基线 + **放大包络随机路径不同/全程在可调包络/可复现seed/自定义包络+速度倍率/越界拒绝/随机阈值** + 离群/丢失/重捕 |
| GUI交互、动态目标与实时重绘 | 68 | **随机路径、主图overlay实时计数、左侧标题、物理串口默认关闭、无效COM自动回退、v4轨迹页字段回调/包络中心半宽联动/速度与seed应用/摘要预览/恢复默认/固定seed实际运行、v4.1检测按钮调用排序检测器并显示已选/候选/tooltip、v4.2握手控件默认值/状态字段**、回放/暂停/日志/保存/加载/导出、Esc/CloseRequestFcn退出 |
| 推荐保存与导出产物一致性 | 16 | JSON/.m/MD、ROI/跟踪日志/当前快照 |

截图（真实GUI渲染；跟踪图包含随机路径和主图实时叠加）：

- [01 初始布局总览](screenshots/01_overview_initial.png)
- [02 目标与换算](screenshots/02_target_coordinates.png)
- [03 优化后布局与覆盖](screenshots/03_optimized_layout.png)
- [04 自动优化结果与评价依据](screenshots/04_optimization_result.png)
- [05 跟踪串口：左侧大图实时点位 + 随机路径回放](screenshots/05_tracking_serial.png)
- [06 v4 轨迹参数调节页](screenshots/06_trajectory_params.png)
- [07 模型说明](screenshots/07_model_notes.png)

---

## 8. 文件结构与关键交付

```text
radar_layout_simulator.m          % GUI入口（v4：放大可调随机路径、主图overlay、可选真实串口）
+radar/                           % 参数/几何/覆盖/保存 + v3 ROI优化
  defaultParams.m                 % 唯一参数源（ROI/roiSearch/权重/搜索）
  poseToGeometry/rectVertices/satIntersect/segmentDistance/rectGap/validateLayout/...
  optimizeROI.m                   % v3：约束下最大化绝对覆盖面积的ROI尺寸搜索
  optimizeLayoutAndROI.m          % v3：布局↔ROI交替联合优化
+ld2450/                          % 官方30B上报帧编码/解码/StreamParser
+gimbal/                          % 270°映射/PWM/控制/CRC/帧/ACK/VirtualServo
  SerialTransport.m               % v3：可选serialport发送；Loopback无硬件测试后端
  listSerialPorts.m               % v4.1：合并serialportlist/注册表/PnP的鲁棒串口枚举
  rankSerialPorts.m               % v4.1：USB/实际口优先、虚拟口降权、COM自然数降序排序
+track/                           % 跟踪/预测/随机路径/闭环/日志
  randomPath.m                    % v4：可调包络内随机平滑Lissajous + seed（含envelope/speedScale记录）
  defaultConfig.m, trajectory.m, initTracker.m, updateTracker.m, predictAt.m,
  simulate.m, exportLog.m
tests/run_all_tests.m             % 9组270断言；输出test_report
scripts/build_deliverables.m      % 重建推荐/ROI/备选/跟踪指标/日志/7截图
recommended_layout.m/.json/_report.md
output/roi_optimization.json      % v3 ROI候选/最优/旧ROI对比
output/tracking_demo.json         % 推荐布局+演示seed=20261218闭环指标/示例帧
output/tracking_serial_log.csv / tracking_serial_commands.hex.txt
output/optimizer_alternatives.json
output/current_result.json/.md
docs/01_existing_code_audit.md    % 阶段1历史审查
docs/02_requirements_traceability.md % v3/v4需求追踪
docs/03_serial_protocol.md        % 官方雷达帧+下位机控制协议开发说明
docs/04_tracking_algorithm.md     % Kalman/预测/控制算法
docs/05_roi_optimization.md       % v3 ROI设置原则/搜索/对比/解释
docs/06_serial_port_detection.md  % v4.1 串口检测/排序规则/验证
docs/07_serial_dtr_rts_safe_open.md % v4.2 DTR/RTS防锁死安全打开/排查
docs/references/LD2450_serial_protocol_V1.03_official.pdf
docs/test_report.md / output/test_report.json
screenshots/01..07_*.png
README.md
```

---

## 9. 修改/扩展/边界

- 参数修改：编辑 [+radar/defaultParams.m](+radar/defaultParams.m)，改封装/底板/ROI/priority/grid/weights/roiSearch/协议符号；然后 `run_all_tests` + `build_deliverables`。**默认 ROI/推荐布局是联合稳定解；若只改 ROI 或权重，结果会变，需重新确认目标区域。**
- `track.defaultConfig`: `randomizePath=true`、`pathSeed=[]`默认随机；v4可调 `pathEnvelopeX/Y_mm`（默认[-2800,2800]/[600,4500]）、`pathSpeedScale=0.70`；要复现某次运行把该次 `result.pathSeed` 填入`cfg.pathSeed`。固定回归才设`randomizePath=false`。GUI对应“轨迹”页与API `getPathConfig/applyPathConfig/resetPathConfig`。
- `gimbal.defaultConfig`: 行程/中位/PWM/限速/TTL/lookahead等；`SerialTransport(port,115200,false)`真实串口；`Loopback`仅测试。
- **未实现/边界**：真实ESP32固件/硬件在环/PWM中断/TTL看门狗/限流/标定未在本机实测；`VirtualServo`只协议回环，`SerialTransport`只写帧/尽力读ACK字节未解析真实ACK；俯仰轴/PID/速度环/多目标多航迹/完整数据关联/相机视觉未实现；二维模型不含高度/垂直遮挡/多径/RCS/雨雾/震动/探测概率/虚警；随机路径/噪声/权重/PWM/ROI假设均限于方案论证与仿真验证。

---

## 10. 参考来源

- [海凌科 HLK-LD2450 官方产品页](https://hlktech.com/Goods-352.html)：24GHz、最远6m、±60°/±35°、裸模块约15×44mm、UART256000、10Hz。
- 官方《LD2450串口通信协议 V1.03》(2023-10-17)：[本项目归档PDF](docs/references/LD2450_serial_protocol_V1.03_official.pdf) §2.3上报帧/符号位/示例/10Hz。
- [ESPHome LD2450文档](https://esphome.io/components/sensor/ld2450/) 与 [源码](https://github.com/esphome/esphome/blob/dev/esphome/components/ld2450/ld2450.cpp)、[ld2450-proto](https://docs.rs/ld2450-proto/latest/src/ld2450_proto/types.rs.html)（符号位/坐标方向核对）。
- 初版 [radar_layout_simulator_2.m](docs/original_radar_layout_simulator_2.m)、阶段1审查 [01_existing_code_audit.md](docs/01_existing_code_audit.md)（历史400mm假设，仅审计证据）。
