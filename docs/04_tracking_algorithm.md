# 目标跟踪、随机路径、预测与 270° 云台控制算法（v4）

实现位置：[+track/defaultConfig.m](../+track/defaultConfig.m)、[randomPath.m](../+track/randomPath.m)、[trajectory.m](../+track/trajectory.m)、[updateTracker.m](../+track/updateTracker.m)、[predictAt.m](../+track/predictAt.m)、[simulate.m](../+track/simulate.m)、[+gimbal/controllerStep.m](../+gimbal/controllerStep.m)、可选物理发送 [+gimbal/SerialTransport.m](../+gimbal/SerialTransport.m)。协议字节见 [03_serial_protocol.md](03_serial_protocol.md)，ROI见 [05_roi_optimization.md](05_roi_optimization.md)。

## 1. 数据流

```text
每次在可调矩形包络内随机生成路径(记录seed) + 同seed测量噪声 + 遮挡丢帧窗口
      ↓ 双雷达各自 coveragePoint 判定 + 局部坐标/径向速度
LD2450 官方原始30字节帧 (AA FF 03 00 … 55 CC; 非补码符号位; mm/cm/s; 10Hz)
      ↓ ld2450.StreamParser 增量解析
各雷达观测目标槽 → protocolToLocal 标定 → localToGlobal(各自 O,R)
      ↓ 同帧多雷达全局观测集合
CV Kalman: 预测 → 卡方门限 → 最近邻+同目标融合 → Joseph协方差更新
      ↓ 估计状态 [X,Y,VX,VY] 与速度、位置不确定度
预测提前 lookahead=0.18s → 全局预测点 → gimbalBearing(云台中心) → 期望镜头方位
      ↓ 270°行程映射/限幅 + 180°/s限速 + PWM映射
A5 5A PAN_SET 二进制帧（角度cdeg + flags + TTL）→ 虚拟下位机解码 → ACK
      ↓ 可选(默认关闭)
SerialTransport → 真实COM口115200 8N1逐帧发送同一PAN_SET，结束STOP
```

**注意**：仿真不是把真值直接传给滤波器；`track.simulate` 为每一帧真实调用 `ld2450.encodeReportFrame`，再调用 `StreamParser.push` 解码，局部读数经 `protocolToLocal/localToGlobal` 后进入跟踪器。每个有效舵机命令真实调用 `gimbal.buildPanFrame`，经 `gimbal.decodePanCommand/ACK` 和 `gimbal.VirtualServo` 回环。

**v3可选物理发送**：GUI跟踪页默认 `物理串口发送` 未勾选，不打开COM；勾选并填写有效COM后，`SerialTransport`用基础`serialport`以115200 8N1写出与虚拟回环相同的命令帧；回放每帧实时写、结束写STOP；打开/发送失败自动回退仅虚拟。`SerialTransport`的Loopback模式不访问硬件，用自动测试验证字节发送/计数/关闭拒发。真实硬件链路尚未在本机实测。

## 2. 雷达观测模拟

- **v4默认放大随机路径**：每次在可调矩形包络内随机生成 `X=cx+Ax sin(wx t+phx)`、`Y=cy+Ay sin(wy t+phy)`。默认 `pathEnvelopeX_mm=[-2800,2800]`、`pathEnvelopeY_mm=[600,4500]`（宽5600×高3900，约v3小轨迹的1.9倍宽/1.5倍高）；`cx=mean(ex)±0.05*hx`、`cy=mean(ey)±0.05*hy`；`Ax=hx*(0.65..0.94)`、`Ay=hy*(0.55..0.92)`；`wx=(0.35..0.65)*pathSpeedScale`、`wy=(0.24..0.48)*pathSpeedScale`，默认 `pathSpeedScale=0.70`，相位±π。全程保持在包络内（包络在ROI内），解析速度。实际 `pathSeed`/`pathConfig`（含`center_mm/ampX_mm/ampY_mm/omegaX_rad_s/omegaY_rad_s/envelopeX_mm/envelopeY_mm/speedScale`）保存在结果中；`pathSeed`为空自动取(并避免连续重复)，给定标量可复现。连续两次默认仿真路径/真值/pathSeed不同（测试验证）。
- **轨迹参数调节**：GUI第5个“轨迹”页可调包络中心X/Y、X半宽、Y半高、速度倍率(0.20..2.00)、固定seed(0自动)；前5项支持滑块+数值域，中心变化自动限制半宽/半高不超过ROI；摘要实时显示包络宽度高度、随机幅值、抖动、ω范围与理论最大范围；“应用参数并运行仿真”或直接回“跟踪”页运行都会自动应用当前参数；恢复默认按钮还原v4默认。也可在代码中设置 `cfg.pathEnvelopeX/Y_mm`、`cfg.pathAmpFractionX/Y`、`cfg.pathCenterJitterFraction`、`cfg.pathSpeedScale`（中心抖动+最大幅值比例之和须≤1，包络需在ROI内，否则 `randomPath` 报错）。
- 固定回归路径（仅`randomizePath=false`或旧测试）：`X=1500sin(0.50t)`、`Y=3000+1000sin(0.33t+0.40)` mm，解析速度最大约800mm/s。
- 仿真步长 `dt=0.1 s`（10 Hz，共24 s=241帧）；测量噪声使用实际runSeed（随机模式=pathSeed；固定模式=cfg.seed42）。
- 每部雷达在目标落入其真实环形扇区时，根据全局真值求局部坐标，叠加 `σ=35 mm` 的每轴高斯测量噪声（固定seed），四舍五入为整数 mm 后按官方符号位编码；
- 径向速度：由真值速度与雷达到目标视线单位向量点积得到，正值远离；换算 cm/s、round 后编码；
- 遮挡丢帧窗口：`[7.4,7.9]s`、`[15.2,15.6]s`、`[20.3,20.9]s`，期间两雷达均输出“三槽全零”的合法官方帧；用于验证 Kalman 预测滑行，而不是靠假造坐标蒙混；
- 每次仿真保存 `rawFrame1/2`（241×30字节）、解析槽数、检测掩码，可用于串口日志回归/回放。

## 3. 恒速 Kalman 滤波（CV-KF）

状态向量（全局、mm、mm/s）：

```text
x = [X; Y; VX; VY]
F = [1 0 dt 0; 0 1 0 dt; 0 0 1 0; 0 0 0 1]
Q = σa² [dt⁴/4 0 dt³/2 0; 0 dt⁴/4 0 dt³/2; dt³/2 0 dt² 0; 0 dt³/2 0 dt²]
H = [1 0 0 0; 0 1 0 0]；R = σm² I₂
```

默认参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `dt_s` | 0.1 | 10 Hz |
| `duration_s` | 24 | 241帧 |
| `seed` | 42 | 确定性噪声/回归 |
| `processAccelStd_mm_s2` | 300 | 过程加速度假设（调节机动/平滑折中） |
| `measurementStd_mm` | 55 | 滤波器假设的每轴量测噪声（≠模拟噪声35，保留模型误差） |
| `gateChi2` | 13.816 | 2自由度99.9%卡方门限 |
| `fusionRadius_mm` | 350 | 同帧两个雷达观测判同一目标的距离阈值 |
| `initVelocityStd_mm_s` | 900 | 起始速度方差大，让前几帧观测迅速学习速度 |
| `initFocus_mm` | [0;3000] | 航迹起始时选最靠近该点的观测（多目标/野值引导） |
| `maxMissedFrames` | 10 | 连续10帧（1s）无有效观测撤销航迹 |
| `radarNoiseStd_mm` | 35 | 模拟雷达局部每轴噪声，非滤波先验 |
| `dropoutWindows_s` | 见上 | 遮挡段 |

### 3.1 航迹起始

未建立航迹且当前有观测：选距 `initFocus_mm` 最近的观测，将同帧距其≤`fusionRadius_mm`的观测等权平均为 `zF`；初始化 `x=[zF;0;0]`，协方差 `P=blkdiag(R/m, σv0² I₂)`。后续预测-更新会自动建立速度估计（不需要额外有限差分暴冲）。

### 3.2 门限、关联与双雷达融合

对每个全局观测 `z`：

```text
x⁻=F x；P⁻=F P F' + Q
d = z - H x⁻；S = H P⁻ H' + R；d² = d' S⁻¹ d
只保留 d² ≤ gateChi2 的观测
```

- 在通过门限的观测中取 `d²` 最小者为该帧主观测；
- 再把所有通过门限、且与主观测欧氏距离≤`fusionRadius_mm` 的观测合并为 `zF=mean(z_i)`；`m`个观测时 `R_eff=R/m`；
- 更新：`K=P⁻H'/(H P⁻ H'+R_eff)`，`x=x⁻+K(zF-Hx⁻)`；协方差用 **Joseph形式** `P=(I-KH)P⁻(I-KH)'+K R_eff K'` 并对称化；
- 默认轨迹中有时双雷达同时命中（`usedMeasurements=2`）也有仅单雷达命中；两种都进入同一全局航迹。

这种融合是**同帧关联后等权融合**，不是把两雷达当成独立航迹；同目标的两组坐标在全局只差噪声/量化，先关联不会重复计数。

### 3.3 无观测/离群/丢失与重捕

- 无观测或全部被卡方门限拒绝：只做时间预测 `x←x⁻, P←P⁻`，`missedFrames++`，状态 `coasting`；继续用预测位置控制（预测滑行），避免短遮挡时云台停摆；
- `missedFrames > maxMissedFrames=10`：撤销航迹 `initialized=false`，状态 `lost`，不驱动云台；
- 下一有效观测到来时重新起始（重捕），不需要外部复位；
- 单帧6000 mm跳变在测试中被门限拒绝且不更新 `updates`，随后1s无观测进入lost，下一有效观测成功重捕。

## 4. 预测与 270° 水平（Y平面）云台

预测速度积分（CV解析外推）：

```text
p_pred(t+Δ) = [X + VX·Δ; Y + VY·Δ],  Δ=0.18s
bearing_req = atan2d(p_pred,X - Xcam, p_pred,Y - Ycam)      % 0=+Y，右正左负
```

云台默认 `/gimbal/defaultConfig.m`：270°舵机行程0..270°、中位135°对应正前、方位范围[-135°,+135°]、默认方向+1（行程增加→向右）、PWM500..2500µs、最大角速率180°/s、初始中位135°、TTL350ms。控制步（[controllerStep.m](../+gimbal/controllerStep.m)）：

1. `bearing_req` 限幅到[-135,+135]°，超出置 `saturated=true`（舵机几何上看不到身后，不能把它当真实跟踪）；
2. `target_travel=clamp(135 + direction*bearing_limited, 0,270)`；
3. 每步行程增量限制为 `±maxRate*dt`（默认每0.1s最多18°），置 `rateLimited`；
4. `pwm_us≈round(500+travel/270*(2500-500))`；
5. 若航迹未建立/丢失：`valid=false`、保持上一行程且不下发新PWM；无目标步不增加命令序号；
6. 有效命令生成 `PAN_SET`帧（角度量化到0.01°、flags使能、TTL）并做CRC/ACK回环；轨迹结束仿真生成`STOP`帧并校验ACK。

> 舵机PWM端点/中位只是常见270°舵机标称，**必须按实物标定**。本工具不控制俯仰轴；不实现云台PID、电流/速度环。v3提供可选物理发送 `gimbal.SerialTransport`（`serialport`写COM / Loopback测试），GUI默认关闭；`VirtualServo`只模拟协议/行程/ACK，不模拟真实PWM定时和TTL看门狗；下位机实现要求见 [03_serial_protocol.md](03_serial_protocol.md)。

## 5. 闭环仿真结果

### 5.1 固定回归路径（初始布局 R1=-150,0,-45°；R2=150,0,+45°；44×15mm；`randomizePath=false`）

| 指标 | 数值 |
|---|---:|
| 帧数 / 时长 | 241 / 24.0 s |
| R1 检测率 / R2 检测率 / 任一检测 | 58.92% / 62.24% / **93.78%** |
| 航迹可用率（tracking+coasting） | 100%（遮挡期预测滑行，不丢航迹） |
| 平均位置误差 / RMS / P95 / 最大 | 47.75 / **55.69** / 88.58 / 216.97 mm |
| 平均速度误差 | 158.19 mm/s |
| 提前0.18s预测误差 平均 / RMS | 78.60 / **89.00 mm** |
| 舵机行程范围 / PWM范围 | 102.11..170.99° / 1256..1767 µs |
| PAN_SET命令 / ACK成功 / STOP ACK | 241 / **241/241** / OK |
| 饱和帧 / 限速帧 | 0 / 0 |

### 5.2 推荐v3布局 + v4默认放大随机路径演示（seed=20261218；见 [recommended_layout.json](../recommended_layout.json)）

推荐v3布局 R1=(-212.5,6.25,+31.25°)、R2=(212.5,6.25,-31.25°)，v4默认包络/速度倍率0.70、随机路径 seed=20261218：R1检测率91.70%、R2 64.73%、任一93.78%、双雷达同时62.66%；位置误差均值37.56mm、RMS **45.56mm**、P9581.44mm、最大205.15mm；速度误差均值121.70mm/s；0.18s预测误差均值61.09mm、RMS72.26mm；舵机行程101.88–203.30°、PWM1255–2006µs；241/241 ACK成功、STOP成功、无饱和、限速1帧。GUI默认每次自动随机不同路径，因此不同次运行的点位/误差/舵机行程会变化，实际seed显示在界面/结果/CSV；`scripts/build_deliverables`固定演示seed以稳定交付指标。详见 `output/tracking_demo.json`。

这些是**在本仿真假设/轨迹分布/噪声模型下的数值**，用于算法闭环验证，不是对真实人体运动的精度承诺。v4默认放大包络下抽样推荐v3布局12个固定seed：任一检测率均93.78%、双雷达同时至少约41.5%、位置RMS约39–66mm、预测RMS约60–109mm、全部241/241 ACK、无饱和、限速≤3帧；初始布局随机测试RMS约40–69mm（测试阈值<150mm）。大范围随机轨迹比v3小轨迹穿越更多单雷达区/遮挡边界，位置/预测RMS高于v3演示但仍满足阈值；速度倍率0.70是范围与可跟踪性的默认折衷，可在轨迹页调。权重/布局/噪声/轨迹/舵机参数改变后应重新评估。

## 6. 扩展建议

- 多目标：为每个目标建立独立Kalman航迹，使用全局最近邻/匈牙利分配（base MATLAB可自行实现）并处理航迹起始/终止、雷达槽 ID 轮换；
- 机动增强：加入交互多模型（CV+CA/转弯模型）或自适应过程噪声；
- 量测模型：把 LD2450 的径向速度显式加入观测向量（`Hv`含单位视线向量）、加入实际距离门/RCS/虚警概率；
- 云台：加入舵机PID/速度前馈、PWM标定、真实串口ACK解析/重传、看门狗、限位/电流保护、俯仰轴；v3已有可选`serialport`发送与Loopback测试，但未做硬件在环；
- 验证：硬件在环（HIL）用真实雷达原始帧和真实舵机反馈；本仓库当前未做真实硬件测试。
