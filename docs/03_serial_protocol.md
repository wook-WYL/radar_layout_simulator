# 串口通讯协议与下位机开发说明（v4.2）

本文件面向两类串口链路，**不要把两者的波特率、帧格式混在一起**：

| 链路 | 方向 | 串口参数 | 帧格式 | 校验 |
|---|---|---|---|---|
| HLK-LD2450 雷达 → 上位机/MCU | 雷达上报目标 | **256000 baud，8N1**（官方默认） | 30 字节：`AA FF 03 00` + 3×8B 目标槽 + `55 CC`；10 Hz | **无 CRC/checksum** |
| 上位机（MATLAB） ↔ 下位机（ESP32 等）云台控制 | 双向控制/应答 | **115200 baud，8N1**（建议，可在两侧同时改） | `A5 5A` + 二进制头 + 载荷 + CRC16 | **CRC-16/CCITT-FALSE**，小端 |

> 官方依据：海凌科《HLK-LD2450 运动目标探测跟踪模组 串口通信协议》V1.03（2023-10-17），§2.3 雷达数据输出协议。官方原文 PDF 已存于 [docs/references/LD2450_serial_protocol_V1.03_official.pdf](references/LD2450_serial_protocol_V1.03_official.pdf)，也可从[官方产品页](https://hlktech.com/Goods-352.html)的资料下载区获取。本文所有雷达上报字节示例均来自该协议第 14 页；云台控制协议为本项目自定义 v1。

程序实现位置：

- 雷达官方二进制协议：[+ld2450](../+ld2450)（`encodeReportFrame`/`decodeReportFrame`/`StreamParser`/`encodeSigned`/`decodeSigned`）。
- 云台上下位机协议与舵机模型：[+gimbal](../+gimbal)。
- 跟踪/云台闭环仿真：[+track](../+track/simulate.m)。

---

## 1. HLK-LD2450 官方向上报协议（雷达 → 上位机）

### 1.1 接口与帧时序

- 供电 5 V、推荐电源能力 >200 mA；UART 逻辑 3.3 V TTL，模块 `Tx` 接上位机 RX（交叉），共地。
- 默认 **256000 baud，1 停止位，无奇偶校验**（8N1）。
- 典型上报 **10 帧/秒**（每 100 ms 一帧）。
- 每帧固定 **30 字节**；最多跟踪 **3 个运动目标**。
- **无 CRC/校验和**；完整性靠帧头、固定长度、帧尾和“全零槽代表缺失目标”的约定。嵌入式解析必须用状态机/环形缓冲区按帧头重同步。

### 1.2 帧结构

| 字节偏移（从 0 起） | 长度 | 字段 | 值/说明 |
|---:|---:|---|---|
| 0..3 | 4 | 帧头 Header | `AA FF 03 00` |
| 4..11 | 8 | 目标 1 槽 | 见下表 |
| 12..19 | 8 | 目标 2 槽 | 同上 |
| 20..27 | 8 | 目标 3 槽 | 同上 |
| 28..29 | 2 | 帧尾 Footer | `55 CC` |

单个 8 字节目标槽（小端）：

| 槽内偏移 | 长度 | 字段 | 类型/单位 | 说明 |
|---:|---:|---|---|---|
| 0..1 | 2 | X 坐标 | 有符号整数，**mm** | 雷达局部：面向正前方时**右侧为正**；最高位=1 为正、=0 为负（非补码） |
| 2..3 | 2 | Y 坐标 | 有符号整数，**mm** | 雷达局部：正前方为正；同一符号位编码 |
| 4..5 | 2 | 目标速度 | 有符号整数，**cm/s** | 同一符号位编码；正值表示远离雷达，负值表示接近雷达（径向速度，不是完整速度矢量） |
| 6..7 | 2 | 距离分辨率/距离门大小 | 无符号 `uint16`，**mm** | 小端；官方示例 0x0140=320 mm |

**目标槽缺失**：3 个槽中不存在的目标整槽 8 字节均为 `0x00`。解析时先判全零；全零槽不要当成 X=0/Y=0 的有效目标。0 的符号位编码为 `0x8000`（若目标存在），所以不会与缺失槽冲突。

### 1.3 非补码符号位编码（关键）

官方规定（V1.03 §2.3）：

```text
raw 为 16 位小端无符号值
若 raw >= 0x8000（最高位为1）：value = raw - 0x8000   % 正数或0
若 raw <  0x8000（最高位为0）：value = -raw           % 负数
```

| 十进制值 | raw 十六进制 | 线上小端字节（低字节先） |
|---:|---:|---|
| +0 | `8000` | `00 80` |
| +1 | `8001` | `01 80` |
| +1713 | `86B1` | `B1 86` |
| +32767 | `FFFF` | `FF FF` |
| -1 | `0001` | `01 00` |
| -782 | `030E` | `0E 03` |
| -32767 | `7FFF` | `FF 7F` |

**不要直接按普通 `int16` 补码解码**，否则符号和数值都会错。可用 [+ld2450/encodeSigned.m](../+ld2450/encodeSigned.m)/[decodeSigned.m](../+ld2450/decodeSigned.m) 对照。

### 1.4 官方示例逐字节解码

V1.03 文档第 14 页示例（一个目标，目标 2/3 全零）：

```text
AA FF 03 00  0E 03  B1 86  10 00  40 01
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
55 CC
```

| 字段 | 原始值 | 解码 |
|---|---:|---:|
| X | `0x030E` = 782（最高位0→负） | **-782 mm** |
| Y | `0x86B1` = 34481（最高位1→正，-32768） | **+1713 mm** |
| speed | `0x0010` = 16（最高位0→负） | **-16 cm/s**（接近） |
| distance resolution | `0x0140` | **320 mm** |
| 目标2、3槽 | 全零 | 不存在 |

MATLAB 复现（自动测试中逐字节重编码核对）：

```matlab
official = sscanf(['AA FF 03 00 0E 03 B1 86 10 00 40 01 ' ...
    '00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 55 CC'],'%2x').';
d = ld2450.decodeReportFrame(official);
% d.targets(1) = x=-782, y=1713, speed_cm_s=-16, distance_resolution_mm=320
```

### 1.5 上位机/下位机收到的雷达数据如何变成目标

1. 按上面的符号位规则把 X/Y 还原为整数 mm、速度 cm/s；
2. 视需要应用本项目 `P.protocol.xSign/ySign`（默认 +1/+1）适配左右镜像；
3. 以雷达局部系 x右/y前→全局 `P_global=O+R*P_local`（`O` 是封装前端面中心，v2 默认距封装中心 +22 mm）；
4. 进入跟踪/融合算法（见 [README §6](../README.md) 或 `docs/04_tracking_algorithm.md`）。

本工具 **v2 已实现真实字节级模拟**：`track.simulate` 每帧先由模拟雷达生成 30 字节原始帧，再经 `ld2450.StreamParser` 解析、局部→全局转换，才送入 Kalman 跟踪器；**没有**直接把真值坐标喂给跟踪器。

### 1.6 流式解析器行为（[+ld2450/StreamParser.m](../+ld2450/StreamParser.m)）

- `parser.push(chunkBytes)` 支持任意分片、一个 chunk 多帧、前后夹杂垃圾字节；
- 搜索 4 字节帧头；不足 30 字节时保留；帧尾不是 `55 CC` 时丢 1 字节重同步并累计 `InvalidFrames`/`Resyncs`；
- chunk 末尾若是帧头前缀（最多 3 字节）则跨 chunk 保留；
- 完整帧才解码并返回，坏帧绝不进入目标列表；
- 提供 `FramesDecoded`、`BytesDiscarded`、`InvalidFrames`、`Resyncs`、`BufferedBytes` 计数，测试覆盖上述所有情况。官方帧无 CRC，所以“帧头/帧尾正确但载荷位翻转”无法由雷达协议本身发现；这是官方协议的边界。

---

## 2. 上位机 ↔ 下位机云台控制协议（自定义 v1）

用途：上位机（MATLAB 仿真/后续 PC 程序）向云台 MCU 发送 270° 水平（Y 平面/方位）舵机目标，MCU 驱动舵机并回 ACK。当前**不控制俯仰舵机**，也不包含云台速度环/IMU 反馈；这些可在后续版本扩展。

### 2.1 物理层/串口参数建议

| 项目 | 建议值 | 说明 |
|---|---|---|
| UART | **115200 baud，8N1** | 与雷达 256000 独立；若改速率两侧同时改 |
| 逻辑电平 | 3.3 V TTL | 与 ESP32 UART 电平一致；与舵机 5–6 V 大电流供电分开 |
| 接线 | 上位机 TX→MCU RX，MCU TX→上位机 RX，共地 | 舵机电源需独立足够电流（建议≥1 A 留裕量） |
| 字节序 | 所有多字节整数 **小端** | SEQ/LEN/crc16/角度均低字节先 |
| 帧速率 | 建议 10–50 Hz；本仿真每 100 ms 雷达帧发一条 | 每帧带 seq；STOP 可随时插队 |

> 舵机 PWM 引脚不能由 UART 直接驱动；MCU 读取命令后由硬件定时器输出 PWM。不要把 5 V 舵机电源接到 3.3 V IO。

### 2.2 通用帧格式

```text
偏移(0起)  字节数   字段
0          2        SOF = A5 5A
2          1        VER = 01
3          1        TYPE
4          2        SEQ  (uint16 little-endian)
6          2        LEN  (uint16 little-endian, 0..64；仅载荷长度)
8          LEN      PAYLOAD
8+LEN      2        CRC16 (uint16 little-endian)
```

- 整帧长度 = **10 + LEN** 字节。
- 支持的 `(TYPE, LEN)` 固定组合：`0x01→6`、`0x02→0`、`0x81→4`；其他按“不支持类型/长度”回 ACK 状态 2（或直接丢弃并计数）。
- **CRC 计算范围：从 VER（偏移2）到 PAYLOAD 最后一个字节（偏移 7+LEN）**，即不包含 SOF、不包含 CRC 自身。
- CRC 算法：**CRC-16/CCITT-FALSE**，多项式 `0x1021`，初值 `0xFFFF`，输入/输出不反射，无最终异或。标准校验：ASCII `"123456789"` → `0x29B1`。CRC 在线上按小端低字节先发送。实现见 [+gimbal/crc16ccitt.m](../+gimbal/crc16ccitt.m)。

C 参考实现：

```c
static uint16_t crc16_ccitt_false(const uint8_t *p, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (uint8_t i = 0; i < 8; ++i)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
/* 发送: put_le16(crc16_ccitt_false(buf + 2, 6 + LEN)); */
```

### 2.3 消息类型

| TYPE | 名称 | 方向 | LEN | 说明 |
|---:|---|---|---:|---|
| `0x01` | `PAN_SET` | 上位机→MCU | 6 | 设置水平舵机行程目标、使能、TTL 看门狗 |
| `0x02` | `STOP/DISABLE` | 上位机→MCU | 0 | 安全停用：立即关闭舵机 PWM 输出/释放扭矩（MCU 需保证机械安全） |
| `0x81` | `ACK` | MCU→上位机 | 4 | 对收到的命令确认/回显实际应用角度 |

#### PAN_SET（0x01）载荷 6 字节

| 载荷偏移 | 长度 | 字段 | 范围/单位 | 说明 |
|---:|---:|---|---|---|
| 0..1 | 2 | `servo_travel_cdeg` | `uint16`，0..27000 | 舵机行程 ×100；0=0.00°、13500=135.00°中位、27000=270.00° |
| 2 | 1 | `flags` | bit0=enable；bit1..7 保留=0 | bit0=1：使能并驱动到目标；0：仅更新目标但关闭输出 |
| 3..4 | 2 | `ttl_ms` | `uint16`，ms | 建议300–500；超过 TTL 无新有效 PAN_SET 时下位机进入看门狗回中/失效保护 |
| 5 | 1 | `reserved` | 必须0 | 后续扩展留用；接收方应校验为0 |

- 上位机已经做 **270° 行程限幅、[-135°,+135°]方位限幅、180°/s 软件限速**（默认）。MCU 仍须独立做行程 `0..27000` 检查和物理限位/电流保护，不能信任上位机。
- `SEQ` 由上位机每条有效 PAN_SET 自增（0..65535 回绕）；同一 `SEQ` 的 ACK 回显同序号；MCU 可按需检测丢帧/重复帧。
- 上位机只在已有跟踪目标/预测位置时发送 PAN_SET；目标丢失超过 maxMissed 后不再发送。此时 MCU 在 TTL（默认350 ms）到期后应执行失效保护：以不超过设定速度回到中位 135°（或按整机安全定义断电保持），并置内部 link_lost 状态。

#### STOP/DISABLE（0x02）载荷 0 字节

- MCU 收到合法 STOP：停止接受运动目标指令，关闭舵机 PWM/释放（由整机安全策略决定），回 ACK；不要自动重新使能，须下一条 `flags.bit0=1` 的 PAN_SET 重新使能。
- 关闭仿真程序时上位机应发送 STOP（仿真 `track.simulate` 在末尾生成并回环校验 STOP/ACK）。

#### ACK（0x81）载荷 4 字节

| 载荷偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 1 | `acked_type` | 被确认命令的 TYPE（0x01/0x02） |
| 1 | 1 | `status` | 0=OK；1=CRC错误；2=不支持类型/长度；3=角度/参数越界；4=未就绪/内部错误 |
| 2..3 | 2 | `applied_angle_cdeg` | MCU 实际接受/保持的舵机行程×100（`uint16`） |

上位机验证 ACK：包头/版本/长度、CRC、`SEQ` 与刚刚发送相同、`acked_type` 匹配、`status==0`、回显角度与发送角度在量化误差（0.01°）内。默认仿真中241条PAN_SET全部ACK成功，STOP ACK成功。

### 2.4 帧示例（已由 MATLAB 实际构造并校验）

#### 示例 A：PAN_SET，seq=1，舵机行程 180.00°，enable=1，TTL=350 ms

```text
A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C
```

| 字节号（1起） | 值 | 含义 |
|---:|---|---|
| 1–2 | `A5 5A` | SOF |
| 3 | `01` | VER=1 |
| 4 | `01` | TYPE=PAN_SET |
| 5–6 | `01 00` | SEQ=1（LE） |
| 7–8 | `06 00` | LEN=6（LE） |
| 9–10 | `50 46` | `0x4650`=18000 → 180.00° |
| 11 | `01` | flags：enable |
| 12–13 | `5E 01` | `0x015E`=350 ms TTL |
| 14 | `00` | reserved |
| 15–16 | `78 1C` | CRC16=`0x1C78`，小端 |

MATLAB 复现：

```matlab
f = gimbal.buildPanFrame(18000, 350, true, 1);
% gimbal.hexString(f) == 'A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C'
cmd = gimbal.decodePanCommand(f);
% seq=1, servoTravel_deg=180.00, enable=true, ttl_ms=350
```

#### 示例 B：ACK，seq=1，确认 PAN_SET，status=0，applied=180.00°

```text
A5 5A 01 81 01 00 04 00 01 00 50 46 96 CB
```

#### 示例 C：STOP，seq=2

```text
A5 5A 01 02 02 00 00 00 5B E2
```

（长度10字节，LEN=0，CRC=`0xE25B` 小端 `5B E2`。）

#### 示例 D：跟踪仿真首条实际命令（v3推荐布局/随机演示seed20261218）

```text
A5 5A 01 01 00 00 06 00 68 2E 01 5E 01 00 02 4A
```

SEQ=0，angle=`0x2E68`=11880→118.80°，flags=1，TTL=350 ms。GUI每次默认随机路径的帧首角度会随随机初始目标位置变化；`scripts/build_deliverables`固定演示seed。完整逐帧 TX/RX hex 见 `output/tracking_serial_commands.hex.txt`（由 `scripts/build_deliverables.m` / GUI “导出日志”生成）。

### 2.5 270° 水平舵机映射

默认配置（[+gimbal/defaultConfig.m](../+gimbal/defaultConfig.m)，必须按实物标定）：

| 参数 | 默认 | 含义 |
|---|---:|---|
| `servoTravel_deg` | 270° | 舵机总行程 |
| `centerTravel_deg` | 135° | 中位，对应镜头方位 bearing=0°（全局+Y） |
| `bearingRange_deg` | [-135°,+135°] | 满行程可覆盖的水平方位范围 |
| `direction` | +1 | 行程增大 ↔ 镜头方位向右（+bearing）增大 |
| `pwmMin_us` / `pwmMax_us` | 500 / 2500 us | 0° / 270° 端点 PWM 常见标称 |
| `maxRate_deg_s` | 180°/s | 软件限速；10 Hz下每帧最多变化18° |
| `initialTravel_deg` | 135° | 启动中位 |
| `lookahead_s` | 0.18 s | 跟踪预测提前量（送到映射前的瞄准方位） |
| `ttl_ms` | 350 ms | PAN_SET看门狗 |

公式：

```text
bearing_limited = clamp(bearing, -135°, +135°)        % 超出饱和，无法看身后
target_travel   = clamp(135° + direction*bearing_limited, 0°, 270°)
servo_step      = clamp(target_travel - previous_travel, -180°/s*dt, +180°/s*dt)
pwm_us          = 500 + travel/270 * (2500-500)        % 500..2500us，常见但须实测
```

| 目标方位 | 舵机行程 | 理论PWM（默认） |
|---:|---:|---:|
| -135°（最左） | 0° | 500 µs |
| -90° | 45° | 833.3 µs |
| 0°（正前/中位） | 135° | 1500 µs |
| +45° | 180° | 1833.3 µs |
| +135°（最右） | 270° | 2500 µs |
| +170°（不可达） | 270°（saturated） | 2500 µs |

**标定建议**：先拆下负载/限流供电，分别输出0°/135°/270°理论脉宽，以实际舵机不抖动/不顶限位为准测量 `pwmMin_us/pwmMax_us/centerTravel/direction`；把实测值写回配置。±135°是相对正前方的满行程几何上限；实际结构如有遮挡/线缆限位，应进一步缩小 `bearingRange_deg`/机械限位。MCU 侧还要独立限制脉宽范围和上电软启动。

### 2.6 下位机（ESP32 等）实现清单/伪代码

1. 初始化 UART：115200 8N1，开接收中断/DMA 环形缓冲；初始化定时器 PWM 到中位（或先关闭输出由安全策略决定）；
2. 接收侧用滚动缓冲寻找 `A5 5A`；检查 VER==1、TYPE/LEN 合法、总长==10+LEN、CRC16 正确；
3. 解析 SET_PAN：验证 `servo_travel_cdeg<=27000` 和 `reserved==0`；记录目标行程、enable、TTL、seq；回 ACK(seq,ackedType=1,status=0,applied=当前行程)；计算新目标后由舵机控制任务逐步跟随；
4. 解析 STOP：立即关闭 PWM/使能并回 ACK(seq,0x02,0,当前行程)；
5. 校验失败：CRC错误回 ACK status=1（若帧长/头可确定）；未知类型/长度 status=2；角度越界 status=3；不要执行非法负载；
6. 控制循环（建议≥50Hz）：按 `maxRate_deg_s` 限速逼近目标行程（PWM由标定端点换算）；如 TTL 到期且无新有效 SET_PAN，进入失效保护：降速回中位135°并标记 link lost；有新的有效 SET_PAN 再恢复；
7. 仅在状态变化/每帧按需回 ACK；维护丢帧/CRC错误/看门狗回中计数；STOP 后必须等下一次显式 enable；
8. 舵机供电独立（5–6V、足够电流、去耦），雷达 256000 UART 与云台 115200 UART 分开；共地；3.3V逻辑与5V舵机电源不要接错。

解析/ACK 伪代码：

```c
while (uart_bytes_available()) {
    ring_push(uart_read_byte());
    while (ring_find_sof_0xA5_0x5A()) {
        if (ring_size() < 8) break;
        uint8_t ver=ring_peek(2), type=ring_peek(3);
        uint16_t seq=ring_le16(4), len=ring_le16(6);
        if (ver != 1 || len > 64 || ring_size() < 10+len) { drop_one_byte(); continue; }
        uint8_t frame[128]; ring_copy(frame, 10+len);
        uint16_t crc_frame=le16(frame+8+len);
        if (crc_frame != crc16_ccitt_false(frame+2, 6+len)) {
            if (is_known_type_len(type,len)) send_ack(seq,type,1,current_angle_cdeg());
            ring_consume(10+len); continue;
        }
        if (type==0x01 && len==6) {
            uint16_t angle=le16(frame+8); uint8_t flags=frame[10];
            uint16_t ttl=le16(frame+11);
            if (angle>27000 || frame[13]!=0) send_ack(seq,type,3,current_angle_cdeg());
            else { servo_set_target(angle, flags&1, ttl); send_ack(seq,type,0,angle); }
        } else if (type==0x02 && len==0) {
            servo_disable(); send_ack(seq,type,0,current_angle_cdeg());
        } else { send_ack(seq,type,2,current_angle_cdeg()); }
        ring_consume(10+len);
    }
}
```

> 伪代码中的环形缓冲/CRC/舵机任务需由下位机开发实现；本仓库只提供协议定义、MATLAB 编解码/回环仿真与验证向量，**目前没有烧录到真实 ESP32 或驱动真实舵机**。`gimbal.VirtualServo` 只模拟解码命令/更新行程/回 ACK，不模拟 PWM 定时、电流、限位、TTL 真实时间；TTL 回中/标定/PWM物理输出是下位机必做项。

### 2.7 v3：可选物理串口实时发送（`gimbal.SerialTransport`）

GUI 跟踪页新增串口发送控制：`物理串口发送`复选框（默认未选中）、COM口输入框（默认COM3）、`检测端口`按钮、状态标签（默认“仅虚拟（默认）”）。实现见 [+gimbal/SerialTransport.m](../+gimbal/SerialTransport.m) 与 `radar_layout_simulator.m` 的 `runTrackingSimulation/sendTrackingFrameToSerial/closeTrackingSerial`。

- **默认/无硬件模式**：复选框未选时不创建/不打开任何串口对象，也不调用`serialport`；完整执行虚拟协议/ACK闭环和回放。没有硬件时保持默认即可。
- **启用物理发送**：勾选并填有效COM → 点击“运行跟踪仿真”。MATLAB用基础`serialport(port,115200,'DataBits',8,'StopBits',1,'Parity','none','FlowControl','none','Timeout',0.05)`打开；如果失败/端口不存在，状态栏/页脚提示并自动取消勾选、回退仅虚拟仿真，不中断仿真与主图回放。
- **实时发送时机**：仿真结果生成后从第1帧开始回放；首帧和每个回放tick把当前帧对应的那一条16字节`PAN_SET`（同一`SEQ/角度/flags/TTL/CRC`）`write`到串口。暂停期间不再发新帧（最后有效命令仍由下位机TTL看门狗管理）；继续时重发当前帧；回放到达最后帧后，自动发送10字节`STOP`并停止回放，按钮变“重新播放”，避免旧`SEQ`循环。再次继续/重新播放会重新发送PAN_SET恢复使能。
- **清理**：关闭窗口、恢复初始、切换布局/重新运行仿真时若串口打开，会先发送`STOP`（若已有仿真结果）再关闭COM并释放对象；发送失败同样关闭并回退虚拟。
- **读取**：`SerialTransport.send` 每次发送后尽力非阻塞读取 `NumBytesAvailable` 字节并累计 `RxBytesReceived`，防止下位机ACK字节堆积；当前不解析真实ACK/不自动重传，ACK语义仍由虚拟回环在仿真结果中验证。需要完整闭环的正式固件应解析ACK（按§2.6）并重发未确认命令。
- **无硬件自动测试**：`SerialTransport('LOOPBACK',115200,true)` 设置`Loopback=true`不访问系统COM；`open/send/close` 将帧原样存入`LoopbackFrames`并统计`FramesSent/BytesSent/LastSeq`。自动测试验证发送PAN_SET/STOP原始字节、计数、关闭后发送必须抛`gimbal:PortNotOpen`；GUI测试验证默认串口关闭、无效`COM999`自动回退且仍得到随机路径闭环结果。
- **未实测边界**：本机没有连接真实下位机/舵机，`serialport`真实物理发送路径未做硬件在环；上电/供电/共地/3.3V TTL/舵机独立电源等按§2.1/§2.6执行，实测后需确认COM、ACK、TTL。
- **v4.2 防锁死安全打开**：真实`serialport`构造后立即`setDTR(port,false)`→`setRTS(port,false)`（必须先DTR后RTS，参考IMU调试器案例DTR→NRST/RTS→BOOT0），然后`flush`→`pause(1.5s)`→`flush`，之后才允许首帧；不设置Terminator。`SerialTransport`属性`ReleaseDTR/ReleaseRTS/BootDelay_s/DTRReleased/RTSReleased/HandshakeWarning/OpenTrace`及方法`getOpenSequence`记录/诊断；GUI跟踪页“释放DTR/释放RTS/启动等待s”默认true/true/1.5。Loopback不触碰硬件。详见 [07_serial_dtr_rts_safe_open.md](07_serial_dtr_rts_safe_open.md)。

### 2.8 v4.1：串口检测不再盲取第一个COM（实际COM11修复）

v4的`refreshSerialPorts`只取`serialportlist('available')`的`ports{1}`；当系统为`COM1/COM2=ELTIMA虚拟串口`、实际设备为`COM11`时误选COM1。v4.1改为`gimbal.listSerialPorts` + `gimbal.rankSerialPorts`：合并available/all、Windows `SERIALCOMM`注册表与`Get-PnpDevice -Class Ports`信息，识别USB-SERIAL(CH340/CP210/FTDI等)并优先，ELTIMA/VSBC/Virtual等虚拟口降权；PnP缺少名称但可用的实际口（如COM11）也优先于已知虚拟口；同分按COM数字降序。点击“检测端口”后自动填入排序第一（典型环境为**COM11**），状态显示“已选 COMxx”，页脚列全部候选，tooltip列各候选分数/分类/依据；不会自动勾选“物理串口发送”或打开串口。完整规则、典型分数、API与边界见 [06_serial_port_detection.md](06_serial_port_detection.md)。

---

## 3. 验收与测试

自动测试 `addpath('tests'); run_all_tests;` 中相关组：

| 组 | 断言 | 验证内容 |
|---|---:|---|
| LD2450官方串口帧编解码与流式解析 | 23 | 官方示例逐字节、符号位真值表、三目标/缺失槽/范围错误、分片/多帧/垃圾/坏帧尾重同步 |
| 270°云台映射、CRC与上下位机帧协议 | 34 | CRC标准向量、方位↔行程↔PWM、限幅/限速/无目标保持、SET/ACK/STOP固定向量、坏CRC/长度/角度拒绝、VirtualServo回环、SerialTransport回环发送/关闭拒发、v4.1 COM11/USB优先于ELTIMA虚拟口/自然数排序、v4.2 DTR→RTS→flush→等待→flush/default1.5s/可选关闭/非法等待 |
| 目标跟踪/预测与串口闭环仿真 | 32 | 原始30B帧→流式解析→全局→Kalman/门限/融合→预测→270°舵机→PAN_SET→ACK/STOP；遮挡滑行/离群/丢失重捕；v4放大可调随机包络与seed复现 |

完整报告见 [test_report.md](test_report.md)、[output/test_report.json](../output/test_report.json)。仿真指标摘要见 [output/tracking_demo.json](../output/tracking_demo.json)，逐帧日志见 `output/tracking_serial_log.csv` 与 `output/tracking_serial_commands.hex.txt`。

## 4. 版本与已知边界

- v1：仅几何/坐标/覆盖/GUI；采用 400×15 初始假设。
- **v2**：按用户确认切换官方裸模块 **44×15 mm**；新增内聚/外展双对称族优化与板边装配余量偏好；新增官方 LD2450 字节级模拟、Kalman 跟踪/预测/双雷达融合、270° Y平面舵机控制与 CRC/ACK 协议；修复关闭回调参数签名/退出键无法退出的问题。
- **v3**：默认每次随机生成优先走廊内路径并记录seed；左侧覆盖大图实时叠加真值/估计/预测点位；增加可选`SerialTransport`真实COM发送（默认关闭、失败自动回退、Loopback自动测试）；ROI大小联合优化为8000×5000mm(40m²)并重新优化布局。
- **v4**：放大默认随机轨迹到X[-2800,2800]×Y[600,4500]mm、默认速度倍率0.70；新增“轨迹”页可调中心/半宽/半高/速度/固定seed并实时预览。
- **v4.1**：修复物理串口检测盲取第一个COM的问题；合并serialportlist/Windows SERIALCOMM/PnP并按USB实际口优先、虚拟口降权排序，实际COM11可优先于COM1/COM2虚拟口。
- **v4.2**：真实串口打开后按DTR→RTS顺序释放、flush、等待1.5s、再flush后才发送，防止DTR/RTS自动复位/BOOT锁死；GUI新增握手选项/启动等待及警告反馈。
- 尚未实现：真实 ESP32 固件、真实 UART 驱动/串口硬件回环、俯仰轴、舵机电流/速度闭环、IMU、相机、完整多目标跟踪器；当前单主目标跟踪器最多使用同帧多个雷达对同一目标的观测，不建立多条并行航迹。TTL/限位/标定需实物验证。
