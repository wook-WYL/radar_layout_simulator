# v4.2 物理串口防锁死优化：DTR/RTS 安全打开顺序

参考案例：[CASE_2026-11-15_MATLAB_IMU_DEBUGGER.md](../../../STM32/CUP_1_CMAKE/Docs/Troubleshooting/CASE_2026-11-15_MATLAB_IMU_DEBUGGER.md)（原路径`D:\ZILIAO\STM32\CUP_1_CMAKE\Docs\Troubleshooting\CASE_2026-11-15_MATLAB_IMU_DEBUGGER.md`）与修复后的串口连接代码 `D:\ZILIAO\MATELAB\MPU6050_IMU_Debugger_v2.m` 的 `connectDevice`/勾选项。实现：[+gimbal/SerialTransport.m](../+gimbal/SerialTransport.m)、GUI `openTrackingSerialIfRequested` 与跟踪页握手控件。

## 1. 案例要点（为什么“一发数据就锁死”）

- MATLAB `serialport` 构造对象时即打开端口，并会把 **DTR/RTS 拉高**；普通VOFA+/串口助手可能不会动这两根线，所以它们正常。
- 参考板是 Type-C 板载 USB 串口，自动下载电路近似 **DTR→NRST（复位）、RTS→BOOT0（启动模式）**。参考记录的实测：DTR释放(false)、RTS释放(false)后板子重启一次运行；只释放一个/都不释放会卡在复位或BOOT，表现黑屏/无响应，像“固件死机”。
- 参考修复代码的顺序：`serialport(...)` → `setDTR(sp,false)` → `setRTS(sp,false)` → `flush(sp)` → `pause(1.5)` → `flush(sp)` → 之后才读/发；不设置Terminator（定长二进制协议）。参考文件头注释与case说默认只释放DTR，但实际代码`dtrCheck/rtsCheck`默认都为true并按DTR先RTS后执行；本实现依据**案例实测表和实际安全顺序**默认两者都释放。
- 注意：`serialport` 构造瞬间已经拉高，所以“打开”本身仍可能造成一次复位；我们能做的是立即按安全顺序释放并等待固件重启稳定，再发第一帧。无法在MATLAB基础`serialport`里完全避免构造瞬间的那一次拉高（需硬件去掉/隔离DTR/RTS或专用驱动）。

## 2. 原串口实现的问题（v4.1及以前）

`SerialTransport.open()`只调用：

```matlab
serialport(portName,115200,'DataBits',8,'StopBits',1, ...
    'Parity','none','FlowControl','none','Timeout',0.05)
obj.IsOpen = true;
```

没有释放DTR/RTS，也没有启动等待/flush。GUI打开后立刻回放并发送第一条16字节`PAN_SET`，因此现象就是“一开始给下位机发数据，下位机锁死”。v4.1的串口排序/COM11修复只解决选错口，不解决这条打开握手线。

## 3. v4.2实现

`gimbal.SerialTransport`新增/默认：

| 属性/选项 | 默认 | 说明 |
|---|---:|---|
| `ReleaseDTR` | true | 打开后先`setDTR(port,false)` |
| `ReleaseRTS` | true | 再`setRTS(port,false)`（必须在DTR之后） |
| `BootDelay_s` | 1.5 | 释放后等待固件启动/枚举稳定；可设0..10s |
| `DTRReleased/RTSReleased` | false | 实际调用成功标志 |
| `HandshakeWarning` | `''` | setDTR/setRTS失败的真实原因（不静默吞掉） |
| `OpenTrace` | cell | 实际执行的步骤/警告诊断 |
| `getOpenSequence()` | — | 返回预期顺序，供GUI/无硬件测试 |

真实 `open()` 的执行顺序：

```text
serialport(port,115200, 8N1, FlowControl none, Timeout .05)
  → setDTR(port,false)                    % 先释放NRST，不反序
  → setRTS(port,false)                    % 再让BOOT0归位
  → flush(port)                           % 清启动噪声
  → pause(BootDelay_s=1.5)                % 给固件启动/枚举
  → flush(port)                           % 清启动期间残留
  → IsOpen=true，才允许 send() 第一条帧
```

- 构造时的参数不包含Terminator；协议为定长二进制帧，不引入文本行终止符副作用。
- `setDTR/setRTS/flush`各步独立try/catch；如果释放失败，不会假装成功：`HandshakeWarning`记录原因、`OpenTrace`有失败条目，GUI状态变警告色、页脚/tooltip显示警告（发送时tooltip继续保留警告字样）。是否继续发送由用户决定；如仍锁死，应立即取消物理发送/断开并手动复位。
- 任一open异常（找不到COM、构造失败）仍走原有回退：自动取消勾选物理串口、继续仅虚拟仿真；不会阻断仿真结果。
- `Loopback=true`不访问系统串口、不调用DTR/RTS/flush/pause，不影响自动测试速度；`getOpenSequence`显示`loopback: no hardware open...`。
- `close()`保持先发STOP（若已有结果）再delete/释放串口。

## 4. GUI跟踪页新增“握手”一行

在“物理串口发送/COM口/检测端口”下面新增：

- `释放DTR`复选框，默认勾选；tooltip“打开串口后先setDTR(false)释放NRST；默认开”。
- `释放RTS`复选框，默认勾选；tooltip“DTR释放后setRTS(false)让BOOT0归位；默认开”。
- `启动等待s`数值域，默认1.5，范围0..10；tooltip说明等待固件启动并flush。
- 仅勾选“物理串口发送”并运行跟踪仿真时才真正打开；打开前页脚提示`正在打开 COMxx：setDTR(false) → setRTS(false) → flush → pause → flush；首帧前等固件启动…`；打开成功页脚/tooltip显示实际握手顺序、DTR/RTS标志；串口状态接口`app.getSerialState()`含`dtrReleased/rtsReleased/handshakeWarning/bootDelay_s`。
- 默认组合=DTR true、RTS true、1.5s。不要只勾RTS不勾DTR（参考实测会卡BOOT）；如现场硬件没接这两根线，可按需取消以去除本板不需要的握手动作。

## 5. 若上板仍锁死的现场排查

1. 先断开物理串口发送（取消勾选）或关闭图窗；脚本仍会先尝试STOP，但锁死MCU无响应时无效；拔插USB/按板上复位恢复。
2. 用VOFA+/串口助手同一口测试：若正常，说明MCU/供电/固件未死，问题仍在上位机握手线或发送时机。
3. 确认适配器DTR/RTS是否真的接到NRST/BOOT0（参考案例未用表测、是行为推断）；若接了，保持“释放DTR/RTS”默认，不要反序；若仍锁，可在硬件上断开DTR/RTS（或换不带自动下载电路的USB-TTL）。
4. 检查是否选错口/仍有其他程序占用；本工具v4.1检测会优先实际USB口并显示候选/依据。
5. 若已打开并成功运行但发送第一帧才异常，重点看下位机是否在接收DMA/空闲中断/舵机任务未初始化完成；可先将“启动等待s”提高（如2.5~3s）再试，并查下位机接收代码。串口协议TTL/看门狗、帧格式见 [03_serial_protocol.md](03_serial_protocol.md)。
6. 记录`app.getSerialState().handshakeWarning`和`SerialTransport.OpenTrace`/`HandshakeWarning`辅助定位setDTR/setRTS失败或端口不支持。

## 6. 验证与边界

- 自动测试组6（34断言）新增：默认ReleaseDTR/RTS=true、BootDelay_s=1.5；`getOpenSequence`精确为`setDTR(false)→setRTS(false)→flush(startup)→pause(1.500)→flush(after-boot)`；高级关闭选项生效；Loopback不触碰硬件；非法负等待拒绝。
- 组8（68断言）新增：GUI默认两勾选为true、等待1.5、getSerialState含握手字段且默认false/空。
- 本机使用虚拟COM1真实`serialport`打开（无发送、bootDelay=0.05s）验证：`OPEN=1 DTR=1 RTS=1 WARN='' TRACE=serialport opened | setDTR(false) | setRTS(false) | flush(startup) | pause(0.050) | flush(after-boot)`，随后`close()`成功。该COM1是ELTIMA虚拟口，不等价于真实雷达下位机；**未做真实COM11硬件在环/未确认下位机锁死已解除**，需连接实物确认。
- 本机最终枚举COM11不在线（仅COM1/COM2虚拟口），真实COM11打开/发送仍待上板验证。测试总数**9/9组、270项断言，约47s**。
