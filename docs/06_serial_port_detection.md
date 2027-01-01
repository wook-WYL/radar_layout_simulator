# v4.1 物理串口检测与排序规则

实现：[+gimbal/listSerialPorts.m](../+gimbal/listSerialPorts.m)、[+gimbal/rankSerialPorts.m](../+gimbal/rankSerialPorts.m)、GUI `refreshSerialPorts()`；测试见 `tests/run_all_tests.m` 组6/组8。相关发送实现见 [03_serial_protocol.md](03_serial_protocol.md) §2.7。

## 1. 原问题

v4 之前“检测端口”只做：

```matlab
ports = cellstr(serialportlist("available"));
ui.track.serialPort.Value = ports{1};
```

即**盲取枚举结果第一个**。在常见 Windows 环境，`serialportlist("available")` 可能返回 `COM1,COM2,COM11`；其中 COM1/COM2 是 ELTIMA Virtual Serial Port 回环，用户的实际设备在 **COM11**。原逻辑把 COM1 填回输入框，导致“检测不到当前实际串口/检测后选错口”。即使没有虚拟口，第一个COM也不一定是最新插入的USB串口。

## 2. 改进后的数据来源

`gimbal.listSerialPorts()` 合并以下来源（逐项独立`try/catch`，任一项失败不阻断其余）：

| 来源 | 作用 |
|---|---|
| `serialportlist("available")` | 当前MATLAB认为可打开的口；排序时加分 |
| `serialportlist("all")` | 所有登记口，含部分暂不可用口 |
| Windows `HKLM\HARDWARE\DEVICEMAP\SERIALCOMM`（PowerShell读取） | MATLAB枚举漏掉时的注册表兜底；只接受值形如`COM数字` |
| `Get-PnpDevice -PresentOnly -Class Ports`（PowerShell读取FriendlyName/InstanceId/Status） | 识别ELTIMA/VSBC/VSPD/Virtual等虚拟口，识别CH340/CP210/PL2303/FTDI/USB CDC等物理USB适配器 |

所有端口名规范成大写`COM<数字>`、去重。Windows PowerShell不可用/查询失败时自动退回`serialportlist`结果，不会崩。`result`还保留`available/allPorts/registryPorts/details`供诊断。

本机某次连接状态实际枚举到 `COM1,COM2,COM11`；之后设备不在线时`serialportlist`/注册表只剩`COM1,COM2`。程序行为随系统当前连接状态变化；不在线时不会凭空伪造COM11，离线/错口时仍可手填并尝试打开（失败自动回退仅虚拟）。

## 3. 排序规则（`gimbal.rankSerialPorts`）

先识别每个口的PnP FriendlyName/InstanceId（不区分大小写）：

| 分类 | 识别关键字/条件 | 基础分 | 说明 |
|---|---|---:|---|
| `usb` | `USB/CH340/CH341/CP210/PL2303/FT232/FTDI/Silicon Labs/Prolific/Arduino/STM32/CDC/ACM` | 100 | USB转串口/物理适配器，最高优先 |
| `unknown` | 没有PnP名称（但出现在available/all/注册表） | 75 | 可能是实际设备但系统未给描述，不能因缺元数据被忽略 |
| `system` | 有PnP名称但未命中虚拟/Usb关键字 | 60 | 一般系统命名端口 |
| `virtual` | `ELTIMA/VSBC/VSPD/Virtual/VMware/VirtualBox/Bluetooth/com0com/虚拟串口/蓝牙` | 10 | 虚拟/回环/蓝牙类降权 |

- 若端口在`available`中，分数再`+20`；不在available的口会在reason注明“当前不在available列表”，界面提示可能不可用。 
- `score = 基础分 + 20*isAvailable + min(COM编号,9999)/100000`（COM号只作微小同分自然排序，不改变类别优先）。
- 最终按`score`降序；同分按**COM数字大小降序**（不是字符串字典序）：`COM10 > COM2 > COM1`。
- 结果按表返回，包含`port/comNumber/score/available/friendlyName/instanceId/pnpStatus/classification/reason`。

典型例子：

| 候选 | PnP/available情况 | 分数 | 排序 |
|---|---|---:|---|
| COM1 | ELTIMA Virtual (COM1->COM2)，available | 30 | 虚拟降权 |
| COM2 | ELTIMA Virtual (COM2->COM1)，available | 30 | 虚拟降权（同分COM2在COM1前） |
| **COM11** | USB-SERIAL CH340 (COM11)，available | **120** | **第1，被选中** |
| COM11（PnP缺名） | available，但PnP表没有COM11 | 95 | 仍排在两个虚拟口之前，被选中 |

因此用户环境`COM1/COM2(虚拟)+COM11(实际)`下，点击“检测端口”会把输入框填成**COM11**，而不是COM1。若多个USB适配器同时在线，启发式会选择评分/COM号更靠前者；界面列出全部候选及tooltip，可人工改成实际雷达那个COM。检测只是枚举/选择，**不会自动勾选“物理串口发送”，也不会自动打开或写串口**；仍需显式勾选并运行仿真。

## 4. GUI反馈

点击“检测端口”→ `gimbal.listSerialPorts()` → 取排序首位写入COM输入框；同时：

- 状态标签：`已选 COM11`（若不在available：`COM11 当前不可用`）；
- 页脚：`串口检测：候选 COM11/COM2/COM1 → 已选用 COM11（USB转串口/物理硬件设备）`；
- 状态标签tooltip：每行`COMxx score=... classification ... reason ... FriendlyName`，用于核对为何选它；
- 若一个口都没有：状态/页脚/tooltip显示未检测说明；
- API：`app.detectSerialPorts()`执行同一检测，`app.getSerialDetection()`返回最近一次`result`，GUI测试验证输入框等于`details(1).port`且显示已选/候选/tooltip。

## 5. 自动测试

- 合成PnP表：`COM1/COM2=ELTIMA Virtual`，`COM11=USB-SERIAL CH340` → `rankSerialPorts`首选COM11/`usb`/分数高于虚拟口； 
- PnP缺少COM11名称（只找到COM1/2名称）而COM11可用 → 仍首选COM11/`unknown`，不因COM1是第一个而误选；
- 同分`COM2,COM10,COM1` → 排序`COM10,COM2,COM1`，验证自然数降序；
- `gimbal.listSerialPorts()`真实环境调用返回排序details且selected=details(1).port、可用口与PnP元数据非空（本机COM1/2虚拟口存在时）； 
- GUI检测按钮调用排序器，输入框/状态/页脚/tooltip与排序结果一致。 
- v4.1总计 **9/9组、265项断言，约47s**；组6=30断言（原25+5），组8=67断言（原65+2）。

## 6. 边界

- 这是“OS枚举元数据+规则排序”的启发式，不是通过厂商VID/PID/JTAG命令逐个确认“哪个口是LD2450下位机”。若同时有CH340、CP210等多个USB口，用户仍需按实际接线核对tooltip/候选后手选。
- PnP名称可能本地化/含中文，本工具同时用InstanceId/英文关键字识别；虚拟口关键字已包含常见ELTIMA/VSBC/VSPD/Bluetooth等，其他厂商虚拟驱动可能被当作system/unknown，候选列表与手动输入仍可用。
- PowerShell查询只在Windows执行；失败自动回退`serialportlist`，此时仅能按“available高分+COM数字降序”排序，可能无法区分虚拟口，需人工确认。
- 检测不进行实际打开/读写，不代表端口一定可被MATLAB打开；勾选运行时会真正open，失败会提示并自动回退仅虚拟。实际COM11的雷达设备/接线仍需在目标机连接后验证。
