# LTG1000-B-6 六轴机械臂 —— PLC 控制仓库

LBBBD **LTG1000-B-6** 六轴机械臂的 **PLC 侧程序** 仓库，负责上电、回零、关节/笛卡尔运动控制，并把一套 **`AA55` TCP 帧协议** 暴露给上位机；同时附带 PC 端 Python SDK（`SDK/`），作为该协议的参考客户端与联调工具。

> **仓库定位**：存放 LTG1000-B-6 的 PLC 侧程序、EtherCAT 配置、部署文件，以及配套的通用 Python SDK（`SDK/`）。
>
> **协议与 SDK 的关系**：`SDK/` 实现的是**与本体无关的通用协议**（帧格式、CRC、命令集、坐标编码）。本机型的具体取值（维数、HOME 点、端口、坐标系含义等）属于 **profile**，集中记录在本文「协议概览」一节；换本体后只要 `SDK` 与对应 `TcpServer` 遵循同一协议，即可复用，差异只改 profile。完整协议规范见 [SDK/README.md](SDK/README.md)。

## 目录结构

```text
PLC-LBBBD/
├── POUS/                      # PLC 程序（XML 导出，可导入 PLC 编程软件）
│   ├── TcpServer.XML          # TCP Server + 切帧/CRC + 命令执行（ST，协议权威实现）
│   ├── ARM1_Power.xml         # 上/下电流程、轴配置、参数（齿轮比/限位/DH…）保存与加载（ST）
│   ├── ARM1_Motion.xml        # 六轴运动功能块：PTP/直线绝对/相对、单关节、路径（LD）
│   ├── ARM1_Status.xml        # 读 ACS 关节角与 MCS 位姿、示教速度计算（ST）
│   └── Driver_Sync.xml        # EtherCAT 驱动同步、轴组参数（ST）
├── ETCCFG/
│   └── Etccfg.xml             # EtherCAT 主站配置（从站/PDO/DC/邮箱）
├── DOCS/
│   └── LT2950-3C-6机器人机械操作使用手册.pdf   # 机械本体操作手册
├── SDK/                       # PC 端 Python SDK + 联调工具（通用 AA55 协议客户端）
│   ├── plc_sdk/               # __init__.py / protocol.py / client.py
│   ├── tests/plc_framing_test.py
│   └── README.md              # 协议规范与 SDK 使用说明
├── README.md
└── .gitignore
```

## 程序说明

### TcpServer.XML — TCP Server 与命令执行（协议权威实现）

ST 实现的 TCP 服务端，监听端口 **2000**，负责连接、收包、切帧、CRC 校验、应答，并调用 `ARM1_*` 的运动/上电逻辑：

- 状态机：`0` 初始化 → `10` 等连接 → `20` 收数据 → `30` 切帧/校验 → `40` 执行 → `50` 发 ACK → `60` 查链路 → `90` 关连接 → `99` 致命错误
- 帧格式：`AA 55 | CMD(1) | LEN(2,LE) | SEQ(1) | PAYLOAD | CRC16-Modbus(2,LE)`，`LEN` 上限 512
- 命令：`PING / POWER_ON / POWER_OFF / HOME / MOVE / READ_POS / CLOSE`（详见下文概览与 `SDK/README.md`）
- 运动 FB：`MC_MoveDirectAbsolute`（HOME 走它在 ACS 下直线到 `ARM1_tsHomePos`）、`MC_MoveLinearAbsolute`（MCS 直线运动）等，见 `ARM1_Motion.xml`

### ARM1_Power.xml — 上电与轴配置

负责上下电流程触发、单轴 `Reset`/使能、把各轴加入轴组、配置轴组（齿轮比、限位、DH、方向等），并可在参数变更时**保存**（`ARM1_PSave` → `ARM1_PSaver`）、上电时**加载**（`ARM1_PLoader`）。

### ARM1_Motion.xml — 六轴运动功能块

LD 实现的运动库，包含 `MC_MoveDirectAbsolute` / `MC_MoveDirectRelative` / `MC_MoveLinearAbsolute` / `MC_MoveAbsolute` / `MC_MovePath` / `MC_PathSelect` / `MC_GroupHalt` / `MC_GroupReadActualPosition` / `MC_GroupSetOverride` / `MC_Stop` 等，供 `TcpServer` 与示教调试调用。

### ARM1_Status.xml — 状态读取

用 `MC_GroupReadActualPosition` 分别读 **ACS 关节角**（`ARM1_actualJointAngles`）与 **MCS 笛卡尔位姿**（`ARM1_actualTCP`），并计算示教线/角速度。关键机器人参数也在这里：

| 变量 | 含义 | 当前值 |
| --- | --- | --- |
| `ARM1_axisSum` | 轴组内轴数 | `6` |
| `ARM1_kinTransform` | 运动学构型（正逆解模型） | `2` = PUMA_A6 |
| `ARM1_DHA` / `ARM1_DHD` | DH 参数 | `[0,90,518,0,0,0]` / `[0,0,0,545,0,0,109]` |
| `ARM1_jointDirections` | 各轴方向 | `[1,-1,-1,-1,-1,-1]` |

### Driver_Sync.xml — EtherCAT 驱动同步

EtherCAT 驱动同步与轴组周期/参数写入（`MC_WrGParPar_*`）。

### ETCCFG — EtherCAT 主站配置

`ETCCFG/Etccfg.xml` 是主站工程配置，当前内容：

- DC 同步 `MasterMode`，周期 `1000`（µs），网口 `rteth0`
- 3 个从站，均为 `M820 CiA402 Motion Control`（站地址 `1 / 2 / 3`），CoE 邮箱，初始化 `0x6060 = 8`（CSP 周期同步位置模式）
- PDO 为单轴 CiA 402 常用对象（`0x6040/0x6041` 控制字/状态字、`0x607A/0x6064` 目标/实际位置、`0x60FF/0x606C` 速度等）


## 协议概览

**与本体无关的通用协议**（帧结构、CRC、命令集、ACK、`int32×1000` 编码）见 [**SDK/README.md**](SDK/README.md)。下表只列 **LTG1000-B-6 这个 profile** 的取值，换本体时改这里、并按需同步 `TcpServer` 常量即可。

### 命令一览（简要，载荷细节见 SDK/README）

| CMD | 名称 | 作用 |
| --- | --- | --- |
| `0x00` | PING | 连通性测试，立即 ACK |
| `0x01` | POWER_ON | 上电使能，完成（`ARM1_powerDone`）后 ACK |
| `0x02` | POWER_OFF | 下电失能，完成后 ACK |
| `0x03` | HOME | 回零到 profile 的 HOME 点（无载荷） |
| `0x04` | MOVE | `TYPE + SYS + N×int32` 绝对运动，到位后 ACK |
| `0x05` | READ_POS | 读当前位姿，位置随 ACK 返回 |
| `0x0A` | CLOSE | 先 ACK 再断开会话（退出必须发，否则 PLC 卡死需断电） |

### LTG1000-B-6 profile 参数

| 项 | 值 | 出处 |
| --- | --- | --- |
| 本体 | LBBBD LTG1000-B-6 六轴机械臂 | — |
| 轴数 | 6 | `ARM1_Status.xml`：`ARM1_axisSum := 6` |
| 运动学模型 | PUMA_A6 | `ARM1_Status.xml`：`ARM1_kinTransform := 2` |
| 坐标维数 `TYPE` | `1`（六维 XYZRxRyRz） | `TcpServer.XML`：`ARM1_tsCoordType := 1` |
| 坐标系 `SYS` | `0`=ACS 关节角(度) / `1`=MCS 笛卡尔(x/y/z mm、rx/ry/rz 度) | `TcpServer.XML` |
| HOME 目标 | `(90, -90, 0, 0, 90, 0)` ACS(度) | `TcpServer.XML`：`ARM1_tsHomePos` |
| 监听端口 | `2000` | `TcpServer.XML`：`ARM1_tsPort := 2000` |
| 等待上限 | 上电 20 s / 运动 120 s | `TcpServer.XML`：`ARM1_tsWaitPwr` / `ARM1_tsWaitMov` |
| 缺省运动参数 | `vel/acc/dec/jerk` 见 `ARM1_tsVel*/Acc*/Dec*/Jerk*` | `TcpServer.XML` |

## 部署流程

1. 在 PLC 编程软件中打开工程，导入 `ETCCFG/Etccfg.xml` 建立 EtherCAT 主站与从站（见上文「待现场核实」）。
2. 依次导入 `POUS/` 下 `ARM1_Power.xml`、`ARM1_Motion.xml`、`ARM1_Status.xml`、`Driver_Sync.xml`、`TcpServer.XML`（`TcpServer` 依赖前面几个的变量与 FB）。
3. 核对 `ARM1_Status.xml` 的机器人参数（轴数、DH、方向）与 `TcpServer.XML` 的 profile 常量（`ARM1_tsCoordType`、`ARM1_tsHomePos`、`ARM1_tsPort`、速度/等待上限）。
4. 编译并下载到控制器，运行后由上位机连接 PLC 的 **2000** 端口。
5. 上位机侧用 `SDK/` 联调：先 `--selftest` 验字节，再 `--cmd ping` / `read-pos` / `power-on`，最后进交互菜单做 MOVE/HOME。完整步骤见 [SDK/README.md](SDK/README.md) 第 8 节。

## 硬件与参考资料

- 本体：LBBBD LTG1000-B-6 六轴机械臂
- 机械本体操作手册见 `DOCS/`（《LT2950-3C-6 机器人机械操作使用手册》），注意只能借鉴，并不是该本体的实际操作手册
- 驱动器：M820 CiA 402 系列 EtherCAT 驱动器（见 `ETCCFG/Etccfg.xml`）

## 说明

- POU 为 PLC 编程软件导出的 XML，直接修改时请保持 XML 结构与变量声明完整。
- `SDK/` 与 PLC 侧通过 `TcpServer` 的 `AA55` 二进制协议解耦：协议是通用的，设备差异只在 profile（见上文）。
- **协议实现以 `int32×1000` 为准**（`TcpServer.XML` 的 MOVE/READ_POS 解码即 `DINT_TO_REAL(...)/1000.0`、ACK 编码 `REAL_TO_DINT(pos*1000)`）；其源码文件头注释若仍写「N*double」，属历史遗留描述，以实际实现与本仓库文档为准。
- 仓库仅承载 PLC 侧程序、EtherCAT 配置、部署文件与配套 PC 端 SDK
