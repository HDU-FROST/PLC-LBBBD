# AA55 二进制帧协议 —— 通用 Python SDK

与本体无关的 `AA55` 帧协议 Python 客户端：纯标准库（`socket` / `struct` / `math`），Python ≥ 3.10。

协议**通用**，不绑定某一机型；设备差异（维数、HOME 点、端口、坐标系含义等）由 PLC 侧 `TcpServer` 的 **profile** 提供。换本体后，只要 `SDK` 与对应 `TcpServer` 遵循同一协议，即可直接复用，差异只落在 `TcpServer` 的 profile 常量上，SDK 侧通过构造参数适配，无需改代码。

- 本 SDK 对应 PLC 侧 POU：`POUS/TcpServer.XML`（`AA55` 帧协议的服务端实现）。
- 本机型（LBBBD **LTG1000-B-6**）的具体 profile 取值（`TYPE=1`、HOME=`(90,-90,0,0,90,0)`、端口 `2000` 等）集中记录在仓库根目录 [README.md](../README.md) 的「协议概览」一节。

> 参考客户端只有一个单连接薄封装 `plc_sdk/`（`RobonixClient`：一条 TCP 连接、七条命令、返回 `Result`）。本文所用 `192.168.0.104:2000`、六维位姿等只是示例值。

---

## 1. 环境 / 引用

推荐用 [uv](https://docs.astral.sh/uv/) 在 `SDK/` 建独立环境（`pyproject.toml` + `.python-version` 已就绪，纯标准库，无第三方依赖）：

```bash
cd SDK
uv sync                                  # 按 .python-version / pyproject.toml 建 .venv
uv run python tests/plc_framing_test.py --selftest          # 离线自检
uv run python tests/plc_framing_test.py --host <PLC_IP> --port 2000   # 交互联调
```

不想用 uv 时，也可以直接引用（把 `SDK/` 加进 `PYTHONPATH` 或 `pip install ./SDK`），
因为 `tests/plc_framing_test.py` 会自行把上一级目录 `SDK/` 加入 `sys.path`。

---

## 2. 帧格式

```text
请求   AA 55 | CMD(1) | LEN(2,LE) | SEQ(1) | PAYLOAD | CRC(2,LE)
应答   AA 55 | 80     | LEN(2,LE) | SEQ(1) | PAYLOAD | CRC(2,LE)

偏移        长度      字段
0           2        SOF   0xAA 0x55
2           1        CMD
3           2        LEN   载荷字节数（不含 6 字节头与 2 字节 CRC），整帧 = 8 + LEN
5           1        SEQ   客户端自增，PLC 原样回带
6           LEN      PAYLOAD
6+LEN       2        CRC16-Modbus（初值 0xFFFF，多项式 0xA001 反射），低字节在前
```

CRC 覆盖 `CMD..PAYLOAD`（偏移 `2 .. 5+LEN`），SOF 与 CRC 自身不参与。
`LEN > 512` 的帧 PLC 会丢弃并逐字节重同步；客户端的切帧器也是同样行为。

---

## 3. 命令

| CMD | 名称 | 载荷 | LEN | 整帧 | ACK 何时回 |
|---|---|---|---|---|---|
| `0x00` | PING | 空 | 0 | 8 | 立即 |
| `0x01` | POWER_ON | 空 | 0 | 8 | 使能完成后（profile 上限，默认 20 s） |
| `0x02` | POWER_OFF | 空 | 0 | 8 | 失能完成后 |
| `0x03` | HOME | **空** | 0 | 8 | 回零到位（profile 上限，默认 120 s） |
| `0x04` | MOVE | `TYPE(1) + SYS(1) + N×int32` | 2+N×4 | 10+N×4 | 到位后 |
| `0x05` | READ_POS | `TYPE(1) + SYS(1)` | 2 | 10 | 立即，位置随 ACK 返回 |
| `0x0A` | CLOSE | 空 | 0 | 8 | 先回 ACK，再关连接 |

`TYPE`：`0` = XYZ（3 维）、`1` = XYZRxRyRz（6 维）。**具体设备用哪个由 profile 决定**，
必须等于该设备 `TcpServer` 里的 `ARM1_tsCoordType`，否则回 `status=1`。
SDK 构造参数 `coord_type` 默认 `1`（六维），连三维设备时传 `0`。

`SYS`：`0` = ACS（关节角，单位度）、`1` = MCS（笛卡尔；x/y/z 单位 mm，rx/ry/rz 单位度）。
SDK 里对应常量 `ACS = 0`、`MCS = 1`。

`HOME` 的目标不来自客户端：由 PLC 侧常量（`ARM1_tsHomePos`）决定，因此 `home()` 不带参数。
具体 HOME 点属于 profile，见仓库根 [README.md](../README.md)。

---

## 4. 坐标编码

位置一律 **int32 小端，值 = 实际值 × 1000**（0.001 分辨率），**不是 IEEE754 double**。
这是协议契约的一部分：PLC 侧 MOVE 解码 `DINT_TO_REAL(...) / 1000.0`，READ_POS 编码 `REAL_TO_DINT(pos * 1000.0)`。

`plc_sdk.protocol.to_fixed()` 负责编码：四舍五入到 1/1000，超出 int32 范围或传入
NaN/inf 时直接 `ValueError`，不会发出坏帧。

---

## 5. ACK 应答

```text
status(1) | err(2,LE) | busy(1) | [N×int32]     # 位置仅 READ_POS 成功时存在
```

| status | 含义 |
|---|---|
| 0 | OK |
| 1 | 参数错（载荷不足、TYPE/SYS 越界或与设备不符） |
| 2 | 运动失败，`err` 是运动块的 ErrorID |
| 3 | 未知命令 |
| 4 | 未就绪（未上电 / 位置无效） |
| 5 | 超时（超过 profile 的等待上限仍未完成） |

`busy` 恒为 0：这是同步模型，ACK 发出时动作已经完成。

---

## 6. 编程接口（`plc_sdk`）

```python
from plc_sdk import RobonixClient, MCS, ACS

with RobonixClient("192.168.0.104", 2000) as plc:      # 退出时自动发 0x0A 握手
    r = plc.ping()
    print(r.line())                                    # [PING    ] OK   status=0(OK)  ...

    if not plc.power_on().ok:
        raise SystemExit("上电失败")

    cur = plc.read_pos(MCS)                            # 位置在 Result.values
    if cur.ok:
        print(cur.values)                              # (x, y, z, rx, ry, rz) mm / deg

    target = (650.0, 336.0, -61.0, 53.0, 66.0, -74.0)
    r = plc.move(target, MCS, timeout=plc.estimate_move_timeout(cur.values, target))
    print(r.line())
```

### 构造

`RobonixClient(host, port=2000, timeout=3.0, connect_timeout=3.0, coord_type=1)`

| 参数 | 含义 |
|---|---|
| `timeout` | 单次等 ACK 的缺省上限 |
| `connect_timeout` | TCP 建连上限 |
| `coord_type` | 目标设备的坐标维数（`0`=三维 / `1`=六维），须与该设备 `TcpServer` 的 `ARM1_tsCoordType` 一致 |

### 方法

| 方法 | 说明 |
|---|---|
| `ping(timeout=None)` | 探活 |
| `power_on()` / `power_off()` | 上电 / 下电 |
| `home(timeout=None)` | 回零（无载荷，目标由 profile 决定） |
| `move(position, coord_system=MCS, timeout=None, coord_type=None)` | 运动，`position` 为实际值 |
| `read_pos(coord_system=MCS, timeout=None, coord_type=None)` | 读位置，结果在 `values` |
| `request(cmd, payload, timeout=None)` | 通用逃生口：发任意帧 |
| `close_session(quiet=False)` | 发 `0x0A` 并等 ACK，返回 `bool` |
| `connect()` / `close()` | 建连 / 直接关 socket |
| `estimate_move_timeout(base, target, speed=20.0)` | 按线速度估算 MOVE 上限 |
| `connected` / `mark_broken(reason)` | 连接状态 / 手动判定通道失效 |

### 结果

所有命令返回 `Result`，**不抛异常**（`connect()` 失败抛 `PlcLinkError` 除外）：

```python
Result(cmd, transport_ok, transport_error, status, err, busy, elapsed, values, raw)

r.ok       # transport_ok and status == 0
r.valid    # 同 ok（历史别名）
r.line()   # 一行可读摘要
```

两个维度不能混：

| 现象 | 看哪个字段 | 去查什么 |
|---|---|---|
| 帧没送到 | `transport_ok=False`，`transport_error` | 网线 / 超时 / 对端断开 |
| PLC 收到了但拒绝 | `transport_ok=True`，`status != 0` | PLC 程序（未上电=4、参数错=1、运动失败=2） |

`transport_error`：`TE_OK(0)` / `TE_LINK(1)` / `TE_SEND(2)` / `TE_TIMEOUT(3)` / `TE_BAD_REPLY(4)` /
`TE_BAD_ARG(7)`。另有保留值 `TE_QUEUE_FULL(5)` / `TE_FORBIDDEN(6)`，本单连接封装不会产生，仅为与上层连接池保持数值一致而保留。

---

## 7. 五条必须知道的运行事实

1. **单会话。** PLC 一次只服务一个连接；同一时刻只开一个客户端。第二个连接会挤掉第一个，
   被挤掉的一方表现为「连得上、永远不回帧」。
2. **退出要握手。** `close_session()` 发 `0x0A` 并等 ACK；裸关 socket 会让 PLC 停在
   20/60 死循环，只能断电复位（或把 PLC 里的 `Tcp.TCP_State` 置 0）。
3. **超时后不重连。** 超时后客户端把通道标为 broken，后续命令直接返回 `TE_LINK`，不会在
   脏通道上继续发帧。PLC 此时可能仍停在执行状态 40，重连只会堆僵尸连接，需要人工判断。
4. **超时 ≠ 没动。** MOVE 的 ACK 在到位后才回，超时那一刻臂可能还在走。
5. **没有 STOP、没有速度字段、没有忙状态上报。** 协议里就没有；速度由 PLC 侧运动参数决定，
   客户端改不了。

---

## 8. 测试

除「对真机联调」外全部**离线**运行，不碰硬件。先 `cd SDK`。

### 8.1 离线自检（推荐先跑）

```bash
python tests/plc_framing_test.py --selftest
```

只验字节层，不连 PLC，返回 `0` 表示通过。逐项校验：

| 项 | 校验内容 |
|---|---|
| CRC / PING 帧样例 | 输出逐字节等于 `AA 55 00 00 00 01 C1 E4`（`TcpServer.XML` 注释里的样例） |
| CRC16 标准向量 | `crc16_modbus(b"123456789") == 0x4B37` |
| READ_POS 组帧 | 整帧 10 字节，`TYPE` / `SYS` 落在正确位置 |
| MOVE 6D 组帧 | 整帧 34 字节、`LEN=26` |
| MOVE 定点编码 | `650.0` 编码为 `10 EB 09 00`（650000 的小端 int32） |
| 定点往返 | `to_fixed` → `from_fixed` 不丢精度 |
| int32 越界 | `3_000_000.0` 被 `to_fixed` 拒绝 |
| ACK 解帧 | `status` / `err` / `busy` 与 6 个位置值解析正确 |
| 垃圾前缀重同步 | 3 字节垃圾 + 合法帧，切帧器仍能切出该帧 |
| 坏 CRC | 不抛异常，只是丢弃 |
| HOME 空载荷 | 整帧 8 字节，`pack_home() == b""` |
| 状态码文案 | `4` 为「未就绪…」、`5` 为「超时」 |

> 为什么不做网络层自测：协议层的正确性可以在纯字节层完全覆盖（上面这些项），
> 而网络层（拆包、超时、断链、迟到的 ACK）依赖会话时序，用「假 PLC」去测等于测假
> PLC 自己，结论不可信。这类行为只在**真机联调**里验证。

### 8.2 对真机联调

```bash
python tests/plc_framing_test.py --host <PLC_IP> --cmd ping
python tests/plc_framing_test.py --host <PLC_IP> --cmd read-pos --sys mcs
python tests/plc_framing_test.py --host <PLC_IP> --cmd move --sys acs --pose "90 -90 0 0 90 0"
python tests/plc_framing_test.py --host <PLC_IP>          # 交互菜单
```

非交互模式打印结果后以退出码表示结论：`0` 成功 / `1` 连接失败 / `2` 参数错误 /
`3` 命令失败（含 `status != 0`）/ `4` 超时。每行结果后面还有一行 `=> status=…`，
方便 `grep`。

交互菜单里除六条命令外还有两项现场排障用的操作：

- **10) 连发 PING**：0.6 s 超时、0.25 s 间隔连发 20 次。全成功说明链路正常；全部无应答
  说明 PLC 侧 `recv` 取不到数据；部分成功说明 PLC 读取是间歇的（回 PLC 看
  `ARM1_tsRcvDone` / `RcvSize`）。一旦某次超时，通道被判失效，循环立即停止。
- **9) 顺序跑全套**：PING → POWER_ON → READ_POS → MOVE → HOME → POWER_OFF → CLOSE，
  任一步通道失效即停。

### 8.3 建议的联调顺序

1. `--selftest`：先确认本地编解码没问题；
2. `--cmd ping`：确认网络与 PLC 监听正常；
3. `--cmd read-pos --sys mcs`：确认 `coord_type` 与设备一致（否则回 `status=1`）；
   未上电会回 `status=4`，属正常；
4. `--cmd power-on` 后进交互菜单做 MOVE / HOME，每一步先看 READ_POS；
5. 退出时确认打印「正在关闭会话」且没有 0x0A 握手警告——有警告就说明 PLC 可能停在
   20/30，后续连不上只能断电复位。

---

## 9. 复用与 profile（换本体时看这里）

协议本身（§2–§5）不变；**换本体只需对齐 profile**：

| profile 项 | 谁提供 | SDK 侧如何适配 |
|---|---|---|
| 坐标维数 `TYPE`（3 / 6） | `TcpServer`：`ARM1_tsCoordType` | 构造 `RobonixClient(..., coord_type=0/1)`，或 `move/read_pos(..., coord_type=…)` |
| 关节数 / 运动学模型 | `TcpServer` + `ARM1_Status`：`ARM1_axisSum` / `ARM1_kinTransform` | 协议按 `TYPE` 决定 N，SDK 不关心具体构型 |
| HOME 目标点 | `TcpServer`：`ARM1_tsHomePos` | `home()` 不带参数，目标由 PLC 决定 |
| 监听端口 | `TcpServer`：`ARM1_tsPort` | 构造 `RobonixClient(host, port=…)` |
| 坐标系单位/含义 | `TcpServer`：`SYS` 语义 | SDK 用 `MCS` / `ACS` 常量选择 |
| 等待上限（上电/运动） | `TcpServer`：`ARM1_tsWaitPwr` / `ARM1_tsWaitMov` | 由调用方按动作量估算 `timeout` |
| ACK `status` 语义 | 协议固定（§5） | SDK 直接读 `status` / `err` |

**兼容前提**：新本体的 `TcpServer` 与本 SDK 实现同一 `AA55` 帧协议（帧结构、CRC、命令码、ACK 布局、`int32×1000` 编码）。满足即可直接复用 SDK，不需要改动协议代码。

> 本仓库对应机型 LTG1000-B-6 的 profile 具体取值见仓库根 [README.md](../README.md) 「协议概览」。

---

## 10. 目录

```text
SDK/
├── README.md                  # 本文件（通用协议规范 + 复用说明）
├── pyproject.toml             # uv / 工程元数据（Python ≥3.10，无依赖）
├── .python-version            # uv 建环境用的 Python 版本
├── uv.lock                    # uv 锁文件
├── .venv/                     # uv 创建的虚拟环境（已 gitignore）
├── plc_sdk/                   # 单连接 SDK（本文件 §6 的接口）
│   ├── __init__.py            # 公开接口
│   ├── protocol.py            # 帧布局 / CRC / 定点编解码 / 增量切帧
│   └── client.py              # RobonixClient + Result
└── tests/
    └── plc_framing_test.py    # 交互菜单 / --cmd / --selftest 联调工具
```
