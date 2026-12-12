#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plc_framing_test.py —— LBD18001 机械臂 CASS PLC 的 TCP 联调工具

协议与帧格式全部来自 ``SDK/plc_sdk``（对应 PLC 侧 POU ``POUS/TcpServer.XML``），
本脚本只负责**编排**：交互菜单、单命令模式、离线自检、退出码。

仅供测试与联调，不参与生产控制。纯标准库。

==============================================================================
协议速查（详解见 SDK/README.md）
==============================================================================

  请求   AA 55 | CMD | LEN(2,LE) | SEQ | PAYLOAD | CRC(2,LE)
  应答   AA 55 | 80  | LEN(2,LE) | SEQ | PAYLOAD | CRC(2,LE)

  CMD   名称        PAYLOAD                       LEN
  0x00  PING        空                             0
  0x01  POWER_ON    空                             0
  0x02  POWER_OFF   空                             0
  0x03  HOME        空                             0
  0x04  MOVE        TYPE(1) SYS(1) 坐标(N×int32)  2+N×4
  0x05  READ_POS    TYPE(1) SYS(1)                 2
  0x0A  CLOSE       空                             0

  TYPE 0=XYZ(3维) / 1=XYZRxRyRz(6维)，须等于设备 tsCoordType（本机 1）
  SYS  0=ACS 关节角 / 1=MCS 笛卡尔
  坐标 int32 小端，= 实际值 × 1000

  ACK  status(1) err(2,LE) busy(1) [N×int32]
       status 0 成功 / 1 参数错 / 2 运动失败 / 3 未知命令 / 4 未就绪 / 5 超时

==============================================================================
用法
==============================================================================

  交互式（推荐人工联调）:
      python plc_framing_test.py --host 192.168.0.104 --port 2000

  非交互（脚本/CI 调用）:
      python plc_framing_test.py --host 192.168.0.104 --cmd ping
      python plc_framing_test.py --host 192.168.0.104 --cmd read-pos --sys mcs
      python plc_framing_test.py --host 192.168.0.104 --cmd move --sys acs \\
          --pose "90 -90 0 0 90 0"

  离线自检（不连 PLC，只验 CRC / 组帧 / 定点编解码）:
      python plc_framing_test.py --selftest

  退出码: 0 成功 / 1 连接失败 / 2 参数错误 / 3 命令失败 / 4 超时

==============================================================================
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

# 允许在仓库里直接运行：把 SDK/ 加进 sys.path（plc_sdk 在 SDK/ 下）。
_SDK_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _SDK_DIR not in sys.path:
    sys.path.insert(0, _SDK_DIR)

from plc_sdk import (  # noqa: E402
    ACS,
    CMD_ACK,
    CMD_CLOSE,
    CMD_HOME,
    CMD_MOVE,
    CMD_PING,
    CMD_POWER_OFF,
    CMD_POWER_ON,
    CMD_READ_POS,
    MCS,
    COORD_SYSTEM_ACS,
    COORD_SYSTEM_MCS,
    COORD_TYPE_XYZ,
    COORD_TYPE_XYZ_RX_RY_RZ,
    MAX_PAYLOAD,
    PlcLinkError,
    Result,
    RobonixClient,
    STATUS_BAD_ARG,
    STATUS_MOTION_ERROR,
    STATUS_NOT_READY,
    STATUS_OK,
    STATUS_TIMEOUT,
    STATUS_UNKNOWN_CMD,
    TE_BAD_ARG,
    TE_BAD_REPLY,
    TE_LINK,
    TE_OK,
    TE_SEND,
    TE_TEXT,
    TE_TIMEOUT,
    build_frame,
    cmd_name,
    crc16_modbus,
    format_position,
    from_fixed,
    pack_home,
    pack_move,
    pack_read_pos,
    parse_frame,
    parse_position,
    FrameSplitter,
    split_frame,
    status_text,
    to_fixed,
    unpack_ack,
    unpack_positions,
)

CMD_NAME = {c: cmd_name(c) for c in
            (CMD_PING, CMD_POWER_ON, CMD_POWER_OFF, CMD_HOME, CMD_MOVE, CMD_READ_POS, CMD_CLOSE)}

# 本工程设备的 ARM1_tsCoordType
DEV_COORD_TYPE = COORD_TYPE_XYZ_RX_RY_RZ
DEV_DIM = 6

# 超时（秒）。plc_sdk 内部已有缺省值，这里只给菜单显示/估算用。
TMO_PING = 3.0
TMO_POWER = 30.0
HOME_TIME = 60.0

EXIT_OK = 0
EXIT_CONN = 1
EXIT_ARG = 2
EXIT_FAIL = 3
EXIT_TIMEOUT = 4


# ----------------------------------------------------------------------------
# 让 Result 直接按旧格式打印（旧脚本的 Result.line 形态，便于现场对照）
# ----------------------------------------------------------------------------

def fmt_result(res: Result) -> str:
    """旧脚本风格的 Result 行：``[MOVE] OK/FAIL status=… err=… 耗时``。"""
    if not res.transport_ok:
        return "[%-8s] FAIL  链路失败: %s  %.2fs" % (
            CMD_NAME.get(res.cmd, "0x%02X" % res.cmd),
            TE_TEXT.get(res.transport_error, "?"),
            res.elapsed,
        )
    s = "[%-8s] %s  status=%d(%s)  err=%d  %.2fs" % (
        CMD_NAME.get(res.cmd, "0x%02X" % res.cmd),
        "OK  " if res.ok else "FAIL",
        res.status, status_text(res.status), res.err, res.elapsed,
    )
    if res.values:
        s += "\n           " + format_position(res.values)
    return s


def broken(link) -> bool:
    """通道是否已判失效（超时/断链后置位）。"""
    return bool(getattr(link, "_broken", False))


def print_result(res: Result) -> None:
    print(fmt_result(res))


def tag(res: Result) -> str:
    """非交互模式下的一行结论。"""
    if not res.transport_ok:
        return "TRANSPORT %s" % TE_TEXT.get(res.transport_error, res.transport_error)
    return "status=%d(%s) err=%d" % (res.status, status_text(res.status), res.err)


# ----------------------------------------------------------------------------
# 交互菜单（与旧脚本一致的操作流，底层全部换成 plc_sdk.RobonixClient）
# ----------------------------------------------------------------------------

class App:
    def __init__(self, link: RobonixClient | None, speed: float = 20.0,
                 host: str = "", port: int = 0):
        self.link = link
        self.speed = float(speed)
        self.host = host
        self.port = port
        self.last_pose = None        # 上次 MOVE 读到的位姿
        self.last_sys = MCS

    # -- 打印 --------------------------------------------------------------
    def banner(self):
        state = "已连接" if (self.link and self.link.connected) else "未连接"
        print()
        print("=" * 62)
        print("  CASS PLC TCP 测试      %s:%d   [%s]" % (self.host, self.port, state))
        print("=" * 62)
        for line in (
            "  1) PING",
            "  2) POWER_ON",
            "  3) POWER_OFF",
            "  4) HOME",
            "  5) READ_POS  (MCS  mm/deg)",
            "  6) READ_POS  (ACS  deg)",
            "  7) MOVE",
            "  8) CLOSE",
            "  9) 顺序跑全套",
            " 10) 连发 PING（诊断，20 次）",
        ):
            print(line)
        print("  R) 重新连接      0) 退出")
        print("-" * 62)

    # -- 连接 --------------------------------------------------------------
    def _ensure_link(self):
        """连接（或重连）。失败返回 None。"""
        if self.link is not None and self.link.connected and not broken(self.link):
            return self.link
        if self.link is not None:
            if self.link.connected:
                self.link.close()          # 已经 broken，不再走握手
        try:
            link = RobonixClient(self.host, self.port, coord_type=DEV_COORD_TYPE,
                                 timeout=TMO_PING, connect_timeout=3.0)
            link.connect()
        except PlcLinkError as exc:
            print("  !! 连接失败: %s" % exc)
            return None
        self.link = link
        return link

    def ensure(self) -> bool:
        if self._ensure_link() is None:
            print("!! 当前未连接，请选择 R 重新连接")
            return False
        return True

    # -- 单项命令 ----------------------------------------------------------
    def do_ping(self):
        self._run_simple(self.link.ping())

    def do_power_on(self):
        print("  正在上电，最多等待 %d 秒 ..." % TMO_POWER)
        res = self.link.power_on()
        print_result(res)
        if res.ok:
            print("  上电完成。位置值可能还要等一两个周期才有效，READ_POS 若返回 status=4 请稍后重试")

    def do_power_off(self):
        print("  正在下电，最多等待 %d 秒 ..." % TMO_POWER)
        self._run_simple(self.link.power_off())

    def do_home(self):
        r = self.link.read_pos(ACS)
        if r.ok and r.values:
            print("  当前关节角: " + format_position(r.values))
        if not self.confirm("  回零会移动到 ARM1_tsHomePos (90,-90,0,0,90,0)，确认?"):
            print("  已取消")
            return
        print("  正在回零，最多等待 %.0f 秒 ..." % HOME_TIME)
        res = self.link.home(timeout=HOME_TIME)
        print_result(res)
        if res.ok:
            chk = self.link.read_pos(ACS)
            if chk.ok:
                print("  回零后关节角: " + format_position(chk.values))

    def do_read_pos(self, sys_mode: int):
        res = self.link.read_pos(sys_mode)
        print_result(res)
        if res.ok and res.values:
            self.last_pose = list(res.values)
            self.last_sys = sys_mode

    # -- MOVE --------------------------------------------------------------
    def do_move(self):
        cur = self.link.read_pos(self.last_sys)
        if cur.ok and cur.values:
            print("  当前位姿: " + format_position(cur.values))
            base = list(cur.values)
        else:
            print("  读取当前位姿失败(%s)，无法估算超时/沿用位姿" % tag(cur))
            base = None

        print("  坐标系 [1=MCS mm/deg, 0=ACS deg]  (默认 1): ", end="")
        sys_sel = ACS if input().strip() == "0" else MCS

        print("  输入 6 个坐标 (x y z rx ry rz)，直接回车取消")
        print("  输入 cur 表示沿用当前位姿")
        raw = input("  > ").strip()
        if raw == "":
            print("  已取消")
            return
        if raw.lower() == "cur":
            if base is None:
                print("  没有可用的当前位姿")
                return
            pose = tuple(base)
        else:
            try:
                pose = parse_position(raw, DEV_DIM)
            except ValueError as exc:
                print("  !! %s，已取消" % exc)
                return
            try:
                # 先做一次编码校验（int32×1000 越界 / NaN 在这里就拦下）
                pack_move(DEV_COORD_TYPE, sys_sel, pose)
            except ValueError as exc:
                print("  !! 坐标无法编码: %s" % exc)
                return

        print("  目标:    " + format_position(pose))
        tmo = self.link.estimate_move_timeout(base, pose, speed=self.speed)
        print("  超时按 %.0f mm/s 估算为 %.1f 秒" % (self.speed, tmo))
        if not self.confirm("  确认发送 MOVE?"):
            print("  已取消")
            return

        res = self.link.move(pose, sys_sel, timeout=tmo)
        print_result(res)

        chk = self.link.read_pos(sys_sel)
        if chk.ok and chk.values:
            print("  新位姿:  " + format_position(chk.values))
            if base is not None and len(chk.values) >= 3:
                d = [chk.values[i] - base[i] for i in range(min(len(chk.values), len(base)))]
                print("  位移:    " + "  ".join(
                    "%s%+.3f" % (n, v) for n, v in zip(("dX", "dY", "dZ", "dRX", "dRY", "dRZ"), d)))
            self.last_pose = pose
            self.last_sys = sys_sel

    # -- 诊断 --------------------------------------------------------------
    def do_stress_ping(self, times: int = 20, timeout: float = 0.6, gap: float = 0.25):
        """连发 PING：判断 PLC 是「间歇读」还是「完全读不到」。"""
        print("  连发 %d 次 PING，每次等 %.1fs，间隔 %.2fs" % (times, timeout, gap))
        ok = 0
        for i in range(times):
            res = self.link.ping(timeout=timeout)
            if res.ok:
                ok += 1
                print("  #%02d OK    %.0fms" % (i + 1, res.elapsed * 1000))
            elif res.transport_ok:
                print("  #%02d REPLY status=%d  err=%d" % (i + 1, res.status, res.err))
            else:
                print("  #%02d 链路 %s（通道随之失效，停止）"
                      % (i + 1, TE_TEXT.get(res.transport_error, "?")))
                break
            time.sleep(gap)
        print("  -- 成功 %d / %d --" % (ok, times))
        if ok == 0:
            print("  一次都没回：PLC 侧 recv 完全取不到数据，不是读取时机问题")
        elif ok < times:
            print("  部分成功：PLC 读取是间歇的，回 PLC 看 ARM1_tsRcvDone / RcvSize")

    def do_close(self):
        if not self.ensure():
            return
        res = self.link.request(CMD_CLOSE)          # 仅用于打印结果
        print_result(res)
        self.link.close()
        print("  连接已关闭")
        print("  提示: PLC 需要几秒回到状态 10 才能再次 Accept，重连前稍等")

    # -- 全套 --------------------------------------------------------------
    def do_all(self):
        print("\n--- 顺序测试开始 ---")
        self.do_ping()
        self.do_power_on()
        if self.link.connected and not broken(self.link):
            self.do_read_pos(MCS)
        if self.link.connected and not broken(self.link):
            print("\n  下一步是 MOVE，需要输入目标点")
            self.do_move()
        if self.link.connected and not broken(self.link):
            self.do_home()
        if self.link.connected and not broken(self.link):
            self.do_power_off()
        if self.link.connected and not broken(self.link):
            self.do_close()
        print("--- 顺序测试结束 ---")

    # -- 工具 --------------------------------------------------------------
    def confirm(self, prompt: str) -> bool:
        print(prompt + " [y/N]: ", end="")
        return input().strip().lower() in ("y", "yes")

    def _run_simple(self, res: Result):
        print_result(res)

    # -- 主循环 ------------------------------------------------------------
    def run(self):
        while True:
            self.banner()
            try:
                choice = input("选择: ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print()
                break

            if choice in ("0", "q", "quit", "exit"):
                break
            if choice == "r":
                if self._ensure_link() is not None:
                    print("  已重新连接")
                continue
            if choice in ("1", "2", "3", "4", "5", "6", "7", "8", "9"):
                if not self.ensure():
                    continue

            try:
                if choice == "1":
                    self.do_ping()
                elif choice == "2":
                    self.do_power_on()
                elif choice == "3":
                    self.do_power_off()
                elif choice == "4":
                    self.do_home()
                elif choice == "5":
                    self.do_read_pos(MCS)
                elif choice == "6":
                    self.do_read_pos(ACS)
                elif choice == "7":
                    self.do_move()
                elif choice == "8":
                    self.do_close()
                elif choice == "9":
                    self.do_all()
                elif choice == "10":
                    self.do_stress_ping()
                else:
                    print("  !! 无效选项")
            except KeyboardInterrupt:
                print("\n  中断")
            except OSError as exc:
                print("  !! 链路异常: %s" % exc)
                if self.link is not None:
                    self.link.close()

        if self.link is not None and self.link.connected:
            print("  正在关闭会话 ...")
            self.link.close_session(quiet=True)
            self.link.close()
        print("已退出")


# ----------------------------------------------------------------------------
# 离线自检：不连 PLC，只验字节布局
# ----------------------------------------------------------------------------

def selftest() -> int:
    ok = True

    def check(name, cond, detail=""):
        nonlocal ok
        print("  %-22s %s %s" % (name, "OK" if cond else "FAIL", detail))
        ok = ok and cond

    # 1. CRC 与 Tcp.XML 注释里的样例对比
    f = build_frame(CMD_PING, 1)
    expect = bytes.fromhex("AA5500000001C1E4")
    check("CRC / PING 帧样例", f == expect, f.hex(" ").upper())
    check("CRC16 标准向量", crc16_modbus(b"123456789") == 0x4B37, "0x4B37")

    # 2. READ_POS 组帧结构：TYPE + SYS，整帧 10 字节
    f = build_frame(CMD_READ_POS, 2, pack_read_pos(DEV_COORD_TYPE, MCS))
    check("READ_POS 长度", len(f) == 10, "LEN=%d" % (f[3] | (f[4] << 8)))
    check("READ_POS TYPE/SYS", f[6] == DEV_COORD_TYPE and f[7] == MCS)

    # 3. MOVE 6 维组帧（int32 ×1000）：LEN=26，整帧 34
    pose = (650.0, 336.0, -61.0, 53.0, 66.0, -74.0)
    payload = pack_move(DEV_COORD_TYPE, MCS, pose)
    f = build_frame(CMD_MOVE, 3, payload)
    check("MOVE 6D 组帧", len(f) == 34 and (f[3] | (f[4] << 8)) == 26, "%d 字节" % len(f))
    # 第一个坐标 650.0 → 650000 → 小端 10 EB 09 00
    check("MOVE 定点编码", payload[2:6] == bytes.fromhex("10EB0900"), payload[2:6].hex(" ").upper())

    # 4. 定点编解码往返 + 越界
    check("定点往返", all(abs(from_fixed(to_fixed(v)) - v) < 1e-9 for v in pose))
    try:
        to_fixed(3_000_000.0)
        check("int32 越界被拒", False)
    except ValueError:
        check("int32 越界被拒", True)

    # 5. ACK 解析（位置是 int32 ×1000）
    body = b"".join(int(i).to_bytes(4, "little", signed=True)
                    for i in (int(v * 1000) for v in pose))
    ack = (build_frame(CMD_ACK, 1, b"\x00\x00\x00\x00" + body))
    parsed = split_frame(ack)
    check("ACK 解帧", parsed is not None)
    if parsed:
        cmd, seq, pl = parsed
        status, err, busy = unpack_ack(pl)
        vals = unpack_positions(pl, DEV_DIM, offset=4)
        check("ACK status/err", (cmd, status, err, busy) == (CMD_ACK, STATUS_OK, 0, 0))
        check("ACK 位置", len(vals) == 6 and all(abs(a - b) < 1e-9 for a, b in zip(vals, pose)),
              str([round(v, 3) for v in vals]))

    # 6. 切帧容错：垃圾前缀 + 拆包
    junk = b"\x00\x11\x22" + ack
    frame, consumed = parse_frame(junk)
    sp = FrameSplitter()
    got = sp.feed(junk)
    check("垃圾前缀重同步", len(got) == 1 and split_frame(got[0])[1] == 1)
    check("坏 CRC 不抛异常", _no_raise(lambda: parse_frame(bytes(bytearray(ack[:-1]) + b"\x00"))))

    # 7. HOME 必须空载荷
    check("HOME 空载荷", pack_home() == b"" and len(build_frame(CMD_HOME, 0)) == 8)

    # 8. 状态码表
    check("status 文案", status_text(STATUS_NOT_READY).startswith("未就绪")
          and status_text(STATUS_TIMEOUT) == "超时")

    print("自检", "通过" if ok else "失败")
    return EXIT_OK if ok else EXIT_FAIL


def _no_raise(fn) -> bool:
    try:
        fn()
        return True
    except Exception:  # noqa: BLE001
        return False


# ----------------------------------------------------------------------------
# 非交互模式
# ----------------------------------------------------------------------------

def run_command(link: RobonixClient, cmd: str, pose=None, sys_mode: int = MCS,
                speed: float = 20.0) -> int:
    """执行单条命令，打印结果，返回退出码。"""
    if cmd == "ping":
        res = link.ping()
    elif cmd == "power-on":
        res = link.power_on()
    elif cmd == "power-off":
        res = link.power_off()
    elif cmd == "home":
        res = link.home(timeout=HOME_TIME)
    elif cmd == "close":
        res = link.request(CMD_CLOSE)
        link.close()
    elif cmd == "read-pos":
        res = link.read_pos(sys_mode)
    elif cmd == "move":
        if pose is None:
            print("错误: move 需要 --pose \"x y z rx ry rz\"")
            return EXIT_ARG
        tmo = 120.0
        cur = link.read_pos(sys_mode)
        if cur.ok:
            tmo = link.estimate_move_timeout(cur.values, pose, speed=speed)
        res = link.move(tuple(pose), sys_mode, timeout=tmo)
    else:
        print("错误: 未知命令 %s" % cmd)
        return EXIT_ARG

    print_result(res)
    print("=> %s" % tag(res))
    if not res.transport_ok:
        return EXIT_TIMEOUT if res.transport_error == TE_TIMEOUT else EXIT_FAIL
    return EXIT_OK if res.status == STATUS_OK else EXIT_FAIL


# ----------------------------------------------------------------------------
# 入口
# ----------------------------------------------------------------------------

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="LBD18001 机械臂 CASS PLC TCP 协议测试（基于 plc_sdk）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="退出码: 0 成功 / 1 连接失败 / 2 参数错误 / 3 命令失败 / 4 超时")

    ap.add_argument("--host", default="192.168.0.104", help="PLC 地址，默认 192.168.0.104")
    ap.add_argument("--port", type=int, default=2000, help="PLC 端口，默认 2000")
    ap.add_argument("--speed", type=float, default=20.0,
                    help="估算 MOVE 超时用的线速度 mm/s，默认 20")
    ap.add_argument("--selftest", action="store_true", help="只校验 CRC 与组帧，不连 PLC")
    ap.add_argument("--cmd", choices=["ping", "power-on", "power-off", "home",
                                      "read-pos", "move", "close"],
                    help="非交互执行单条命令后退出；不给则进交互菜单")
    ap.add_argument("--pose", metavar="\"X Y Z RX RY RZ\"",
                    help="MOVE 的 6 个目标值，空格或逗号分隔")
    ap.add_argument("--sys", choices=["acs", "mcs"], default="mcs",
                    help="坐标系: acs 关节角 / mcs 笛卡尔，默认 mcs")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    sys_mode = ACS if args.sys == "acs" else MCS

    pose = None
    if args.pose:
        try:
            pose = parse_position(args.pose, DEV_DIM)
            pack_move(DEV_COORD_TYPE, sys_mode, pose)     # 编码合法性预检
        except ValueError as exc:
            print("错误: --pose %s" % exc)
            return EXIT_ARG

    link = RobonixClient(args.host, args.port, coord_type=DEV_COORD_TYPE,
                         timeout=TMO_PING, connect_timeout=3.0)
    try:
        link.connect()
    except PlcLinkError as exc:
        print("连接失败: %s" % exc)
        return EXIT_CONN

    # 非交互：执行一条命令就退出
    if args.cmd:
        try:
            return run_command(link, args.cmd, pose, sys_mode, args.speed)
        finally:
            if link.connected:
                # 走完 0x0A；通道已失效时 close_session 内部会跳过并直接关。
                link.close_session(quiet=True)
                link.close()
    # 交互菜单
    app = App(link, args.speed, host=args.host, port=args.port)
    try:
        app.run()
    except KeyboardInterrupt:
        print("\n中断")
        link.close_session(quiet=True)
        link.close()
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
