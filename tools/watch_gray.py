#!/usr/bin/env python3
"""通过 CMSIS-DAP + OpenOCD 实时读取并显示 STM32 灰度传感器数据（只读、不 halt CPU）。

用法示例：
  python3 tools/watch_gray.py                  # 默认 20 Hz 实时面板刷新
  python3 tools/watch_gray.py --rate 30        # 30 Hz 刷新
  python3 tools/watch_gray.py --once           # 只读一帧并退出
  python3 tools/watch_gray.py --stream         # 逐行滚动输出（便于日志记录/管道）
  python3 tools/watch_gray.py --attach         # 连接已运行的 OpenOCD TCL 端口 (6666)

安全约定：
  - 全程只读：不烧录、不复位、不写内存、不发 START、不操作电机。
  - 通过 Cortex-M3 AHB-AP 直接读取 SRAM 中的 g_diagnostics，不 halt MCU，不打断 500 Hz 控制循环。
"""

from __future__ import annotations

import argparse
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ROOT_DIR = Path(__file__).resolve().parent.parent
DEFAULT_ELF = ROOT_DIR / ".pio/build/genericSTM32F103C8/firmware.elf"

SENSOR_WEIGHTS = (-7, -5, -3, -1, 1, 3, 5, 7)

GRAY_KIND_NAMES = {
    0: "VALID",
    1: "NONE",
    2: "AMBIGUOUS",
}

LINE_STATE_NAMES = {
    0: "IDLE",
    1: "TRACKING",
    2: "GAP_HOLD",
    3: "JUNCTION",
    4: "STOPPED",
}

STOP_REASON_NAMES = {
    0: "NONE",
    1: "REQUEST",
    2: "LOST",
    3: "FAULT",
    4: "ENCODER",
    5: "CALIBRATION",
    6: "ROUTE",
    7: "ROUTE_COMPLETE",
    8: "IMU",
    9: "TILT",
}

GRAY_BUS_MODE_NAMES = {
    0: "GPIO",
    1: "I2C",
    2: "UART",
    3: "ADC",
}

# (字段名, struct 格式字符)
DIAG_FIELDS: Sequence[Tuple[str, str]] = (
    ("control_count", "<I"),
    ("last_sample_ms", "<I"),
    ("raw_mask", "<H"),
    ("line_mask", "<H"),
    ("selected_mask", "<H"),
    ("prefilter_mask", "<H"),
    ("seam_mask", "<H"),
    ("observation", "<B"),
    ("state", "<B"),
    ("stop_reason", "<B"),
    ("valid_line_samples", "<B"),
    ("position", "<f"),
    ("gray_bus_mode", "<B"),
    ("gray_bus_healthy", "<B"),
)

OPTIONAL_DIAG_FIELDS: Sequence[Tuple[str, str]] = (
    ("gray_channel_count", "<B"),
    ("gray_adc_threshold", "<H"),
    ("gray_adc_raw", "<16H"),
)


@dataclass(frozen=True)
class FieldLayout:
    name: str
    addr: int
    size: int
    fmt: str


@dataclass(frozen=True)
class MemoryChunk:
    addr: int  # 4 字节对齐起始地址
    word_count: int  # 32-bit 字数量

    @property
    def byte_length(self) -> int:
        return self.word_count * 4


@dataclass(frozen=True)
class GraySnapshot:
    control_count: int
    last_sample_ms: int
    raw_mask: int
    line_mask: int
    selected_mask: int
    prefilter_mask: int
    seam_mask: int
    observation: int
    state: int
    stop_reason: int
    valid_line_samples: int
    position: float
    gray_bus_mode: int
    gray_bus_healthy: bool
    gray_channel_count: int = 8
    gray_adc_threshold: int = 0
    gray_adc_raw: Tuple[int, ...] = ()


def resolve_field_layouts(elf_path: Path, gdb_bin: str = "arm-none-eabi-gdb") -> Dict[str, FieldLayout]:
    """离线调用 arm-none-eabi-gdb 从 ELF 解析 g_diagnostics 各字段地址与大小。"""
    if not elf_path.is_file():
        raise FileNotFoundError(f"缺少 ELF 文件: {elf_path}（请先运行 pio run）")

    all_fields = list(DIAG_FIELDS) + list(OPTIONAL_DIAG_FIELDS)
    cmd = [gdb_bin, "-q", "-batch"]
    for name, _ in all_fields:
        cmd.extend([
            "-ex",
            f'printf "FIELD {name} 0x%08x %u\\n", '
            f'(unsigned)&g_diagnostics.{name}, (unsigned)sizeof(g_diagnostics.{name})',
        ])
    cmd.append(str(elf_path))

    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0 and not proc.stdout:
        detail = (proc.stderr or proc.stdout).strip()
        raise RuntimeError(f"GDB 解析 ELF 符号失败: {detail}")

    fmt_map = dict(all_fields)
    layouts: Dict[str, FieldLayout] = {}
    pattern = re.compile(r"^FIELD\s+(\w+)\s+(0x[0-9a-fA-F]+)\s+(\d+)$")
    for line in proc.stdout.splitlines():
        m = pattern.match(line.strip())
        if not m:
            continue
        name, addr_str, size_str = m.group(1), m.group(2), m.group(3)
        addr = int(addr_str, 16)
        size = int(size_str, 10)
        fmt = fmt_map[name]
        # 枚举与掩码在不同版本固件下可能是 1/2/4 字节，按实际 sizeof 调整无符号整数字节格式
        if fmt in ("<B", "<H") and size == 1:
            fmt = "<B"
        elif fmt in ("<B", "<H") and size == 2:
            fmt = "<H"
        elif fmt in ("<B", "<H") and size == 4:
            fmt = "<I"
        elif size != struct.calcsize(fmt):
            raise RuntimeError(
                f"字段 g_diagnostics.{name} 大小异常: sizeof={size}, 期望={struct.calcsize(fmt)}"
            )
        layouts[name] = FieldLayout(name=name, addr=addr, size=size, fmt=fmt)

    missing = [name for name, _ in DIAG_FIELDS if name not in layouts]
    if missing:
        raise RuntimeError(f"ELF 中未找到 g_diagnostics 字段: {', '.join(missing)}")
    return layouts


def build_read_chunks(layouts: Dict[str, FieldLayout], merge_gap_bytes: int = 16) -> List[MemoryChunk]:
    """将多个字段地址按 4 字节对齐并合并为最少的连续内存读取块。"""
    intervals: List[Tuple[int, int]] = []
    for f in layouts.values():
        start = f.addr & ~0x3
        end = (f.addr + f.size + 3) & ~0x3
        intervals.append((start, end))
    intervals.sort()

    merged: List[Tuple[int, int]] = []
    for start, end in intervals:
        if not merged or start > merged[-1][1] + merge_gap_bytes:
            merged.append((start, end))
        else:
            prev_start, prev_end = merged[-1]
            merged[-1] = (prev_start, max(prev_end, end))

    return [MemoryChunk(addr=s, word_count=(e - s) // 4) for s, e in merged]


class OpenOcdTclClient:
    """OpenOCD TCL RPC 客户端（端口 6666，使用 0x1a 帧定界，非侵入只读 SRAM）。"""

    DELIM = b"\x1a"

    def __init__(self, host: str = "127.0.0.1", port: int = 6666, timeout: float = 2.0) -> None:
        self.host = host
        self.port = port
        self.timeout = timeout
        self._sock: Optional[socket.socket] = None
        self._buf = bytearray()

    def connect(self) -> None:
        self.close()
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        sock.settimeout(self.timeout)
        self._sock = sock
        self._buf.clear()

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def command(self, tcl_cmd: str) -> str:
        if self._sock is None:
            raise RuntimeError("OpenOCD TCL 未连接")
        self._sock.sendall(tcl_cmd.encode("utf-8") + self.DELIM)
        while True:
            idx = self._buf.find(self.DELIM)
            if idx != -1:
                reply = bytes(self._buf[:idx])
                del self._buf[: idx + 1]
                return reply.decode("utf-8", errors="replace").strip()
            chunk = self._sock.recv(4096)
            if not chunk:
                raise ConnectionError("OpenOCD TCL 连接已断开")
            self._buf.extend(chunk)

    def read_words(self, addr: int, count: int) -> bytes:
        """读取 count 个 32-bit 小端字并返回原始字节串（不 halt CPU）。"""
        resp = self.command(f"read_memory 0x{addr:08x} 32 {count}")
        tokens = resp.split()
        if len(tokens) != count:
            raise RuntimeError(
                f"read_memory 0x{addr:08x} 返回字数不匹配: 期望 {count}, 实际 {len(tokens)} ({resp!r})"
            )
        words = [int(tok, 0) & 0xFFFFFFFF for tok in tokens]
        return struct.pack(f"<{count}I", *words)


def decode_snapshot(
    layouts: Dict[str, FieldLayout],
    chunks: Sequence[MemoryChunk],
    raw_blocks: Sequence[bytes],
) -> GraySnapshot:
    values: Dict[str, object] = {}
    for field in layouts.values():
        found = False
        for chunk, data in zip(chunks, raw_blocks):
            if chunk.addr <= field.addr and field.addr + field.size <= chunk.addr + len(data):
                offset = field.addr - chunk.addr
                unpacked = struct.unpack_from(field.fmt, data, offset)
                values[field.name] = unpacked if len(unpacked) > 1 else unpacked[0]
                found = True
                break
        if not found:
            raise RuntimeError(f"字段 {field.name} 不在已读取内存块范围内")

    ch_count = int(values.get("gray_channel_count", 0))
    if ch_count not in (8, 16):
        ch_count = 16 if layouts["raw_mask"].size >= 2 else 8
    mask_limit = (1 << ch_count) - 1

    adc_raw_obj = values.get("gray_adc_raw")
    adc_raw = tuple(int(v) & 0x0FFF for v in adc_raw_obj) if isinstance(adc_raw_obj, tuple) else ()

    return GraySnapshot(
        control_count=int(values["control_count"]),
        last_sample_ms=int(values["last_sample_ms"]),
        raw_mask=int(values["raw_mask"]) & mask_limit,
        line_mask=int(values["line_mask"]) & mask_limit,
        selected_mask=int(values["selected_mask"]) & mask_limit,
        prefilter_mask=int(values["prefilter_mask"]) & mask_limit,
        seam_mask=int(values["seam_mask"]) & mask_limit,
        observation=int(values["observation"]),
        state=int(values["state"]),
        stop_reason=int(values["stop_reason"]),
        valid_line_samples=int(values["valid_line_samples"]),
        position=float(values["position"]),
        gray_bus_mode=int(values["gray_bus_mode"]),
        gray_bus_healthy=bool(values["gray_bus_healthy"]),
        gray_channel_count=ch_count,
        gray_adc_threshold=int(values.get("gray_adc_threshold", 0)),
        gray_adc_raw=adc_raw,
    )


def format_bits(mask: int, ch_count: int = 8) -> str:
    """按 ch0(左) -> ch_{N-1}(右) 顺序格式化二进制字符串。"""
    return "".join("1" if (mask >> i) & 1 else "0" for i in range(ch_count))


def render_sensor_row(
    label: str,
    mask: int,
    use_color: bool,
    on_color: str = "\033[1;92m",
    off_color: str = "\033[2;37m",
    ch_count: int = 8,
) -> str:
    reset = "\033[0m" if use_color else ""
    c_on = on_color if use_color else ""
    c_off = off_color if use_color else ""
    cells = []
    compact = ch_count > 8
    for i in range(ch_count):
        bit = (mask >> i) & 1
        if compact:
            cells.append(f"{c_on}██{reset}" if bit else f"{c_off}··{reset}")
        else:
            cells.append(f"{c_on} ██ {reset}" if bit else f"{c_off} ·· {reset}")
    bits_str = format_bits(mask, ch_count)
    mask_limit = (1 << ch_count) - 1
    popcount = bin(mask & mask_limit).count("1")
    hex_digits = 4 if ch_count > 8 else 2
    return f"{label:<13} |{'|'.join(cells)}|  0x{mask:0{hex_digits}X}  [{bits_str}] ({popcount})"


def render_position_bar(position: float, observation: int, use_color: bool) -> str:
    width = 43  # -7.0 .. 0.0 .. +7.0，中点 index = 21
    mid = width // 2
    chars = ["─"] * width
    chars[0] = "├"
    chars[mid] = "┼"
    chars[-1] = "┤"

    if observation == 0:  # GRAY_VALID
        clamped = max(-7.0, min(7.0, position))
        idx = int(round((clamped + 7.0) / 14.0 * (width - 1)))
        marker = "◆"
        if use_color:
            chars[idx] = f"\033[1;96m{marker}\033[0m"
        else:
            chars[idx] = marker

    return f"位置标尺     L -7 [{''.join(chars)}] +7 R"


def render_dashboard(
    snap: GraySnapshot,
    elf_path: Path,
    fps: float,
    stalled: bool,
    use_color: bool,
) -> str:
    reset = "\033[0m" if use_color else ""
    bold = "\033[1m" if use_color else ""
    green = "\033[1;92m" if use_color else ""
    yellow = "\033[1;93m" if use_color else ""
    red = "\033[1;91m" if use_color else ""
    cyan = "\033[1;96m" if use_color else ""
    dim = "\033[2m" if use_color else ""

    obs_name = GRAY_KIND_NAMES.get(snap.observation, f"UNKNOWN({snap.observation})")
    state_name = LINE_STATE_NAMES.get(snap.state, f"UNKNOWN({snap.state})")
    stop_name = STOP_REASON_NAMES.get(snap.stop_reason, f"UNKNOWN({snap.stop_reason})")
    bus_name = GRAY_BUS_MODE_NAMES.get(snap.gray_bus_mode, f"MODE({snap.gray_bus_mode})")

    obs_color = green if snap.observation == 0 else (yellow if snap.observation == 2 else red)
    health_text = f"{green}OK{reset}" if snap.gray_bus_healthy else f"{red}ERR{reset}"
    stall_warn = f"  {red}[CONTROL STALLED / HALTED?]{reset}" if stalled else ""

    ch_count = snap.gray_channel_count
    if ch_count > 8:
        header_ch = "|".join(f"{i:02d}" for i in range(ch_count))
        bits_label = f"[00..{ch_count - 1:02d}]"
        sep = "-" * 96
    else:
        header_ch = "|".join(f" S{i} " for i in range(ch_count))
        bits_label = "[S0....S7]"
        sep = "-" * 78

    lines = [
        f"{bold}STM32 灰度传感器 DAP 实时监视器（只读 / 非侵入，{ch_count} 路）{reset}   {dim}Ctrl-C 退出{reset}",
        f"{dim}ELF: {elf_path}{reset}",
        sep,
        (
            f"控制帧: {cyan}{snap.control_count:<8d}{reset} "
            f"时基: {snap.last_sample_ms:>8d} ms   "
            f"刷新: {fps:4.1f} Hz   "
            f"总线: {bold}{bus_name}{reset} ({health_text}){stall_warn}"
        ),
        (
            f"状态:   {bold}{state_name:<10s}{reset} "
            f"停车原因: {stop_name:<14s} "
            f"观测: {obs_color}{obs_name:<9s}{reset} "
            f"连续有效: {snap.valid_line_samples}"
        ),
        sep,
        f"通道 (左->右) |{header_ch}|  HEX     {bits_label} (路数)",
    ]
    if ch_count == 8:
        weight_ch = "|".join(f"{w:+3d} " for w in SENSOR_WEIGHTS)
        lines.append(f"权重          |{weight_ch}|")
    lines.extend([
        render_sensor_row("line_mask", snap.line_mask, use_color, on_color=green, ch_count=ch_count),
        render_sensor_row("raw_mask", snap.raw_mask, use_color, on_color=yellow, ch_count=ch_count),
        render_sensor_row("selected", snap.selected_mask, use_color, on_color=cyan, ch_count=ch_count),
    ])

    if snap.prefilter_mask != snap.line_mask or snap.seam_mask != 0:
        lines.append(render_sensor_row("prefilter", snap.prefilter_mask, use_color, on_color=dim, ch_count=ch_count))
        lines.append(render_sensor_row("seam_mask", snap.seam_mask, use_color, on_color=red, ch_count=ch_count))

    if snap.gray_bus_mode == 3 and snap.gray_adc_raw:
        vals = snap.gray_adc_raw[:ch_count]
        adc_min = min(vals)
        adc_max = max(vals)
        mid = (adc_min + adc_max) // 2
        row0 = " ".join(f"{i:02d}:{vals[i]:4d}" for i in range(0, min(8, len(vals))))
        row1 = " ".join(f"{i:02d}:{vals[i]:4d}" for i in range(8, len(vals)))
        lines.append(sep)
        lines.append(
            f"ADC 原始值    阈值={snap.gray_adc_threshold}  "
            f"min={adc_min}  max={adc_max}  建议中值={mid}"
        )
        lines.append(f"  00..07: {row0}")
        if row1:
            lines.append(f"  08..15: {row1}")

    lines.extend([
        sep,
        render_position_bar(snap.position, snap.observation, use_color),
        (
            f"位置误差:    {bold}{snap.position:+6.2f}{reset}  "
            f"{dim}(负=线在左, 正=线在右; line_mask: 1=目标线; raw_mask: 0=白/1=黑){reset}"
        ),
    ])
    return "\n".join(lines)


def render_stream_line(snap: GraySnapshot) -> str:
    obs_name = GRAY_KIND_NAMES.get(snap.observation, str(snap.observation))
    state_name = LINE_STATE_NAMES.get(snap.state, str(snap.state))
    bus_name = GRAY_BUS_MODE_NAMES.get(snap.gray_bus_mode, str(snap.gray_bus_mode))
    ch_count = snap.gray_channel_count
    hex_digits = 4 if ch_count > 8 else 2
    return (
        f"cnt={snap.control_count:<8d} t={snap.last_sample_ms:>8d}ms "
        f"line=0x{snap.line_mask:0{hex_digits}X}[{format_bits(snap.line_mask, ch_count)}] "
        f"raw=0x{snap.raw_mask:0{hex_digits}X}[{format_bits(snap.raw_mask, ch_count)}] "
        f"sel=0x{snap.selected_mask:0{hex_digits}X} "
        f"obs={obs_name:<9s} pos={snap.position:+6.2f} "
        f"bus={bus_name}/{'OK' if snap.gray_bus_healthy else 'ERR'} "
        f"state={state_name}"
    )


def start_managed_openocd(
    tcl_port: int,
    adapter_speed: int,
    log_path: Path,
    skip_free_dap_check: bool = False,
) -> subprocess.Popen:
    """启动受管的 OpenOCD 进程（仅开启 TCL 端口，500 kHz 默认速率，不复位不 halt）。"""
    if not skip_free_dap_check:
        free_dap = ROOT_DIR / "tools/free_dap.sh"
        if free_dap.is_file():
            chk = subprocess.run(
                ["sh", str(free_dap), "--check"],
                cwd=str(ROOT_DIR),
                capture_output=True,
                text=True,
                check=False,
            )
            if chk.returncode != 0:
                raise RuntimeError(
                    "CMSIS-DAP 不可用或被占用，请先运行: sh tools/free_dap.sh"
                )

    log_file = open(log_path, "w", encoding="utf-8")
    cmd = [
        "openocd",
        "-f",
        "interface/cmsis-dap.cfg",
        "-f",
        "target/stm32f1x.cfg",
        "-c",
        f"adapter speed {adapter_speed}",
        "-c",
        f"tcl_port {tcl_port}",
        "-c",
        "telnet_port disabled",
        "-c",
        "gdb_port disabled",
    ]
    proc = subprocess.Popen(cmd, stdout=log_file, stderr=subprocess.STDOUT)
    log_file.close()

    deadline = time.monotonic() + 10.0
    ready_marker = f"Listening on port {tcl_port} for tcl connections"
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            tail = _tail_file(log_path, 12)
            raise RuntimeError(f"OpenOCD 启动失败 (exit={proc.returncode}):\n{tail}")
        try:
            text = log_path.read_text(encoding="utf-8", errors="replace")
            if ready_marker in text:
                return proc
        except OSError:
            pass
        time.sleep(0.1)

    proc.terminate()
    try:
        proc.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        proc.kill()
    tail = _tail_file(log_path, 12)
    raise RuntimeError(f"等待 OpenOCD TCL 端口 {tcl_port} 超时:\n{tail}")


def _tail_file(path: Path, lines: int) -> str:
    try:
        content = path.read_text(encoding="utf-8", errors="replace").splitlines()
        return "\n".join(content[-lines:])
    except OSError:
        return ""


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="通过 CMSIS-DAP + OpenOCD 实时读取并显示 STM32 灰度传感器数据（只读、不 halt）"
    )
    parser.add_argument(
        "--elf",
        type=Path,
        default=DEFAULT_ELF,
        help=f"固件 ELF 路径（默认: {DEFAULT_ELF}）",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=20.0,
        help="刷新频率 Hz（默认: 20）",
    )
    parser.add_argument(
        "--speed",
        type=int,
        default=500,
        help="SWD 适配器速率 kHz（默认: 500，与 read_imu_state.sh 一致）",
    )
    parser.add_argument(
        "--tcl-port",
        type=int,
        default=6666,
        help="OpenOCD TCL RPC 端口（默认: 6666）",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="OpenOCD TCL 主机地址（默认: 127.0.0.1）",
    )
    parser.add_argument(
        "--attach",
        action="store_true",
        help="直接连接已运行的 OpenOCD TCL 端口，不自行启停 OpenOCD",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="仅读取并显示一帧后退出",
    )
    parser.add_argument(
        "--stream",
        action="store_true",
        help="逐行滚动打印（无 ANSI 清屏，适合重定向日志）",
    )
    parser.add_argument(
        "--no-color",
        action="store_true",
        help="关闭 ANSI 颜色输出",
    )
    parser.add_argument(
        "--skip-dap-check",
        action="store_true",
        help="跳过启动前的 free_dap.sh --check 检查",
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    if args.rate <= 0:
        print("错误: --rate 必须大于 0", file=sys.stderr)
        return 2

    try:
        layouts = resolve_field_layouts(args.elf)
    except Exception as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1

    chunks = build_read_chunks(layouts)
    use_color = (not args.no_color) and sys.stdout.isatty() and (not args.stream)
    interactive_panel = (not args.stream) and (not args.once) and sys.stdout.isatty()

    ocd_proc: Optional[subprocess.Popen] = None
    client = OpenOcdTclClient(host=args.host, port=args.tcl_port)
    stop_flag = False

    def _handle_sig(signum: int, _frame: object) -> None:
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    try:
        if not args.attach:
            log_path = Path(os.environ.get("TMPDIR", "/tmp")) / "car_watch_gray_ocd.log"
            ocd_proc = start_managed_openocd(
                tcl_port=args.tcl_port,
                adapter_speed=args.speed,
                log_path=log_path,
                skip_free_dap_check=args.skip_dap_check,
            )

        client.connect()
        period = 1.0 / args.rate
        last_cnt: Optional[int] = None
        same_cnt_streak = 0
        last_frame_t = time.monotonic()
        ema_fps = args.rate

        if interactive_panel:
            sys.stdout.write("\033[?25l\033[2J\033[H")
            sys.stdout.flush()

        while not stop_flag:
            t0 = time.monotonic()
            raw_blocks = [client.read_words(c.addr, c.word_count) for c in chunks]
            snap = decode_snapshot(layouts, chunks, raw_blocks)

            now = time.monotonic()
            dt = now - last_frame_t
            last_frame_t = now
            if dt > 0:
                inst_fps = 1.0 / dt
                ema_fps = 0.25 * inst_fps + 0.75 * ema_fps

            if last_cnt is not None and snap.control_count == last_cnt:
                same_cnt_streak += 1
            else:
                same_cnt_streak = 0
            last_cnt = snap.control_count
            stalled = same_cnt_streak >= max(5, int(args.rate * 0.5))

            if args.stream:
                print(render_stream_line(snap), flush=True)
            elif args.once:
                print(render_dashboard(snap, args.elf, args.rate, False, use_color))
                break
            else:
                panel = render_dashboard(snap, args.elf, ema_fps, stalled, use_color)
                if interactive_panel:
                    # 原地回到左上角并清除每行尾部残留，避免整屏闪烁
                    out = "\033[H" + "\n".join(line + "\033[K" for line in panel.splitlines()) + "\033[J"
                    sys.stdout.write(out)
                    sys.stdout.flush()
                else:
                    print(panel, flush=True)
                    print("", flush=True)

            elapsed = time.monotonic() - t0
            sleep_s = period - elapsed
            if sleep_s > 0:
                time.sleep(sleep_s)

        return 0
    except Exception as exc:
        print(f"\n错误: {exc}", file=sys.stderr)
        return 1
    finally:
        if interactive_panel:
            sys.stdout.write("\033[?25h\n")
            sys.stdout.flush()
        client.close()
        if ocd_proc is not None and ocd_proc.poll() is None:
            ocd_proc.terminate()
            try:
                ocd_proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                ocd_proc.kill()


if __name__ == "__main__":
    raise SystemExit(main())
