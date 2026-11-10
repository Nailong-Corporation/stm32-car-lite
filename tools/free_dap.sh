#!/bin/sh
# 释放被残留调试进程占用的 CMSIS-DAP 探针（以及 3333/4444/6666 三个 OpenOCD 端口）。
#
# 用法：
#   sh tools/free_dap.sh            列出占用者 -> 结束残留会话 -> 验证端口与探针
#   sh tools/free_dap.sh --dry-run  只列出占用者，不做任何结束动作
#   sh tools/free_dap.sh --check    只验证探针能否打开（不改动任何进程）
#
# 只结束 openocd / pyocd / gdb-server 这类主机端调试进程，不会 connect target、不会
# reset/halt/写内存/烧录；验证探针时用 --check 的 openocd 只开 adapter、不带 target cfg。
#
# CMSIS-DAP 是 USB HID/libusb 设备，lsof 看不到“设备被占用”，占用者是持有 libusb 句柄的
# openocd：它同时会监听 gdb 3333、telnet 4444、tcl 6666。设备被独占时新会话的典型报错是
# “stlink_usb_usb_open(): open failed” / “CMSIS-DAP: unable to open...” / 探针 open 超时。

set -u

DAP_PORTS="3333 4444 6666"   # 3333=gdb 4444=telnet 6666=tcl
SERIAL_HINT="${DAP_SERIAL:-}"   # 可选：只检查某个探针序列号，如 CH570RF0002

MODE=kill
case "${1:-}" in
  ""|--kill|kill)          MODE=kill ;;
  --dry-run|dry-run|dry)   MODE=dry ;;
  --check|check)           MODE=check ;;
  -h|--help|help)          sed -n '2,16p' "$0"; exit 0 ;;
  *) echo "未知参数: $1（可用: --dry-run | --check）" >&2; exit 2 ;;
esac

say() { printf '%s\n' "$*"; }
hr()  { say '------------------------------------------------------------'; }

port_pids() {
  # 每个端口的监听 pid（无占用则空）
  for p in $DAP_PORTS; do
    lsof -nP -iTCP:"$p" -sTCP:LISTEN -t 2>/dev/null || true
  done | sort -u
}

dbg_pids() {
  # 所有主机端调试进程：openocd / pyocd / openocd 派生的 gdb server
  ps -Ao pid=,command= 2>/dev/null \
    | grep -E '(^|[ /])(openocd|pyocd)( |$)|openocd.*-c' \
    | grep -v grep \
    | awk '{print $1}' || true
}

print_holder() {
  pid="$1"
  ps -p "$pid" -o pid=,ppid=,stat=,etime=,command= 2>/dev/null | sed 's/^/  /' || true
}

verify_probe() {
  if ! command -v openocd >/dev/null 2>&1; then
    say "openocd 不在 PATH，跳过探针验证。"
    return 0
  fi
  log="$(mktemp "${TMPDIR:-/tmp}/free_dap.XXXXXX")"
  # 只开 adapter（不带 target cfg）：不 halt/reset/读写目标，仅验证 USB 探针能否独占打开。
  if command -v timeout >/dev/null 2>&1; then
    timeout 20 openocd -f interface/cmsis-dap.cfg -c "transport select swd" \
      -c "adapter speed 1000" -c init -c shutdown >"$log" 2>&1
  else
    openocd -f interface/cmsis-dap.cfg -c "transport select swd" \
      -c "adapter speed 1000" -c init -c shutdown >"$log" 2>&1
  fi
  rc=$?
  grep -E 'Using CMSIS-DAP|CMSIS-DAP: (Interface ready|SWD supported|Serial#)|Interface Initialised|^Info : clock speed|Error|Warn' "$log" \
    | sed 's/^/  /' || true
  if grep -q 'Interface ready' "$log"; then
    if [ -n "$SERIAL_HINT" ] && ! grep -q "$SERIAL_HINT" "$log"; then
      say "探针可打开，但序列号不是 ${SERIAL_HINT}（当前接的可能是另一个探针）。"
      rm -f "$log"; return 3
    fi
    say "OK：探针可正常打开（SWD，rc=${rc}）。"
    rm -f "$log"; return 0
  fi
  if grep -q 'Pipe error' "$log" \
     || grep -qE 'could not read (product|serial|interface) string' "$log"; then
    # 设备已枚举（vid/pid 可读）但 EP0 的字符串描述符请求被 stall：不是端口占用，
    # 而是探针固件/USB 链路在枚举后不再响应控制传输（供电不足、hub、固件异常）。
    say "FAIL：探针已枚举，但 USB 字符串描述符请求被 stall（Pipe error）。"
    say "      这不是端口/进程占用；设备在，只是探针不再响应控制传输。依次排查："
    say "      1) 拔插探针（等 3-5 s），并直插 Mac 的 USB 口，绕开 hub/扩展坞；"
    say "      2) 换一根数据线（排除纯充电线/接触不良）；"
    say "      3) 断开目标板 3.3V/5V 排针，只用探针供电，排除目标侧短路/过流拖垮探针；"
    say "      4) 换 USB 口/另一台电脑：换口即正常=hub 或供电问题，"
    say "         所有口都这样=探针固件异常，需恢复 DAPLink/WCH-Link 固件或换探针。"
    rm -f "$log"; return 5
  fi
  if grep -qE 'unable to open|open failed|LIBUSB|device is busy|busy' "$log"; then
    say "FAIL：探针仍被占用（设备打开失败）。若端口已空闲，通常是 USB 层残留："
    say "      拔插探针 / 换 USB 口，或用另一个用户态进程（pyocd、gdb、IDE 调试器）在占用。"
  else
    say "FAIL：探针没有进入 ready 状态。检查 USB 线、探针供电、是否插错口。"
  fi
  rm -f "$log"; return 4
}

hr
say "当前调试进程 / DAP 端口占用（3333 gdb, 4444 telnet, 6666 tcl）"
hr
holders="$(port_pids)"
all_dbg="$(dbg_pids)"
if [ -z "$holders" ] && [ -z "$all_dbg" ]; then
  say "  没有 openocd/pyocd 进程，$DAP_PORTS 端口都空闲。"
else
  for p in $DAP_PORTS; do
    pids="$(lsof -nP -iTCP:"$p" -sTCP:LISTEN -t 2>/dev/null | sort -u || true)"
    if [ -n "$pids" ]; then
      say "端口 ${p}："
      for pid in $pids; do print_holder "$pid"; done
    else
      say "端口 ${p}：空闲"
    fi
  done
  if [ -n "$all_dbg" ]; then
    say "其它调试进程（未监听端口也算）："
    for pid in $all_dbg; do print_holder "$pid"; done
  fi
fi

if [ "$MODE" = check ]; then
  hr; verify_probe; exit $?
fi

if [ -z "$holders" ] && [ -z "$all_dbg" ]; then
  say "无需结束任何进程。"
  hr
  verify_probe
  exit $?
fi

if [ "$MODE" = dry ]; then
  say "--dry-run：以上进程均未结束。去掉 --dry-run 才会 kill。"
  exit 0
fi

# 结束：先 TERM，给 3 s 收尾，仍活着再 KILL。
targets="$( { printf '%s\n' "$holders"; printf '%s\n' "$all_dbg"; } | sort -u | tr '\n' ' ' )"
say "结束进程：$targets"
for pid in $targets; do kill -TERM "$pid" 2>/dev/null || true; done
i=0
while [ $i -lt 6 ]; do
  alive=0
  for pid in $targets; do kill -0 "$pid" 2>/dev/null && alive=1; done
  [ $alive -eq 0 ] && break
  sleep 0.5; i=$((i + 1))
done
for pid in $targets; do
  if kill -0 "$pid" 2>/dev/null; then
    say "  pid $pid 仍存活，发 SIGKILL"
    kill -KILL "$pid" 2>/dev/null || true
  fi
done
sleep 1

hr
say "结束后的端口状态"
hr
still=""
for p in $DAP_PORTS; do
  pids="$(lsof -nP -iTCP:"$p" -sTCP:LISTEN -t 2>/dev/null | sort -u || true)"
  if [ -n "$pids" ]; then
    say "端口 $p 仍被占用：${pids}（可能不是 openocd，需要手工确认）"
    still=1
  else
    say "端口 ${p}：空闲"
  fi
done
left="$(dbg_pids)"
[ -n "$left" ] || say "剩余 openocd/pyocd：无"
[ -n "$left" ] && still=1

hr
verify_probe
rc=$?

if [ -n "$still" ]; then
  say "注意：仍有进程/端口未释放。用 --dry-run 看清单，或手工 kill 非 openocd 的占用者。"
  [ $rc -eq 0 ] && rc=1
fi
exit $rc
