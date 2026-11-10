# 2026-11-10 DAP 无法烧录：探针已枚举但字符串描述符 stall

## 结论

不是端口/进程占用，也不是 openocd 配置问题。CMSIS-DAP 探针在 USB 层已枚举（`ioreg` 可见），
但 libusb 对 EP0 的三类字符串请求全部失败（`Pipe error`），OpenOCD 因此匹配不到设备。

## 现场证据（只读，未烧录、未复位、未操作电机）

- `ps` 无 openocd/pyocd/gdb 进程；3333/4444/6666 端口全部空闲 ⇒ 排除残留占用。
- `ioreg`：`CMSIS-DAP`，VID:PID `0x0d28:0x0204`，bcdDevice `0x0202`，serial `CH570RF0002`，
  vendor string `WCH`，位置 `18022400`，挂在 `VIA Labs USB2.0 Hub` 之后（上一级还有 `USB3.0 Hub`）。
- 接口 `bInterfaceClass=255`、`bNumEndpoints=2`、单 vendor 接口 ⇒ DAPLink v2（usb_bulk）。无 CDC，故 `/dev` 无串口节点。
- `system_profiler SPUSBDataType` 完全不列出该设备（只 `ioreg` 有缓存字符串）。
- OpenOCD 0.12.0（homebrew）`-d3` 逐条：
  - `could not read serial number for device 0x0d28:0x0204: Pipe error`
  - `could not read product string for device 0x0d28:0x0204: Pipe error`
  - `could not read interface string 4 for device 0x0d28:0x0204: Pipe error`
  - `unable to find a matching CMSIS-DAP device`
- 失败与后端/速度/序列号无关，均复现：`cmsis_dap_backend usb_bulk`、`hid`（无 HID 接口，预期）、
  `adapter speed 500/1000`、`adapter serial CH570RF0002`。
- `pio device list` 只看到 debug-console 与 Bluetooth 端口（CMSIS-DAP 本就不是串口，符合预期）。

## 判定

设备对 EP0 控制传输（GET_DESCRIPTOR string）已经不响应，属探针固件/USB 链路状态，
而非主机端软件。IOKit 里仍有枚举时的字符串缓存，说明是**枚举之后**才失效。
典型成因：探针供电不足（两级 hub 扩展坞）、线材接触/非数据线、目标板 3.3V/5V 侧短路或过流、
或 WCH-Link/DAPLink 固件在上一轮烧录后进入异常状态。

## 排查顺序

1. 拔插探针（等 3-5 s），直插 Mac 的 USB 口，绕开 hub/扩展坞；再 `sh tools/free_dap.sh --check`。
2. 换数据线。
3. 断开目标板 3.3V/5V 排针，仅探针供电，排除目标侧短路/过流。
4. 换 USB 口/另一台电脑：换口即好 = hub 或供电问题；所有口都这样 = 探针固件异常（恢复固件或换探针）。
5. 探针 ready（`Interface ready`）后再 `pio run -t upload`。
   `platformio.ini` 为 `upload_protocol = cmsis-dap` / `debug_tool = cmsis-dap`，走同一支 OpenOCD。

## 本轮改动

- `tools/free_dap.sh`：`verify_probe()` 新增 `Pipe error` / `could not read ... string` 分支，
  直接输出上述判定与 4 步排查（退出码 5），不再笼统报“检查 USB 线”。
- 固件源码、路径表、控制参数未改；未烧录、未复位、未写内存、未操作电机。
