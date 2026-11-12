"""Read stopped SRAM in short halt windows; never freeze the watchdog or reset.
Trace/stop state is frozen by firmware. Live counters span several sample times.
"""
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import time

folder = Path(__file__).resolve().parent
project = folder.parents[2]
elf = folder / 'read-time.elf'
gdb = shutil.which('arm-none-eabi-gdb')
ocd = shutil.which('openocd')
assert gdb and ocd and elf.exists()
commands = ['set confirm off', 'set pagination off', 'set width 0',
            'target extended-remote :3333', 'monitor halt',
            'printf "=== STBY ODR before read ===\\n"',
            'x/wx 0x40010c0c',
            'if ((*(unsigned int*)0x40010c0c) & 32) != 0',
            'monitor resume', 'detach', 'quit 2', 'end',
            'p g_diagnostics.state', 'p g_diagnostics.stop_reason',
            'p g_diagnostics.control_count', 'monitor resume']
# 2 KiB per halt, resuming between chunks so the 640 ms IWDG remains live.
for offset in range(0, 12288, 2048):
    start = 0x20000000 + offset
    commands += ['monitor sleep 25', 'monitor halt',
                 'dump binary memory ' + str(folder / ('ram-' + str(offset) + '.bin')) +
                 ' ' + hex(start) + ' ' + hex(start + 2048), 'monitor resume']
commands += ['p g_diagnostics.state', 'p g_diagnostics.stop_reason',
             'p g_diagnostics.control_count', 'x/wx 0x40010c0c',
             'monitor resume', 'detach', 'quit']
(folder / 'read.gdb').write_text('\n'.join(commands) + '\n')
with (folder / 'openocd.log').open('w') as log:
    proc = subprocess.Popen([ocd, '-f', 'interface/cmsis-dap.cfg', '-f',
                             'target/stm32f1x.cfg', '-c', 'adapter speed 500'],
                            stdout=log, stderr=subprocess.STDOUT, cwd=project)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError('OpenOCD exited: ' + (folder / 'openocd.log').read_text())
            if 'Listening on port 3333' in (folder / 'openocd.log').read_text():
                break
            time.sleep(.05)
        else:
            raise TimeoutError('OpenOCD not ready')
        with (folder / 'capture.log').open('w') as output:
            result = subprocess.run([gdb, '-q', '-batch', '-x', str(folder / 'read.gdb'), str(elf)],
                                    cwd=project, stdout=output, stderr=subprocess.STDOUT, timeout=15)
        print((folder / 'capture.log').read_text(), flush=True)
        result.check_returncode()
    finally:
        try:
            with socket.create_connection(('127.0.0.1', 4444), timeout=1) as control:
                control.sendall(b'resume\nshutdown\n')
        except OSError:
            pass
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
ram = b''.join((folder / ('ram-' + str(offset) + '.bin')).read_bytes()
               for offset in range(0, 12288, 2048))
assert len(ram) == 12288
(folder / 'ram.bin').write_bytes(ram)
# Host-only ELF core: no target writes. A load segment lets GDB decode SRAM
# using the exact read-time ELF, without reconnecting to the microcontroller.
header = struct.pack('<16sHHIIIIIHHHHHH', b'\x7fELF\x01\x01\x01' + bytes(9),
                     4, 40, 1, 0, 52, 0, 0x05000000, 52, 32, 1, 0, 0, 0)
segment = struct.pack('<IIIIIIII', 1, 256, 0x20000000, 0x20000000,
                      len(ram), len(ram), 6, 4)
(folder / 'ram.core').write_bytes((header + segment).ljust(256, b'\0') + ram)
print('Saved 12 KiB SRAM; OpenOCD closed. No flash reads, reset, writes, or START.', flush=True)
