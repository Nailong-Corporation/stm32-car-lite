"""Bounded, managed read of only the action function's 528-byte region."""
from pathlib import Path
import shutil
import socket
import subprocess
import time

folder = Path(__file__).resolve().parent
with (folder / 'action-openocd.log').open('w') as log:
    proc = subprocess.Popen([shutil.which('openocd'), '-f', 'interface/cmsis-dap.cfg',
                             '-f', 'target/stm32f1x.cfg', '-c', 'adapter speed 500'],
                            stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError('OpenOCD exited')
            if 'Listening on port 3333' in (folder / 'action-openocd.log').read_text():
                break
            time.sleep(.05)
        else:
            raise TimeoutError('OpenOCD not ready')
        with (folder / 'action-capture.log').open('w') as output:
            result = subprocess.run([shutil.which('arm-none-eabi-gdb'), '-q', '-batch',
                                     '-x', str(folder / 'read-action.gdb'),
                                     str(folder / 'read-time.elf')],
                                    stdout=output, stderr=subprocess.STDOUT, timeout=10)
        print((folder / 'action-capture.log').read_text(), flush=True)
        result.check_returncode()
    finally:
        try:
            with socket.create_connection(('127.0.0.1', 4444), timeout=1) as control:
                control.sendall(b'if {[stm32f1x.cpu curstate] eq "halted"} {resume}\nshutdown\n')
        except OSError:
            pass
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=2)
