"""Expose the repository's actual C driver simulator as a local serial PTY."""
import os
from pathlib import Path
import select
import subprocess
import threading
import tty


class SimulatorLink:
    def __init__(self):
        binary = Path(__file__).resolve().parents[1] / 'build/host/simulator'
        if not binary.is_file():
            raise RuntimeError('缺少仿真程序，请先在工程根目录执行 make build')
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.port = os.ttyname(self.slave)
        try:
            self.process = subprocess.Popen([str(binary)], stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        except Exception:
            os.close(self.master)
            os.close(self.slave)
            raise
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self._bridge, name='mimic-simulator', daemon=True)
        self.thread.start()

    def _bridge(self):
        try:
            while not self.stopped.is_set():
                ready, _, _ = select.select([self.master, self.process.stdout], [], [], 0.05)
                for source in ready:
                    fd = source if isinstance(source, int) else source.fileno()
                    data = os.read(fd, 4096)
                    if not data:
                        return
                    destination = self.process.stdin.fileno() if source == self.master else self.master
                    while data:
                        sent = os.write(destination, data)
                        data = data[sent:]
        except (OSError, ValueError):
            pass

    def close(self):
        if self.stopped.is_set():
            return
        self.stopped.set()
        self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=2)
        self.thread.join(timeout=1)
        self.process.stdin.close()
        self.process.stdout.close()
        os.close(self.master)
        os.close(self.slave)
