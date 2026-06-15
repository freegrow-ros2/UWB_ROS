"""모드 노드(팔로우/군집)를 subprocess로 실행/중지하고 stdout을 모은다.

GUI 모드 탭에서 `ros2 launch ...` 를 띄울 때 사용한다. 드라이버(하드웨어 연결)는
사용자가 외부 터미널에서 직접 띄우고, 여기서는 모드 전용 노드만 관리한다.

종료는 SIGINT(launch가 자식 노드까지 정상 종료하도록)를 먼저 보내고,
유예 후에도 살아있으면 SIGTERM/kill 한다. 자식 프로세스 그룹을 분리(setsid)해
launch 트리 전체를 한 번에 신호 보낼 수 있게 한다.
"""

import os
import signal
import subprocess
import threading
import time
from collections import deque


class ManagedProcess:
    """단일 subprocess 래퍼 — stdout을 ring buffer에 모은다."""

    def __init__(self, cmd, max_lines=400):
        self.cmd = cmd
        self._lines = deque(maxlen=max_lines)
        self._lock = threading.Lock()
        self._proc = None
        self._reader = None

    def start(self):
        if self.is_running():
            return
        self._lines.clear()
        # 새 프로세스 그룹으로 — 종료 시 그룹 전체에 신호
        self._proc = subprocess.Popen(
            self.cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=1,
            universal_newlines=True,
            preexec_fn=os.setsid,
        )
        self._append(f'$ {" ".join(self.cmd)}')
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self):
        try:
            for line in self._proc.stdout:
                self._append(line.rstrip('\n'))
        except Exception:
            pass

    def _append(self, text):
        with self._lock:
            self._lines.append(text)

    def is_running(self):
        return self._proc is not None and self._proc.poll() is None

    def stop(self, grace=4.0):
        if self._proc is None:
            return
        if self._proc.poll() is None:
            try:
                os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            deadline = time.time() + grace
            while time.time() < deadline and self._proc.poll() is None:
                time.sleep(0.1)
            if self._proc.poll() is None:
                try:
                    os.killpg(os.getpgid(self._proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self._append('[프로세스 종료됨]')

    def text(self):
        with self._lock:
            return '\n'.join(self._lines)
