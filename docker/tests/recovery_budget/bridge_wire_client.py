"""Transport private fixture commands to a real bridge subprocess."""

import json
import os
from pathlib import Path
import select
import subprocess
import sys
import threading
import time


class BridgeWireClient:
    def __init__(self, log_path):
        self._lock = threading.Lock()
        # Keep the bridge's FakeAmcl and DDS topics out of the navigator graph.
        probe = Path(__file__).with_name('bridge_wire_probe.py')
        command = [sys.executable, '-u', str(probe)]
        with log_path.open('w') as log:
            self._process = subprocess.Popen(
                command, stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=log,
                env={**os.environ, 'ROS_DOMAIN_ID': str(int(os.environ['ROS_DOMAIN_ID']) + 1)})
        try:
            assert self._read(timeout=20.) == {'ready': True}
        except BaseException:
            self.close()
            raise

    def _read(self, timeout):
        fd = self._process.stdout.fileno()
        deadline = time.monotonic() + timeout
        response = bytearray()
        while not response.endswith(b'\n'):
            remaining = deadline - time.monotonic()
            assert remaining > 0 and select.select([fd], [], [], remaining)[0], (
                'bridge wire probe did not finish its response')
            chunk = os.read(fd, 4096)
            assert chunk, 'bridge wire probe exited without replying'
            response.extend(chunk)
            assert len(response) <= 262144, 'bridge wire probe response too large'
        return json.loads(response)

    def request(self, *request):
        with self._lock:
            self._process.stdin.write((json.dumps(request) + '\n').encode('ascii'))
            self._process.stdin.flush()
            return self._read(timeout=5.)

    def close(self):
        with self._lock:
            self._process.stdin.close()
            try:
                code = self._process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()
                return False
            finally:
                self._process.stdout.close()
            return code == 0
