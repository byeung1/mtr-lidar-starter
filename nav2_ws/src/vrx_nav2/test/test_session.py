"""Supervisor must reject overlap and clean descendants on terminal termination."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import pytest

SESSION = Path(__file__).resolve().parents[3] / 'session.py'


def running(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().split(') ')[1][0] != 'Z'
    except FileNotFoundError:
        return False


@pytest.mark.parametrize('stop_signal', [signal.SIGTERM, signal.SIGHUP])
def test_session_excludes_duplicates_and_cleans_descendants(tmp_path, stop_signal):
    marker = tmp_path / 'grandchild.pid'
    env = dict(os.environ, GZ_PARTITION='session-test-'+uuid.uuid4().hex)
    code = ('import subprocess,sys,time,pathlib; '
            'p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"]); '
            f'pathlib.Path({str(marker)!r}).write_text(str(p.pid));time.sleep(60)')
    first = subprocess.Popen([sys.executable, str(SESSION), sys.executable, '-c', code],
                             env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    grandchild = None
    try:
        end = time.monotonic()+5
        while not marker.exists() and time.monotonic() < end:
            time.sleep(.02)
        assert marker.exists()
        grandchild = int(marker.read_text())
        second = subprocess.run([sys.executable, str(SESSION), sys.executable, '-c', 'pass'],
                                env=env, capture_output=True, text=True, timeout=3)
        assert second.returncode != 0
        assert 'Another navigation session' in second.stderr
        first.send_signal(stop_signal)
        first.wait(timeout=12)
        end = time.monotonic()+2
        while running(grandchild) and time.monotonic() < end:
            time.sleep(.02)
        assert not running(grandchild)
    finally:
        if first.poll() is None:
            first.kill()
            first.wait()
        if grandchild and running(grandchild):
            os.kill(grandchild, signal.SIGKILL)
