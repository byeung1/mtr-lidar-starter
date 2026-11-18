"""Own one launch process group and clean up descendants even if ros2 exits first."""
import argparse
import fcntl
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

p=argparse.ArgumentParser()
p.add_argument('--seconds', type=float, default=0)
p.add_argument('command', nargs=argparse.REMAINDER)
a=p.parse_args()
if not a.command:p.error('command required')

# Keep the lock in the supervisor, including during descendant cleanup.
key = f'{os.getuid()}:{os.environ.get("ROS_DOMAIN_ID", "0")}:{os.environ.get("GZ_PARTITION", "")}'
lock_path = Path(tempfile.gettempdir()) / ('vrx-nav2-session-'+hashlib.sha256(key.encode()).hexdigest()[:16]+'.lock')
lock = lock_path.open('a')
try:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    sys.exit('Another navigation session is running. Stop its Terminal 1 and wait for shutdown before restarting.')

if 'navigation.launch.py' in a.command and 'start_sim:=false' not in a.command:
    servers = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if entry.stat().st_uid != os.getuid() or (entry/'comm').read_text().strip() != 'ruby':
                continue
            command = (entry/'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            environment = (entry/'environ').read_bytes().split(b'\0')
            partition = next((v.split(b'=', 1)[1].decode() for v in environment if v.startswith(b'GZ_PARTITION=')), '')
            if ('gz sim' in command and 'sydney_regatta.sdf' in command and ' -s ' in command
                    and partition == os.environ.get('GZ_PARTITION', '')):
                servers.append(entry.name)
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    if servers:
        sys.exit('Sydney simulation server already running (PID '+', '.join(servers)+'). '
                 'Stop the existing simulation before starting another; GUI-only viewers may stay open.')

def interrupted(signum, frame):
    # Terminal closure or termination must also reach the cleanup block.
    raise KeyboardInterrupt

for sig in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, interrupted)
proc=subprocess.Popen(a.command, start_new_session=True)
start=time.monotonic()
try:
    while proc.poll() is None and (not a.seconds or time.monotonic()-start<a.seconds):
        time.sleep(.2)
except KeyboardInterrupt:
    pass
finally:
    # A repeated interruption must not abandon cleanup and orphan Gazebo.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.SIG_IGN)
    # Let ros2 launch shut down its children first, instead of interrupting every
    # rclpy node and then having launch send a second simultaneous interruption.
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=8)
        except subprocess.TimeoutExpired:pass
    for sig,delay in [(signal.SIGTERM,2),(signal.SIGKILL,0)]:
        try:os.killpg(proc.pid,sig)
        except ProcessLookupError:break
        end=time.monotonic()+delay
        while time.monotonic()<end:
            try:os.killpg(proc.pid,0)
            except ProcessLookupError:break
            time.sleep(.1)
    proc.wait()
