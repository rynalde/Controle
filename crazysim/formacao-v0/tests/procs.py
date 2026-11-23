"""Start and stop background processes (each in its own process group) for the integration tests."""
import os
import signal
import subprocess


def start(cmd, log, env=None):
    return subprocess.Popen(cmd, stdout=open(log, 'w'), stderr=subprocess.STDOUT,
                            start_new_session=True, env=env)


def stop(proc, timeout=15):
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
