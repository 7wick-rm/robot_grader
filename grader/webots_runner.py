"""Shared by all labs: start Webots on a prepared world (headless, real display/GPU, or GUI) and wait for it."""
import os
import signal
import subprocess


def launch(world, log, env, wall_timeout=600, gui=False, real_display=False):
    """Runs Webots on `world`, console output to `log`. Returns 'finished' or 'wall_timeout' (process group killed)."""
    base = ["--mode=fast", "--batch", "--stdout", "--stderr", str(world)]
    if gui:
        cmd = ["webots"] + base
    elif real_display:                      # GPU: avoids the Mesa llvmpipe stalls seen under xvfb (see docs/findings.md)
        cmd = ["webots", "--no-rendering", "--minimize"] + base
    else:
        cmd = ["xvfb-run", "-a", "webots", "--no-rendering"] + base
    with open(log, "w") as lf:
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, env=dict(os.environ, **env), start_new_session=True)
        try:
            p.wait(timeout=None if gui else wall_timeout)
            return "finished"
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            return "wall_timeout"
