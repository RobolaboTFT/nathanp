"""Helper programs started by the dashboard (simulator, virtual lidar, swarm node), so that
`python3 main.py` is the only command to type.

Each helper is a separate process (a crash does not take the dashboard down, and the simulator
needs its own process for its window), with its output written to logs/<name>.log.
They are stopped when the dashboard closes. If the dashboard is killed without closing (crash,
kill -9), each helper notices it is orphaned (exit_if_orphaned) and stops by itself.
"""
import logging
import os
import subprocess
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional

logger = logging.getLogger("Helpers")

PARENT_ENV = "NEMO_DASHBOARD_PID"   # set for the helpers: pid of the dashboard that started them
LOG_DIR = "logs"


@dataclass
class Helper:
    name: str                 # shown in the dashboard and used for the log file
    script: str
    args: List[str] = field(default_factory=list)
    process: Optional[subprocess.Popen] = None
    log_path: str = ""


class HelperProcesses:
    def __init__(self, helpers: List[Helper], workdir: str):
        self.helpers = helpers
        self.workdir = workdir

    def start(self):
        os.makedirs(os.path.join(self.workdir, LOG_DIR), exist_ok=True)
        env = dict(os.environ, **{PARENT_ENV: str(os.getpid())})
        for h in self.helpers:
            h.log_path = os.path.join(self.workdir, LOG_DIR, f"{h.name.replace(' ', '_')}.log")
            log = open(h.log_path, "w")
            h.process = subprocess.Popen([sys.executable, "-u", h.script, *h.args], cwd=self.workdir,
                                         stdout=log, stderr=subprocess.STDOUT, env=env)
            log.close()  # the child keeps its own copy of the file
            logger.info(f"Started {h.name} ({h.script} {' '.join(h.args)}), pid {h.process.pid}, log {h.log_path}")

    def status(self) -> Dict[str, Optional[int]]:
        """name -> None while running, else its exit code."""
        return {h.name: (h.process.poll() if h.process else -1) for h in self.helpers}

    def stop(self, timeout: float = 3.0):
        """Asks every helper to stop, then kills the ones that do not."""
        running = [h for h in self.helpers if h.process and h.process.poll() is None]
        for h in running:
            h.process.terminate()
        for h in running:
            try:
                h.process.wait(timeout)
            except subprocess.TimeoutExpired:
                h.process.kill()
                h.process.wait()
            logger.info(f"Stopped {h.name}")


def exit_if_orphaned():
    """Called regularly by each helper: exits if the dashboard that started it is gone
    (its parent changed). Does nothing for a helper started by hand."""
    parent = os.environ.get(PARENT_ENV)
    if parent and os.getppid() != int(parent):
        print("Dashboard gone: stopping.", flush=True)
        os._exit(0)
