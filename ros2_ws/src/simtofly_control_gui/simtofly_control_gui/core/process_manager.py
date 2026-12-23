import os
import shlex
import signal
import subprocess
import time
from .config import WORKSPACE, ROS_SETUP, GZ_SETUP, WS_SETUP, LOG_DIR

# Deliberately limited to the simulation/ROS services named in the V6 request.
# Do not add generic names such as "python", "bash", or "terminal" here.
ORPHAN_PROCESS_PATTERN = (
    r"gz sim|gzserver|gzclient|sim_vehicle\.py|arducopter|mavproxy\.py|"
    r"mavros|rviz2|rqt|mavmap|mavconsole|ros2 launch"
)

class ProcessManager:
    """Tracks GUI-launched process groups and cleans up known SIMTOFLY leftovers."""
    def __init__(self, log):
        self.log = log
        self.processes = {}
        self.handles = {}

    def running(self, key):
        p = self.processes.get(key)
        return p is not None and p.poll() is None

    def _shell(self, command, gstreamer=False):
        lines = [
            f"source {shlex.quote(str(ROS_SETUP))}",
            f"test ! -f {shlex.quote(str(GZ_SETUP))} || source {shlex.quote(str(GZ_SETUP))}",
            f"test ! -f {shlex.quote(str(WS_SETUP))} || source {shlex.quote(str(WS_SETUP))}",
        ]
        if gstreamer:
            lines += [
                'export GST_PREFIX=/opt/gstreamer-1.28.9',
                'export PATH="$GST_PREFIX/bin:$PATH"',
                'export LD_LIBRARY_PATH="$GST_PREFIX/lib/x86_64-linux-gnu:$GST_PREFIX/lib:${LD_LIBRARY_PATH:-}"',
                'NV_PLUGIN="$(find "$GST_PREFIX" -name libgstnvcodec.so -print -quit 2>/dev/null || true)"',
                'if [ -n "$NV_PLUGIN" ]; then export GST_PLUGIN_SYSTEM_PATH_1_0="$(dirname "$NV_PLUGIN")"; fi',
                'export GST_REGISTRY=/tmp/gst-registry-1.28.9.bin',
            ]
        return "set -e; " + "; ".join(lines + [command])

    def start(self, key, command, gstreamer=False, env=None):
        if self.running(key):
            self.log(f"[{key}] already running.")
            return False
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        path = LOG_DIR / f"{key}.log"
        handle = open(path, "a", buffering=1)
        try:
            p = subprocess.Popen(
                ["bash", "-lc", self._shell(command, gstreamer)],
                cwd=str(WORKSPACE), stdout=handle, stderr=subprocess.STDOUT,
                start_new_session=True, env={**os.environ, **(env or {})},
            )
        except Exception:
            handle.close()
            raise
        self.processes[key] = p
        self.handles[key] = handle
        self.log(f"[{key}] started PID={p.pid}, process-group={p.pid}; log: {path}")
        return True

    def run_once(self, command, timeout=15):
        return subprocess.run(
            ["bash", "-lc", self._shell(command)], cwd=str(WORKSPACE),
            text=True, capture_output=True, timeout=timeout,
        )

    def _cleanup(self, key):
        self.processes.pop(key, None)
        handle = self.handles.pop(key, None)
        if handle:
            try: handle.close()
            except Exception: pass

    def stop(self, key):
        p = self.processes.get(key)
        if p is None:
            self.log(f"[{key}] not currently tracked by this GUI.")
            return
        try:
            # start_new_session=True means the child tree shares this process group.
            os.killpg(p.pid, signal.SIGTERM)
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.log(f"[{key}] did not exit after SIGTERM; sending SIGKILL to process group.")
                try: os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError: pass
                try: p.wait(timeout=2)
                except subprocess.TimeoutExpired: pass
        except ProcessLookupError:
            pass
        except Exception as exc:
            self.log(f"[{key}] process-group stop error: {exc}")
        if p.poll() is not None:
            self._cleanup(key)
            self.log(f"[{key}] process group stopped.")
        else:
            self.log(f"[{key}] parent process is still present; cleanup pass will check leftovers.")

    def refresh(self):
        for key, proc in list(self.processes.items()):
            if proc.poll() is not None:
                self.log(f"[{key}] exited ({proc.returncode}).")
                self._cleanup(key)

    def _kill_orphan_matches(self):
        """Terminate matching leftovers not reachable through tracked process groups."""
        if not shutil_which("pkill"):
            self.log("[cleanup] pkill is unavailable; skipped orphan-process cleanup.")
            return
        term = subprocess.run(["pkill", "-TERM", "-f", ORPHAN_PROCESS_PATTERN],
                              text=True, capture_output=True)
        if term.returncode not in (0, 1):
            self.log(f"[cleanup] pkill SIGTERM returned {term.returncode}: {term.stderr.strip()}")
        time.sleep(1.5)
        kill = subprocess.run(["pkill", "-KILL", "-f", ORPHAN_PROCESS_PATTERN],
                              text=True, capture_output=True)
        if kill.returncode == 0:
            self.log("[cleanup] SIGKILL sent to remaining matching Gazebo/ArduPilot/ROS services.")
        elif kill.returncode == 1:
            self.log("[cleanup] no matching leftover processes remained after SIGTERM.")
        else:
            self.log(f"[cleanup] pkill SIGKILL returned {kill.returncode}: {kill.stderr.strip()}")

    def stop_all(self):
        self.log("[STOP ALL] Stopping tracked SIMTOFLY process groups...")
        for key in list(self.processes):
            self.stop(key)
        self.log("[STOP ALL] Running leftover Gazebo/ArduPilot/ROS process cleanup...")
        self._kill_orphan_matches()
        self.refresh()
        self.log("[STOP ALL] Cleanup sequence finished.")

def shutil_which(command):
    from shutil import which
    return which(command)
