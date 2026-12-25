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

        # Send SIGINT first: ROS 2 launch treats it as an orderly shutdown
        # request and propagates it to its managed ExecuteProcess children.
        try:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    self.log(f"[{key}] still active after SIGINT; sending SIGTERM.")
                    try:
                        os.killpg(p.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    try:
                        p.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        self.log(f"[{key}] still active after SIGTERM; sending SIGKILL.")
                        try:
                            os.killpg(p.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        try:
                            p.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            pass
        except ProcessLookupError:
            pass
        except Exception as exc:
            self.log(f"[{key}] process-group stop error: {exc}")

        if p.poll() is not None:
            self._cleanup(key)
            self.log(f"[{key}] process group stopped.")
        else:
            self.log(f"[{key}] parent process is still present; retained for next cleanup check.")

    def refresh(self):
        for key, proc in list(self.processes.items()):
            if proc.poll() is not None:
                self.log(f"[{key}] exited ({proc.returncode}).")
                self._cleanup(key)

    def stop_all(self):
        """Stop only process groups started and tracked by this GUI.

        Avoid broad pkill -f patterns: they can terminate unrelated ROS 2,
        MAVROS, Gazebo or developer processes on the same machine.
        """
        self.log("[STOP ALL] Stopping tracked SIMTOFLY process groups...")
        for key in list(self.processes):
            self.stop(key)
        self.refresh()
        self.log("[STOP ALL] Tracked-process shutdown sequence finished.")