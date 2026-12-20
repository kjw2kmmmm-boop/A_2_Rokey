"""Start Isaac GUI, then launch the ROS comparison test on the first Play."""
import argparse
import fcntl
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
DEMO = ROOT / "spill_avoidance_demo"


def locate_isaac(explicit):
    if explicit:
        result = Path(explicit).expanduser()
        if result.is_dir():
            result /= "isaac-sim.sh"
        if result.is_file():
            return result.resolve()
        raise RuntimeError(f"Isaac launcher not found: {result}")
    found = shutil.which("isaac-sim.sh")
    if found:
        return Path(found).resolve()
    paths = []
    for root in (Path.home(), Path("/opt")):
        for folder, dirs, files in os.walk(root):
            dirs[:] = [d for d in dirs if d not in (".git", "node_modules", "build", "log", "resources", "assets")]
            if "isaac-sim.sh" in files:
                paths.append(Path(folder) / "isaac-sim.sh")
                dirs[:] = []
    paths = sorted(set(p.resolve() for p in paths))
    if len(paths) == 1:
        return paths[0]
    matching = [p for p in paths if "5.1" in str(p)]
    if len(matching) == 1:
        return matching[0]
    raise RuntimeError(f"Specify --isaac /path/to/isaac-sim.sh (found: {paths})")


def environment():
    env = os.environ.copy()
    for name in ("PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH",
                 "CMAKE_PREFIX_PATH", "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION"):
        env.pop(name, None)
    env.update(ROS_DOMAIN_ID="108", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    profile = Path.home() / ".ros/fastdds_whitelist.xml"
    if profile.is_file():
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    else:
        env.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        print("No Fast DDS whitelist file: using default DDS settings", flush=True)
    env["PYTHONUNBUFFERED"] = "1"
    return env


def read_state(path):
    try:
        return path.read_text().strip()
    except FileNotFoundError:
        return ""


def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("baseline", "avoidance"))
    parser.add_argument("--isaac", help="Isaac Sim 5.1 installation directory or isaac-sim.sh")
    args = parser.parse_args()
    isaac = locate_isaac(args.isaac)
    if not (ROOT / "install/setup.bash").is_file():
        parser.error("Build solvent_interfaces and solvent first")
    logs = ROOT / "log" / ("spill_play_" + time.strftime("%Y%m%d_%H%M%S"))
    logs.mkdir(parents=True, exist_ok=True)
    env = environment()
    with tempfile.TemporaryDirectory(prefix="rokey_spill_play_") as tmp, open(
            Path(tempfile.gettempdir()) / f"rokey_spill_play_{os.getuid()}.lock", "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("Another play test is running")
        state = Path(tmp) / "state"
        env.update(ROKEY_PLAY_REPO=str(ROOT), ROKEY_PLAY_STATE=str(state), ROKEY_PLAY_PROFILE="spill")
        isaac_proc = nav = runner = probe = None
        files = []

        def launch_ros(name, argv):
            out = open(logs / f"{name}.log", "w")
            files.append(out)
            cmd = "source /opt/ros/jazzy/setup.bash && source " + shlex.quote(str(ROOT / "install/setup.bash"))
            cmd += " && exec " + shlex.join(argv)
            return subprocess.Popen(["bash", "-c", cmd], cwd=ROOT, env=env,
                                    start_new_session=True, stdout=out, stderr=subprocess.STDOUT)

        try:
            print(f"Mode={args.mode}; logs={logs}", flush=True)
            isaac_proc = subprocess.Popen([str(isaac), "--enable", "isaacsim.ros2.bridge",
                                          "--exec", str(DEMO / "isaac_play_setup.py")],
                                         cwd=isaac.parent, env=env, start_new_session=True)
            deadline = time.monotonic() + 300
            printed = False
            while isaac_proc.poll() is None:
                current = read_state(state)
                if current.startswith("failed"):
                    raise RuntimeError(current)
                if current == "ready" and not printed:
                    print("Scene ready. Press Play in Isaac Sim.", flush=True)
                    printed = True
                if current == "playing":
                    break
                if not printed and time.monotonic() > deadline:
                    raise RuntimeError("Isaac scene setup timed out")
                time.sleep(.25)
            else:
                raise RuntimeError("Isaac exited before Play")

            probe = launch_ros("preflight", ["/usr/bin/python3", str(DEMO / "preflight_ros.py")])
            while probe.poll() is None and read_state(state) == "playing" and isaac_proc.poll() is None:
                time.sleep(.25)
            if probe.poll() != 0 or read_state(state) != "playing" or isaac_proc.poll() is not None:
                print((logs / "preflight.log").read_text(), flush=True)
                raise RuntimeError(f"Sensor/TF preflight failed or playback stopped. See {logs}/preflight.log")
            print("TF and sensors OK; starting RViz and Nav2.", flush=True)
            nav = launch_ros("navigation", ["ros2", "launch", str(DEMO / "spill_demo.launch.py"),
                    f"repo_dir:={ROOT}", f"mode:={args.mode}"])
            runner = launch_ros("demo", ["/usr/bin/python3", str(DEMO / "run_demo.py"),
                    "--repo", str(ROOT), "--mode", args.mode, "--execute"])
            print("Test running. RViz remains open after PASS/FAIL. Stop/Pause or Ctrl+C to end.", flush=True)
            with (logs / "demo.log").open() as progress:
                while isaac_proc.poll() is None and read_state(state) == "playing":
                    for line in progress.readlines():
                        print(line.rstrip(), flush=True)
                    if nav.poll() is not None or runner.poll() is not None:
                        raise RuntimeError(f"ROS process exited. See {logs}")
                    time.sleep(.5)
        except KeyboardInterrupt:
            pass
        finally:
            # Stop the action client first, then Nav2, then the simulation.
            for proc in (runner, probe, nav, isaac_proc):
                stop(proc)
            for f in files:
                f.close()
        print(f"Test ended. Logs: {logs}", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
