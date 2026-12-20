"""Isaac-only capture: start Nav2 and RViz on Play, then run the existing patrol."""
import argparse
import fcntl
import importlib.util
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import time

from play_config import VIEWS, resolve_view, patrol_command, resolve_domain

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SPILL = ROOT / "spill_avoidance_demo"
# Reuse the working Isaac locator, DDS environment and process-group cleanup.
spec = importlib.util.spec_from_file_location("spill_play_support", SPILL / "run_play_test.py")
support = importlib.util.module_from_spec(spec)
spec.loader.exec_module(support)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", nargs="?", choices=("navigation", "slam"), default="navigation")
    parser.add_argument("--view", default="auto", choices=VIEWS)
    parser.add_argument("--isaac", help="Isaac Sim 5.1 directory or isaac-sim.sh")
    parser.add_argument("--four-wheel", action="store_true", help="AMR-only physical model with common bias; navigation only")
    parser.add_argument("--domain-id", type=int, help="Dedicated ROS domain (four-wheel default 93, legacy default 108)")
    args = parser.parse_args()
    if args.four_wheel and args.mode != "navigation": parser.error("--four-wheel currently supports navigation only")
    try:
        view = resolve_view(args.mode, args.view)
        domain = resolve_domain(args.four_wheel, args.domain_id)
        isaac = support.locate_isaac(args.isaac)
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    if not (ROOT / "install/setup.bash").is_file():
        parser.error("Build solvent_interfaces and solvent first")
    logs = ROOT / "log" / ("patrol_play_" + time.strftime("%Y%m%d_%H%M%S"))
    logs.mkdir(parents=True, exist_ok=True)
    env = support.environment()
    env["ROS_DOMAIN_ID"] = str(domain)
    # Same inter-process lock as spill: never run two demo stacks concurrently.
    lock_path = Path(tempfile.gettempdir()) / f"rokey_spill_play_{os.getuid()}.lock"
    with tempfile.TemporaryDirectory(prefix="rokey_patrol_play_") as tmp, open(lock_path, "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("Another play test is running")
        state = Path(tmp) / "state"
        env.update(ROKEY_PLAY_REPO=str(ROOT), ROKEY_PLAY_STATE=str(state), ROKEY_PLAY_PROFILE="patrol", ROKEY_FOUR_WHEEL="1" if args.four_wheel else "0")
        isaac_proc = nav = runner = probe = None
        files = []

        def playing():
            return isaac_proc.poll() is None and support.read_state(state) == "playing"

        def launch_ros(name, argv):
            out = open(logs / f"{name}.log", "w")
            files.append(out)
            cmd = "source /opt/ros/jazzy/setup.bash && source " + shlex.quote(str(ROOT / "install/setup.bash"))
            cmd += " && exec " + shlex.join(argv)
            return subprocess.Popen(["bash", "-c", cmd], cwd=ROOT, env=env,
                                    start_new_session=True, stdout=out, stderr=subprocess.STDOUT)

        def wait_probe(proc, name, require_nav=False):
            with (logs / f"{name}.log").open() as progress:
                while proc.poll() is None and playing() and (not require_nav or nav.poll() is None):
                    for line in progress.readlines():
                        print(line.rstrip(), flush=True)
                    time.sleep(.25)
                for line in progress.readlines():
                    print(line.rstrip(), flush=True)
            return proc.poll() == 0 and playing() and (not require_nav or nav.poll() is None)

        result = 0
        try:
            print(f"Mode={args.mode}; view={view}; ROS_DOMAIN_ID={domain}; logs={logs}", flush=True)
            if args.four_wheel:
                probe = launch_ros("domain", ["/usr/bin/python3", str(HERE / "domain_guard.py")])
                if probe.wait(timeout=15) != 0:
                    raise RuntimeError(f"ROS domain {domain} already occupied or discovery failed. See {logs}/domain.log; stop other simulations or choose --domain-id 94.")
                probe = None
            isaac_log = open(logs / "isaac.log", "w")
            files.append(isaac_log)
            isaac_proc = subprocess.Popen([str(isaac), "--enable", "isaacsim.ros2.bridge",
                                          "--exec", str(SPILL / "isaac_play_setup.py")],
                                         cwd=isaac.parent, env=env, start_new_session=True, stdout=isaac_log, stderr=subprocess.STDOUT)
            deadline = time.monotonic() + 300
            printed = False
            settling_printed = False
            settling_deadline = None
            while isaac_proc.poll() is None:
                current = support.read_state(state)
                if current.startswith("failed"):
                    raise RuntimeError(current)
                if current == "ready" and not printed:
                    print("Scene ready. Press Play in Isaac Sim.", flush=True)
                    printed = True
                if current == "settling" and not settling_printed:
                    print("Four-wheel stationary check running; do not move the robot.", flush=True)
                    settling_printed = True
                    settling_deadline = time.monotonic() + 300
                if settling_deadline and time.monotonic() > settling_deadline:
                    raise RuntimeError("Four-wheel stationary check wall timeout")
                if current == "playing":
                    break
                if not printed and time.monotonic() > deadline:
                    raise RuntimeError("Isaac scene setup timed out")
                time.sleep(.25)
            else:
                raise RuntimeError("Isaac exited before Play")

            probe = launch_ros("preflight", ["/usr/bin/python3", str(SPILL / "preflight_ros.py"),
                                            "--profile", "patrol"])
            if not wait_probe(probe, "preflight"):
                raise RuntimeError(f"Sensor/TF preflight failed or playback stopped. See {logs}/preflight.log")
            print("TF and sensors OK; starting RViz and Nav2.", flush=True)
            nav = launch_ros("navigation", ["ros2", "launch", str(HERE / "patrol_capture.launch.py"),
                                           f"repo_dir:={ROOT}", f"mode:={args.mode}", f"view:={view}",
                                           f"four_wheel:={str(args.four_wheel).lower()}"])
            probe = launch_ros("ready", ["/usr/bin/python3", str(HERE / "navigation_ready.py"), args.mode] + (["--four-wheel"] if args.four_wheel else []))
            ready = wait_probe(probe, "ready", require_nav=True)
            if not playing():
                raise RuntimeError("Playback stopped")
            if nav.poll() is not None:
                raise RuntimeError(f"Nav2 launch exited. See {logs}/navigation.log")
            if not ready:
                # Keep the visualization for diagnosis; do not send a goal.
                print(f"FAIL: readiness; NO automatic patrol. See {logs}/ready.log", flush=True)
                result = 1
            elif args.mode == "navigation":
                runner = launch_ros("patrol", patrol_command(ROOT, args.mode, four_wheel=args.four_wheel))
                print("Starting six-point patrol; RViz stays open after completion.", flush=True)
            else:
                print("SLAM ready. Set a Nav2 Goal in known free space in RViz; no fixed map patrol.", flush=True)

            finished = False
            patrol_progress = None
            if runner is not None:
                patrol_progress = (logs / "patrol.log").open()
                files.append(patrol_progress)
            print("Stop/Pause or Ctrl+C to end. RViz preset paths are in navigation.log.", flush=True)
            while playing():
                if nav.poll() is not None:
                    raise RuntimeError(f"Nav2 launch exited. See {logs}/navigation.log")
                if runner is not None and not finished:
                    for line in patrol_progress.readlines():
                        print(line.rstrip(), flush=True)
                    if runner.poll() is not None:
                        finished = True
                        result = runner.returncode
                        for line in patrol_progress.readlines():
                            print(line.rstrip(), flush=True)
                        print("PASS: all six points reached" if result == 0 else
                              f"FAIL/INCOMPLETE: patrol exit={result}", flush=True)
                        if result not in (0, 2):
                            raise RuntimeError("Patrol aborted; shutting down the simulation and Nav2.")
                        print("Capture RViz now; Stop/Pause or Ctrl+C when finished.", flush=True)
                time.sleep(.5)
            if support.read_state(state).startswith("failed"):
                raise RuntimeError(support.read_state(state))
            if runner is not None and not finished:
                print("Patrol stopped before completion.", flush=True)
                result = 130
        except KeyboardInterrupt:
            if runner is not None and runner.poll() is None:
                result = 130
        except (RuntimeError, subprocess.TimeoutExpired) as exc:
            print(str(exc), flush=True)
            result = 1
        finally:
            for proc in (runner, probe, nav, isaac_proc):
                support.stop(proc)
            for f in files:
                f.close()
        print(f"Test ended. Logs: {logs}", flush=True)
        return result


if __name__ == "__main__":
    raise SystemExit(main())

