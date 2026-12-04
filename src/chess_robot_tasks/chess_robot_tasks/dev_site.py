"""Operator entry for the current Jetson development installation on domain 92."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from chess_robot_tasks.demo import ROW_SPEEDUPS
from chess_robot_tasks.dev_site_assets import LEGACY_URDF, verify


ROOT = Path(os.environ["CHESS_ROBOT_ROOT"])
INSTALL = ROOT / "install/dev"
SITE_CONFIG = ROOT / "config/pick/dev_site.yaml"
DEV_TWIST_REFERENCE = "config/arm/twist_reference.dev.yaml"
ARM_CONFIG = (".runtime/arm.yaml", "config/arm/home.yaml", DEV_TWIST_REFERENCE,
              "config/arm/table-contact-profile.candidate.yaml",
              "runs/row_lower_1mm_20261105_01/guard2.override.yaml", "config/arm/demo-speed.yaml")
ROLES = ("vision", "preview", "perception", "renderer", "gripper", "panel", "arm")
PHYSICAL_TASKS = ("row", "opening-scan", "opening", "shutdown")
CHECKPOINT = ROOT / ".runtime/arm-checkpoint.save"
BUSY_PROGRAMS = {"arm_node", "arm_node.final", "vision_node", "preview_node", "panel_node",
                 "gripper_node", "tracking_preview", "arm_operator", "realsense-viewer",
                 "start_live_tracked.sh", "live_tracked.py", "scene_node.py", "perception_node.py",
                 "run_once.sh", "run_speed_demo.sh", "scan_controller", "prepare_devices", "pick_stack"}
BUSY_MODULES = {"chess_robot_perception." + name for name in
                ("perception_node", "scene_node", "split_supervisor")}
BUSY_MODULES.update("chess_robot_tasks." + name for name in ("demo", "startup", "scan_controller"))


def unit(role):
    return f"chess-robot-dev-{role}.service"


def unit_description(role):
    return f"chess_robot install/dev domain 92 {role} ({ROOT})"


def active_units():
    """Recognize only our live transient units, including a task whose SSH session ended."""
    active = {}
    for role in (*ROLES, *PHYSICAL_TASKS):
        out = subprocess.check_output(["systemctl", "--user", "show", unit(role),
                                      "-p", "ActiveState,Description,Transient,ControlGroup"], text=True)
        fields = dict(line.split("=", 1) for line in out.splitlines())
        if fields["ActiveState"] in ("inactive", "failed"):
            continue
        if (fields["Transient"] != "yes" or fields["Description"] != unit_description(role)
                or fields["ActiveState"] != "active" or not fields["ControlGroup"]):
            raise RuntimeError(f"{unit(role)} ownership/state unclear: {fields}")
        active[role] = fields["ControlGroup"]
    return active


def other_owners(active):
    groups = set(active.values())
    conflicts = []
    field_units = ("chess_robot_arm.service", "chess-robot-arm-contact-2mm-20261105.service",
                   "chess_robot_console.service", "chess_robot_preview.service",
                   "chess-robot-xiangqi-preview-20261031.service", "chess-robot-xiangqi-render-20261031.service")
    field = subprocess.check_output(["systemctl", "--user", "show", *field_units,
                                     "-p", "Id,ActiveState"], text=True)
    for item in field.strip().split("\n\n"):
        properties = dict(line.split("=", 1) for line in item.splitlines())
        if properties["ActiveState"] not in ("inactive", "failed"):
            conflicts.append(properties["Id"])
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            argv = (proc / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")
            program = os.path.basename(os.fsdecode(argv[0]))
            names = {program}
            if program.startswith("python") or program in ("bash", "sh"):
                if b"-m" in argv and argv.index(b"-m") + 1 < len(argv):
                    names.add(os.fsdecode(argv[argv.index(b"-m") + 1]))
                elif len(argv) > 1:
                    names.add(os.path.basename(os.fsdecode(argv[1])))
            if not names.intersection(BUSY_PROGRAMS | BUSY_MODULES):
                continue
            cgroups = {(line.split(":", 2)[2]) for line in (proc / "cgroup").read_text().splitlines()}
            if not cgroups.intersection(groups):
                conflicts.append(f"{proc.name} {os.fsdecode(argv[0])} " +
                                 " ".join(sorted(names.intersection(BUSY_PROGRAMS | BUSY_MODULES))))
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return conflicts


def share(name):
    pkg = "chess_robot_" + name
    path = Path(get_package_share_directory(pkg))
    if path != INSTALL / pkg / "share" / pkg:
        raise RuntimeError(f"{pkg} selected from {path}")
    return path


def node(name, config=None, params=()):
    pkg = "chess_robot_" + name
    exe = INSTALL / pkg / "lib" / pkg / (name + "_node")
    if not os.access(exe, os.X_OK):
        raise RuntimeError(f"Missing executable {exe}")
    command = [str(exe), "--ros-args"]
    if config:
        command += ["--params-file", str(share(name) / "config" / config)]
    for value in params:
        command += ["-p", value]
    return command


def commands(run):
    inference = verify(ROOT)
    share("interface")
    subprocess.run([sys.executable, "tools/arm/validate_home.py", "--root", str(ROOT), "--reference", DEV_TWIST_REFERENCE], check=True)
    arm = node("arm")
    for name in ARM_CONFIG:
        path = ROOT / name
        if not path.is_file():
            raise FileNotFoundError(path)
        arm.extend(["--params-file", str(path)])
    for override in (f"urdf_file:={ROOT / LEGACY_URDF}", f"checkpoint.file:={CHECKPOINT}",
                     f"audit.directory:={ROOT / '.runtime/audit'}", "checkpoint.auto_restore:=false",
                     "checkpoint.no_unobserved_motion:=false", "checkpoint.enable_after_restore:=true",
                     "controller.enable_after_history_restore:=false", "feedback.publish_hz:=100.0"):
        arm.extend(["-p", override])
    preview = yaml.safe_load((share("preview") / "config/channels.yaml").read_text())
    preview["preview"]["bind_address"] = "127.0.0.1"
    preview_path = run / "channels.yaml"
    preview_path.write_text(yaml.safe_dump(preview, allow_unicode=True))
    env = dict(os.environ, FASTRTPS_DEFAULT_PROFILES_FILE=str(share("vision") / "config/large_images_fastdds.xml"))
    vision_env = env.copy()  # Inference libraries belong only to the perception unit.
    vision_env.update(inference, XIANGQI_RUN_DIR=str(run), XIANGQI_FEEDBACK_AUDIT=str(ROOT / ".runtime/audit/feedback.bin"))
    scripts = ROOT / "src/chess_robot_perception/scripts"
    return {
        "arm": (arm, env), "vision": (node("vision", "d405.yaml"), env),
        "preview": (node("preview", params=[f"config_file:={preview_path}"]), env),
        "panel": (node("panel", "panel.yaml", ["bind_address:=127.0.0.1", "enable_control:=false",
                                               "enable_arm_control:=false", "allow_hardware:=false"]), env),
        "gripper": (node("gripper", "hardware.yaml", ["enable_commands:=true"]), env),
        "renderer": (["/bin/bash", str(scripts / "start_tracking_renderer.sh")], env),
        "perception": (["/bin/bash", str(scripts / "start_live_tracked.sh")], vision_env),
    }


def launch(role, command, env, output=None):
    # env -i prevents a stale environment in the systemd user manager selecting other drivers.
    kill_mode = 'control-group' if role == 'row' and '--force' in command else 'mixed'
    args = ["systemd-run", "--user", "--collect", "--service-type=exec", "--unit", unit(role),
            "--description", unit_description(role), "--working-directory", str(ROOT),
            "--property=Restart=no", f"--property=KillMode={kill_mode}", "--property=TimeoutStopSec=45s"]
    if output:
        args.extend([f"--property=StandardOutput=append:{output}", "--property=StandardError=inherit"])
    subprocess.run([*args, "/usr/bin/env", "-i", *(f"{k}={v}" for k, v in env.items()), *command], check=True)


def selected_row_speedups(requested=()):
    if requested:
        return list(dict.fromkeys(requested))
    configured = yaml.safe_load(SITE_CONFIG.read_text()).get('row_speedups', [])
    if not isinstance(configured, list) or any(option not in ROW_SPEEDUPS for option in configured):
        raise ValueError(f'Invalid row_speedups in {SITE_CONFIG}')
    return list(dict.fromkeys(configured))


def graph_ready(require_guarded_move=False):
    """Wait for the domain's actual task, camera and peripheral interfaces, without sending a goal."""
    import rclpy
    from rclpy.action.graph import get_action_names_and_types
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.srv import GetParameters
    expected = {"/arm/state": "chess_robot_interface/msg/ArmState",
                "/gripper/state": "chess_robot_interface/msg/GripperState",
                "/vision/frame_info": "chess_robot_interface/msg/FrameInfo",
                "/perception/xiangqi/measurements": "std_msgs/msg/String",
                "/pose/xiangqi/detections": "std_msgs/msg/String"}
    expected_actions = {'/arm/move': 'MoveArm', '/gripper/command': 'MoveGripper'}
    if require_guarded_move:
        try:
            from chess_robot_interface.action import MoveArmGuarded
        except ImportError as error:
            raise RuntimeError('guarded-moves requires the installed MoveArmGuarded interface') from error
        expected_actions['/arm/move_guarded'] = MoveArmGuarded.__name__
    rclpy.init(args=[])
    n = rclpy.create_node("dev_site_readiness")
    try:
        deadline = time.monotonic() + 40
        while True:
            topics = dict(n.get_topic_names_and_types())
            missing = [key for key, typ in expected.items()
                       if topics.get(key) != [typ] or n.count_publishers(key) != 1]
            services = dict(n.get_service_names_and_types())
            if services.get("/arm/restore_checkpoint") != ["chess_robot_interface/srv/RestoreCheckpoint"]:
                missing.append("/arm/restore_checkpoint")
            actions = dict(get_action_names_and_types(n))
            for key, typ in expected_actions.items():
                if actions.get(key) != ["chess_robot_interface/action/" + typ]:
                    missing.append(key)
            if not missing:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Missing, duplicate or mismatched live interfaces: " + ", ".join(missing))
            time.sleep(.25)
        # Read back the live command owners before recovery can enable hardware.
        for node_name, expected_params in (
            ("chess_robot_arm", {"urdf_file": str(ROOT / LEGACY_URDF), "checkpoint.file": str(CHECKPOINT),
                                 "reference.joint_positions_rad": yaml.safe_load((ROOT / DEV_TWIST_REFERENCE).read_text())["chess_robot_arm"]["ros__parameters"]["reference"]["joint_positions_rad"],
                                 "backend": "exploration", "motion.paused": False,
                                 "checkpoint.auto_restore": False, "checkpoint.no_unobserved_motion": False,
                                 "checkpoint.enable_after_restore": True, "safety.model_file":
                                 str(ROOT / "runs/row_lower_1mm_20261105_01/guard.2mm.yaml")}),
            ("gripper_node", {"backend": "tcp_rtu", "enable_commands": True}),
        ):
            client = n.create_client(GetParameters, f"/{node_name}/get_parameters")
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError(f"{node_name} parameters unavailable")
            future = client.call_async(GetParameters.Request(names=list(expected_params)))
            rclpy.spin_until_future_complete(n, future, timeout_sec=5)
            if not future.done() or future.result() is None:
                raise RuntimeError(f"{node_name} parameter readback failed")
            values = [parameter_value_to_python(v) for v in future.result().values]
            if values != list(expected_params.values()):
                raise RuntimeError(f"{node_name} parameter mismatch: {dict(zip(expected_params, values))}")
    finally:
        n.destroy_node()
        rclpy.shutdown()


def operate(args):
    if os.environ.get("ROS_DOMAIN_ID") != "92" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Run through src/chess_robot_tasks/scripts/run_dev_site.sh")
    active = active_units()
    conflicts = other_owners(active)
    speedups = selected_row_speedups(getattr(args, 'speedup', ())) if args.command in ('row', 'check', 'start') else []
    guarded_move = 'guarded-moves' in speedups
    if args.command == "check":
        with tempfile.TemporaryDirectory() as directory:
            commands(Path(directory))
        print("Development packages, guard, camera and model assets verified. Active units:", list(active))
        print("Default row speedups:", speedups)
    if conflicts:
        raise RuntimeError("Other owners must finish first: " + "; ".join(conflicts))
    if args.command == "check":
        if set(ROLES).issubset(active):
            graph_ready(require_guarded_move=guarded_move)
        return
    if any(role in active for role in PHYSICAL_TASKS):
        raise RuntimeError("A physical task is already active: " + str(list(active)))
    if args.command == "start" or (args.command == 'row' and args.force):
        missing = [role for role in ROLES if role not in active]
        if missing:
            run = Path(tempfile.mkdtemp(prefix="dev-site-", dir=ROOT / "runs"))
            plans = commands(run)
            print(f"Development node logs: {run} (<role>.log)", flush=True)
            for role in missing:
                launch(role, *plans[role], output=run / f"{role}.log")
        graph_ready(require_guarded_move=guarded_move)
        if not set(ROLES).issubset(active_units()):
            raise RuntimeError("A development unit exited; inspect its runs/dev-site-*/<role>.log")
        if args.command == "start":
            print("Development stack running on domain 92; no task submitted.")
            return
        active = active_units()
    required = {"arm", "gripper"} if args.command == "shutdown" else set(ROLES)
    if not required.issubset(active):
        raise RuntimeError("Missing units: " + ", ".join(sorted(required.difference(active))))
    if args.command != "shutdown":
        graph_ready(require_guarded_move=guarded_move)
    logdir = Path(tempfile.mkdtemp(prefix=f"dev-{args.command}-", dir=ROOT / "runs"))
    log = logdir / "operator.log"
    log.touch()
    flags = ["--no-unobserved-motion"] if args.no_unobserved_motion else []
    if args.command == 'row' and args.force:
        flags.append('--force')
    for speedup in speedups:
        flags.extend(['--speedup', speedup])
    launch(args.command, [sys.executable, "-m", "chess_robot_tasks.dev_site", "_task",
                          args.command, str(logdir), *flags],
           os.environ, log)
    print(f"{unit(args.command)} started. Log: {log}", flush=True)
    return log


def require_complete_row(result_path):
    result = json.loads(result_path.read_text())
    if result.get("status") != "COMPLETE" or result.get("row_goal_complete") is not True:
        raise RuntimeError(f"Row ended with status {result.get('status')}, "
                           f"placed_count={result.get('placed_count')}; inspect {result_path}")


def direct_row_home(out, inspect_start, check_interrupt):
    """Hand the controller exclusively to the attended Home tool, then reopen the passive driver."""
    lock = Path(os.environ['XDG_RUNTIME_DIR']) / 'chess-robot-dev-site.lock'
    with lock.open('a') as stream:
        fcntl.flock(stream,fcntl.LOCK_EX)
        active = active_units()
        membership = {line.split(':',2)[2] for line in Path('/proc/self/cgroup').read_text().splitlines()}
        if ('arm' not in active or active.get('row') not in membership or
                set(active).intersection(PHYSICAL_TASKS) != {'row'} or other_owners(active)):
            raise RuntimeError('强制回 Home 需要摆线任务独占开发控制器')
        arm_command, arm_env = commands(out)['arm']
        # Recheck the installed maintenance binary before handing over the driver.
        help_text = subprocess.check_output(['build/arm_tools/arm_operator','--help'],
                                            text=True,stderr=subprocess.STDOUT)
        if '--no-clear' not in help_text:
            raise RuntimeError('独立回 Home 工具需要重新构建：bash tools/arm/build.sh')
        move_needed = inspect_start()
        subprocess.run(['systemctl','--user','stop',unit('arm')],check=True)
        try:
            check_interrupt()
            subprocess.run(['bash','tools/arm/arm_prepare.sh','--request-tcp','--no-clear','--apply'],check=True)
            # A direct controller move is outside the business driver's feedback history.
            # Retire its previous checkpoint before the first possible movement, even if the ACK is lost.
            if CHECKPOINT.exists():
                previous = out/'previous-arm-checkpoint.save'
                if previous.exists():
                    raise RuntimeError('本次强制回程已有存档，拒绝覆盖或重发')
                CHECKPOINT.rename(previous)
                for directory in (out,CHECKPOINT.parent):
                    fd = os.open(directory,os.O_RDONLY | os.O_DIRECTORY)
                    try:
                        os.fsync(fd)
                    finally:
                        os.close(fd)
            if move_needed:
                check_interrupt()
                subprocess.run(['bash','tools/arm/arm_home.sh','--execute','--record-feedback',
                                str(out/'direct-home-feedback.csv')],check=True)
        finally:
            launch('arm',arm_command,arm_env,output=out/'restarted-arm.log')


def run_task(args):
    group = active_units().get(args.role)
    membership = {line.split(":", 2)[2] for line in Path("/proc/self/cgroup").read_text().splitlines()}
    if not group or group not in membership:
        raise RuntimeError("Expected a supervised task")
    flags = ["--no-unobserved-motion"] if args.no_unobserved_motion else []
    if args.force:
        if args.role != 'row':
            raise ValueError('--force only applies to a new row task')
        flags.append('--force')
    rc = 1
    try:
        mode = "prepare" if args.role == "row" else "before-restart"
        subprocess.run([sys.executable, "-m", "chess_robot_tasks.startup", mode, *flags], check=True)
        if args.role == "row":
            speedups = [arg for speedup in args.speedup for arg in ('--speedup', speedup)]
            subprocess.run([sys.executable, "-m", "chess_robot_tasks.demo", "--config", "config/pick/demo.row.live.json",
                            "--execute", "--workspace-ready", "--authorization", "On-site operator requested a development row",
                            "--output", str(args.logdir / "row"), *speedups], check=True)
            require_complete_row(args.logdir / "row/run-result.json")
        else:
            finish_shutdown()
        rc = 0
    except subprocess.CalledProcessError as error:
        rc = error.returncode if error.returncode > 0 else 128 - error.returncode
        raise
    finally:
        (args.logdir / "exit-code").write_text(f"{rc}\n")


def finish_shutdown():
    subprocess.run(["systemctl", "--user", "stop", unit("arm")], check=True)
    digest, payload = CHECKPOINT.read_bytes().split(b"\n", 1)
    if hashlib.sha256(payload).hexdigest().encode() != digest or yaml.safe_load(payload)["restorable"] is not True:
        raise RuntimeError("Stopped checkpoint failed verification; do not power off")
    for role in reversed(ROLES[:-1]):
        if role in active_units():
            subprocess.run(["systemctl", "--user", "stop", unit(role)], check=True)
    print("POWER_OFF_READY")


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("check", "start", "row", "shutdown", "_task"):
        cmd = sub.add_parser(name)
        if name == "row":
            cmd.add_argument("--workspace-ready", action="store_true", required=True)
        if name in (*PHYSICAL_TASKS, "_task"):
            cmd.add_argument("--no-unobserved-motion", action="store_true")
        if name in ("row", "_task"):
            cmd.add_argument('--force', action='store_true',
                             help='现场监督下独立回 Home 并重建参考后摆线；操作员确认空爪、整段回程畅通及腕部走线')
            cmd.add_argument('--speedup', choices=ROW_SPEEDUPS, action='append', default=[])
        if name == "_task":
            cmd.add_argument("role", choices=("row", "shutdown"))
            cmd.add_argument("logdir", type=Path)
    args = parser.parse_args()
    if args.command == "_task":
        run_task(args)
        return
    lock = Path(os.environ["XDG_RUNTIME_DIR"]) / "chess-robot-dev-site.lock"
    with lock.open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        log = operate(args)
    if log:
        # This SSH process only follows the log. The supervisor retains ownership of the physical task.
        pid = subprocess.check_output(["systemctl", "--user", "show", unit(args.command),
                                       "-p", "MainPID", "--value"], text=True).strip()
        if pid.isdigit() and int(pid) > 0:
            subprocess.run(["tail", "--pid=" + pid, "-n", "+1", "-f", str(log)], check=True)
        else:
            print(log.read_text())
        result = log.parent / "exit-code"
        if not result.is_file():
            raise RuntimeError(f"Task ended without a recorded result; inspect {log}")
        sys.exit(int(result.read_text()))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
