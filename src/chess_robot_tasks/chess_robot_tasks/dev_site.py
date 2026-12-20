"""Operator entry for the current Jetson development installation on domain 92."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from chess_robot_tasks.demo import ROW_SPEEDUPS
from chess_robot_tasks.dev_site_assets import inference_environment, speed_profile_params


ROOT = Path(os.environ["CHESS_ROBOT_ROOT"])
INSTALL = ROOT / "install/dev"
SITE_CONFIG = ROOT / "config/pick/dev_site.yaml"
DEV_TWIST_REFERENCE = "config/arm/twist_reference.dev.yaml"
ARM_CONFIG = (".runtime/arm.yaml", "config/arm/home.yaml", DEV_TWIST_REFERENCE,
              "config/arm/table-contact-profile.candidate.yaml",
              "runs/row_lower_1mm_20261105_01/guard2.override.yaml", "config/arm/demo-speed.yaml")
ROLES = ("vision", "preview", "perception", "renderer", "gripper", "console", "panel", "arm")
PHYSICAL_TASKS = ("row", "shutdown", "home", "force-home", "scan", "calibrate", "setup", "game-start", "game-turn")
BOARD_TASKS = PHYSICAL_TASKS[4:]
CHECKPOINT = ROOT / ".runtime/arm-checkpoint.save"
OPTIONAL_ROLES = {"preview", "renderer", "console", "panel"}
CORE_ROLES = set(ROLES) - OPTIONAL_ROLES


def unit(role):
    return f"chess-robot-dev-{role}.service"


def unit_description(role):
    return f"chess_robot install/dev domain 92 {role} ({ROOT})"


def active_units():
    active = set()
    for role in (*ROLES, *PHYSICAL_TASKS):
        out = subprocess.check_output(["systemctl", "--user", "show", unit(role),
                                      "-p", "ActiveState,Transient"], text=True, stderr=subprocess.PIPE)
        fields = dict(line.split("=", 1) for line in out.splitlines())
        if fields["ActiveState"] in ("active", "activating", "deactivating", "reloading") and fields["Transient"] == "yes":
            active.add(role)
    return active

def in_task_unit(role):
    group = subprocess.check_output(["systemctl", "--user", "show", unit(role),
                                     "-p", "ControlGroup", "--value"], text=True).strip()
    membership = {line.split(":", 2)[2] for line in Path("/proc/self/cgroup").read_text().splitlines()}
    return bool(group and group in membership)


def share(name):
    pkg = "chess_robot_" + name
    return Path(get_package_share_directory(pkg))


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


def commands(run, roles=ROLES):
    env = dict(os.environ, FASTRTPS_DEFAULT_PROFILES_FILE=str(share("vision") / "config/large_images_fastdds.xml"))
    scripts = ROOT / "src/chess_robot_perception/scripts"
    plans = {}
    if "arm" in roles:
        arm = node("arm")
        for name in ARM_CONFIG:
            path = ROOT / name
            if not path.is_file():
                raise FileNotFoundError(path)
            arm.extend(["--params-file", str(path)])
        try:
            scan_profile = json.loads((ROOT / "config/scan/scan.site.json").read_text())["profile"]
            profiles = speed_profile_params([(ROOT / name).read_text() for name in ARM_CONFIG], scan_profile)
            speed_file = run / "speed-profiles.yaml"
            speed_file.write_text(yaml.safe_dump(profiles))
            arm.extend(["--params-file", str(speed_file)])
        except KeyError as error:
            print(f"WARNING: 五档速度缺少参数 {error}", file=sys.stderr)
        # 使用当前安装的模型；存档不绑定 URDF 文件字节。
        urdf = share("description") / "urdf/nova5_with_ag95.urdf"
        for override in (f"urdf_file:={urdf}", f"checkpoint.file:={CHECKPOINT}",
                         f"audit.directory:={ROOT / '.runtime/audit'}", "checkpoint.auto_restore:=false",
                         "checkpoint.no_unobserved_motion:=false", "checkpoint.enable_after_restore:=true",
                         "controller.enable_after_history_restore:=false", "feedback.publish_hz:=100.0"):
            arm.extend(["-p", override])
        plans["arm"] = (arm, env)
    if "vision" in roles:
        plans["vision"] = (node("vision", "d405.yaml"), env)
    if "gripper" in roles:
        plans["gripper"] = (node("gripper", "hardware.yaml", ["enable_commands:=true"]), env)
    if "perception" in roles:
        vision_env = env.copy()
        vision_env.update(inference_environment(ROOT), XIANGQI_RUN_DIR=str(run))
        plans["perception"] = (["/bin/bash", str(scripts / "start_live_tracked.sh")], vision_env)
    for role in OPTIONAL_ROLES.intersection(roles):
        try:
            if role == "preview":
                preview = yaml.safe_load((share("preview") / "config/channels.yaml").read_text())
                preview["preview"]["bind_address"] = "127.0.0.1"
                preview_path = run / "channels.yaml"
                preview_path.write_text(yaml.safe_dump(preview, allow_unicode=True))
                plans[role] = (node("preview", params=[f"config_file:={preview_path}"]), env)
            elif role == "console":
                plans[role] = ([sys.executable, "-m", "chess_robot_tasks.console"], env)
            elif role == "panel":
                continue
            else:
                plans[role] = (["/bin/bash", str(scripts / "start_tracking_renderer.sh")], env)
        except (OSError, RuntimeError, ValueError, LookupError, yaml.YAMLError) as error:
            print(f"WARNING: {role}: {error}", file=sys.stderr)
    return plans


def launch(role, command, env, output=None):
    # env -i prevents a stale environment in the systemd user manager selecting other drivers.
    kill_mode = 'control-group' if role in PHYSICAL_TASKS else 'mixed'
    stop_timeout = '90s' if role in PHYSICAL_TASKS else '45s'
    args = ["systemd-run", "--user", "--collect", "--service-type=exec", "--unit", unit(role),
            "--description", unit_description(role), "--working-directory", str(ROOT),
            "--property=Restart=no", f"--property=KillMode={kill_mode}", f"--property=TimeoutStopSec={stop_timeout}"]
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
    expected = {"/arm/state": "chess_robot_interface/msg/ArmState",
                "/arm/joint_states": "sensor_msgs/msg/JointState",
                "/gripper/state": "chess_robot_interface/msg/GripperState",
                "/pose/xiangqi/detections": "std_msgs/msg/String"}
    expected_actions = {'/arm/move': 'MoveArm', '/gripper/command': 'MoveGripper'}
    if require_guarded_move:
        expected_actions['/arm/move_guarded'] = 'MoveArmGuarded'
    rclpy.init(args=[])
    n = rclpy.create_node("dev_site_readiness")
    try:
        deadline = time.monotonic() + 40
        while True:
            topics = dict(n.get_topic_names_and_types())
            missing = [key for key, typ in expected.items()
                       if topics.get(key) != [typ] or n.count_publishers(key) == 0]
            actions = dict(get_action_names_and_types(n))
            for key, typ in expected_actions.items():
                if actions.get(key) != ["chess_robot_interface/action/" + typ]:
                    missing.append(key)
            if not missing:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Missing or mismatched live interfaces: " + ", ".join(missing))
            time.sleep(.25)
    finally:
        n.destroy_node()
        rclpy.shutdown()


def operate(args):
    if os.environ.get("ROS_DOMAIN_ID") != "92" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Run through src/chess_robot_tasks/scripts/run_dev_site.sh")
    active = active_units()
    speedups = selected_row_speedups(getattr(args, 'speedup', ())) if args.command in ('row', 'check', 'start') else []
    guarded_move = 'guarded-moves' in speedups
    if args.command == "check":
        with tempfile.TemporaryDirectory() as directory:
            commands(Path(directory))
        print("Development packages, guard, camera and model assets available. Active units:", list(active))
        print("Default row speedups:", speedups)
        if CORE_ROLES.issubset(active):
            graph_ready(require_guarded_move=guarded_move)
        return
    if any(role in active for role in PHYSICAL_TASKS):
        raise RuntimeError("A physical task is already active: " + str(list(active)))
    # 强制回 Home 与 row --force 一样先补起缺失单元（含因存档不符退出的机械臂驱动）。
    if args.command in ("start", "force-home") or (args.command == 'row' and args.force):
        if "panel" in active:
            print("WARNING: 旧 panel 服务可能占用 8089；正常停机后重启开发栈", file=sys.stderr)
        missing = [role for role in ROLES if role not in active and role != "panel"]
        if missing:
            run = Path(tempfile.mkdtemp(prefix="dev-site-", dir=ROOT / "runs"))
            plans = commands(run, missing)
            print(f"Development node logs: {run} (<role>.log)", flush=True)
            for role in missing:
                if role not in plans:
                    continue
                try:
                    launch(role, *plans[role], output=run / f"{role}.log")
                except (OSError, subprocess.CalledProcessError) as error:
                    if role not in OPTIONAL_ROLES:
                        raise
                    print(f"WARNING: {role}: {error}", file=sys.stderr)
        graph_ready(require_guarded_move=guarded_move)
        running=active_units()
        for role in OPTIONAL_ROLES-running-{"panel"}:
            print(f"WARNING: {role} is unavailable", file=sys.stderr)
        if not CORE_ROLES.issubset(running):
            raise RuntimeError("A development unit exited; inspect its runs/dev-site-*/<role>.log")
        if args.command == "start":
            print("Development stack running on domain 92; no task submitted.")
            return
        active = active_units()
    required = {"arm", "gripper"} if args.command == "shutdown" else CORE_ROLES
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
    if args.command in BOARD_TASKS:
        flags.extend(["--speed-level", str(args.speed_level)])
        if args.command == "game-start":
            if args.robot_side:
                flags.extend(["--robot-side", args.robot_side])
            if args.accept_unverified_identity:
                flags.append("--accept-unverified-identity")
    for speedup in speedups:
        flags.extend(['--speedup', speedup])
    launch(args.command, [sys.executable, "-m", "chess_robot_tasks.dev_site", "_task",
                          args.command, str(logdir), *flags],
           os.environ, log)
    if args.no_follow:
        print(json.dumps(dict(unit=unit(args.command), log=str(log))), flush=True)
    else:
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
        tasks = active.intersection(PHYSICAL_TASKS)
        if 'arm' not in active or tasks not in ({'row'}, {'force-home'}) or not in_task_unit(next(iter(tasks))):
            raise RuntimeError('强制回 Home 需要 row 或 force-home 任务独占开发控制器')
        arm_command, arm_env = commands(out, ('arm',))['arm']
        move_needed = inspect_start()
        try:
            subprocess.run(['systemctl','--user','stop',unit('arm')],check=True)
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
            if 'arm' not in active_units():
                launch('arm',arm_command,arm_env,output=out/'restarted-arm.log')


def run_task(args):
    stop_requested = False

    def stop(*_):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    rc = 1
    try:
        if args.role not in active_units() or not in_task_unit(args.role):
            raise RuntimeError("Expected a supervised task")
        flags = ["--no-unobserved-motion"] if args.no_unobserved_motion else []
        if args.force:
            if args.role != 'row':
                raise ValueError('--force only applies to a new row task')
            flags.append('--force')
        if args.role == "force-home":
            flags.append("--force")
        if stop_requested:
            rc = 130
            raise SystemExit(rc)
        mode = "before-restart" if args.role == "shutdown" else "prepare"
        subprocess.run([sys.executable, "-m", "chess_robot_tasks.startup", mode, *flags], check=True)
        if stop_requested:
            rc = 130
            raise SystemExit(rc)
        if args.role == "row":
            speedups = [arg for speedup in args.speedup for arg in ('--speedup', speedup)]
            subprocess.run([sys.executable, "-m", "chess_robot_tasks.demo", "--config", "config/pick/demo.row.live.json",
                            "--execute",
                            "--output", str(args.logdir / "row"), *speedups], check=True)
            require_complete_row(args.logdir / "row/run-result.json")
        elif args.role in BOARD_TASKS:
            body = [sys.executable, "-m", "chess_robot_tasks.board_tasks", args.role,
                    "--output", str(args.logdir / "task"), "--speed-level", str(args.speed_level)]
            if args.robot_side:
                body.extend(["--robot-side", args.robot_side])
            if args.accept_unverified_identity:
                body.append("--accept-unverified-identity")
            subprocess.run(body, check=True)
        elif args.role == "shutdown":
            finish_shutdown(lambda: stop_requested)
        rc = 130 if stop_requested else 0
        if rc:
            raise SystemExit(rc)
    except subprocess.CalledProcessError as error:
        rc = error.returncode if error.returncode > 0 else 128 - error.returncode
        raise
    finally:
        # 原子发布退出码，以便控制台读取已完成批次。
        temporary = args.logdir / "exit-code.tmp"
        temporary.write_text(f"{rc}\n")
        temporary.replace(args.logdir / "exit-code")


def finish_shutdown(stop_requested):
    subprocess.run(["systemctl", "--user", "stop", unit("arm")], check=True)
    for role in reversed(ROLES[:-1]):
        if stop_requested():
            return
        if role in active_units():
            try:
                subprocess.run(["systemctl", "--user", "stop", unit(role)], check=True)
            except (OSError, subprocess.CalledProcessError) as error:
                if role not in OPTIONAL_ROLES:
                    raise
                print(f"WARNING: {role}: {error}", file=sys.stderr)
    if not stop_requested():
        print("SHUTDOWN_COMPLETE：驱动已停止，停稳状态见启动报告。")


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("check", "start", *PHYSICAL_TASKS, "_task"):
        cmd = sub.add_parser(name)
        if name in (*PHYSICAL_TASKS, "_task"):
            cmd.add_argument("--no-unobserved-motion", action="store_true")
        if name in PHYSICAL_TASKS:
            cmd.add_argument("--no-follow", action="store_true")
        if name in (*BOARD_TASKS, "_task"):
            cmd.add_argument("--speed-level", type=int, choices=range(1, 6), default=2)
        if name in ("game-start", "_task"):
            cmd.add_argument("--robot-side", choices=("red", "black"))
            cmd.add_argument("--accept-unverified-identity", action="store_true")
        if name in ("row", "_task"):
            cmd.add_argument('--force', action='store_true',
                             help='现场监督下独立回 Home 并重建参考后摆线；操作员确认空爪、整段回程畅通及腕部走线')
            cmd.add_argument('--speedup', choices=ROW_SPEEDUPS, action='append', default=[])
        if name == "_task":
            cmd.add_argument("role", choices=PHYSICAL_TASKS)
            cmd.add_argument("logdir", type=Path)
    args = parser.parse_args()
    if args.command == "_task":
        run_task(args)
        return
    lock = Path(os.environ["XDG_RUNTIME_DIR"]) / "chess-robot-dev-site.lock"
    with lock.open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        log = operate(args)
    if log and not args.no_follow:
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
