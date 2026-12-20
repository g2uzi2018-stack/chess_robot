"""本地象棋控制台，只读 ROS 反馈，实体操作由开发任务单元执行。"""
import argparse
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid

from ament_index_python.packages import get_package_share_directory
import rclpy
from rcl_interfaces.srv import GetParameters
from chess_robot_interface.msg import ArmState, GripperState
import yaml

from . import dev_site
from .board_model import write_json_atomic
from .board_tasks import grip_ready

ROOT = dev_site.ROOT
SETTINGS = ROOT/'state/console/settings.json'
GAME = ROOT/'state/game/current.json'
BOARD = ROOT/'state/board'
TASKS = dev_site.PHYSICAL_TASKS
DEFAULT_SETTINGS = dict(speed_level=2)


def read_json(path, default=None):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return default


class Console:
    def __init__(self, config):
        self.config = config
        self.pick = read_json(ROOT/config['pick_config'])
        self.server_id = uuid.uuid4().hex
        self.error = None
        self.node = rclpy.create_node('xiangqi_console')
        self.arm = self.gripper = None
        self.speed_levels = []
        self.arm_freshness = self.gripper_freshness = None
        self.node.create_subscription(ArmState, '/arm/state', self.receive_arm, 10)
        self.node.create_subscription(GripperState, '/gripper/state', self.receive_gripper, 10)
        self.arm_params = self.node.create_client(GetParameters, '/chess_robot_arm/get_parameters')
        self.gripper_params = self.node.create_client(GetParameters, '/gripper_node/get_parameters')
        self.arm_query = self.speed_query = self.gripper_query = None
        self.node.create_timer(1., self.query_parameters)

    def receive_arm(self, msg):
        self.arm = msg

    def receive_gripper(self, msg):
        self.gripper = msg

    def query_parameters(self):
        # Humble 中任一名称未声明时整次返回空列表；反馈时限与五档速度分开查询并核对返回数量。
        speed_names = [f'profiles.speed_{n}.{key}' for n in range(1,6) for key in ('speed_rad_s','acceleration_rad_s2')]
        if self.arm_query is not None and self.arm_query.done():
            values = self.arm_query.result().values
            self.arm_freshness = values[0].double_value if len(values) == 1 and values[0].type == 3 else None
            self.arm_query = None
        if self.speed_query is not None and self.speed_query.done():
            values = self.speed_query.result().values
            self.speed_levels = ([dict(level=n, speed_rad_s=values[2*n-2].double_value,
                                       acceleration_rad_s2=values[2*n-1].double_value)
                                  for n in range(1,6) if values[2*n-2].type == values[2*n-1].type == 3]
                                 if len(values) == len(speed_names) else [])
            self.speed_query = None
        if self.arm_params.service_is_ready():
            if self.arm_query is None:
                self.arm_query = self.arm_params.call_async(GetParameters.Request(names=['feedback.freshness_s']))
            if self.speed_query is None:
                self.speed_query = self.arm_params.call_async(GetParameters.Request(names=speed_names))
        if self.gripper_query is not None and self.gripper_query.done():
            values = self.gripper_query.result().values
            self.gripper_freshness = values[0].double_value if len(values) == 1 and values[0].type == 3 else None
            self.gripper_query = None
        if self.gripper_query is None and self.gripper_params.service_is_ready():
            self.gripper_query = self.gripper_params.call_async(GetParameters.Request(names=['feedback_max_age_sec']))

    def age(self, msg):
        return (self.node.get_clock().now().nanoseconds - msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)*1e-9

    def devices(self):
        a, g = self.arm, self.gripper
        arm = dict(age_s=None, feedback_fresh=False, reference_valid=False,
                   controller_mode=None, phase=None, busy=False, diagnostic='无反馈')
        gripper = dict(age_s=None, connected=False, initialization=None, busy=False,
                       object_detected=None, position_raw=None)
        if a is not None:
            age = self.age(a)
            arm.update(age_s=age, feedback_fresh=bool(a.feedback_fresh and self.arm_freshness is not None
                                                      and 0 <= age <= self.arm_freshness),
                       reference_valid=a.reference_valid, controller_mode=a.controller_mode,
                       phase=a.phase, busy=a.busy, diagnostic=a.diagnostic)
        if g is not None:
            age = self.age(g)+g.feedback_age_sec
            gripper.update(age_s=age, connected=bool(g.connected and g.feedback_valid and
                                                    self.gripper_freshness is not None and 0 <= age <= self.gripper_freshness),
                           initialization=g.initialization, busy=g.busy, object_detected=g.object_detected,
                           position_raw=g.position_raw)
        return dict(arm=arm, gripper=gripper)

    def active(self):
        try:
            active = dev_site.active_units().intersection(TASKS)
        except (OSError, subprocess.CalledProcessError, KeyError) as error:
            self.error = '任务管理器不可用：'+str(error)
            if isinstance(error, subprocess.CalledProcessError) and error.stderr:
                self.error += ' · '+error.stderr.strip()
            raise
        if self.error and self.error.startswith('任务管理器不可用：'):
            self.error = None
        return active

    def task_state(self):
        try:
            active = self.active()
        except (OSError, subprocess.CalledProcessError, KeyError):
            active = set()
        role = next((r for r in TASKS if r in active), None)
        runs = ROOT/'runs'
        directories = [(r,p) for r in TASKS for p in runs.glob(f'dev-{r}-*')
                       if p.is_dir()]
        directories.sort(key=lambda row: row[1].stat().st_mtime_ns, reverse=True)
        latest = next(((r,p) for r,p in directories if (p/'exit-code').exists()), None)
        last = None
        if latest:
            r,p = latest
            last = dict(role=r, exit_code=int((p/'exit-code').read_text()),
                        result=read_json(p/('row/run-result.json' if r=='row' else 'task/result.json')))
        current = next((p for r,p in directories if r == role), None)
        if current is None and latest:
            current = latest[1]
        log_tail = []
        if current and (current/'operator.log').exists():
            from collections import deque
            with (current/'operator.log').open(errors='replace') as stream:
                log_tail = [line.rstrip() for line in deque(stream, maxlen=20)]
        return dict(running=bool(active), role=role, logdir=str(current) if current else None,
                    progress=read_json(current/'task/progress.json') if current else None,
                    log_tail=log_tail, last=last, error=self.error)

    def state(self):
        return dict(server_id=self.server_id, devices=self.devices(), task=self.task_state(),
                    board_pose=read_json(BOARD/'board-pose.json'), observation=read_json(BOARD/'last-observation.json'),
                    game=read_json(GAME), settings=read_json(SETTINGS, DEFAULT_SETTINGS),
                    speed_levels=self.speed_levels, grip_ready=grip_ready(self.config['grip'], self.pick))

    def start(self, data):
        role = data.get('task')
        if role not in TASKS:
            return 400, dict(error='未知任务')
        for key in ('no_unobserved_motion','accept_unverified_identity'):
            if key in data and type(data[key]) is not bool:
                return 400, dict(error=key+' 须为布尔值')
        if self.active():
            return 409, dict(error='已有实体任务正在运行或停止')
        command = [sys.executable, '-m', 'chess_robot_tasks.dev_site', role, '--no-follow']
        if data.get('no_unobserved_motion'):
            command.append('--no-unobserved-motion')
        if role in dev_site.BOARD_TASKS:
            command.extend(['--speed-level', str(read_json(SETTINGS,DEFAULT_SETTINGS)['speed_level'])])
        if role == 'game-start':
            side = data.get('robot_side')
            if side is not None:
                if side not in ('red','black'):
                    return 400, dict(error='机器人方无效')
                command.extend(['--robot-side',side])
            if data.get('accept_unverified_identity'):
                command.append('--accept-unverified-identity')
        reply = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        if reply.returncode:
            self.error = reply.stderr.strip() or reply.stdout.strip()
            if 'already active' in self.error or 'Resource temporarily unavailable' in self.error:
                return 409, dict(error=self.error)
            return 400, dict(error=self.error)
        self.error = None
        return 202, json.loads(reply.stdout.splitlines()[-1])

    def stop(self):
        tasks = self.active()
        if not tasks:
            return 409, dict(error='当前没有实体任务')
        # 只提交停止作业；任务取消机械臂动作并收尾期间仍显示为运行中。
        for role in tasks:
            subprocess.run(['systemctl','--user','stop','--no-block',dev_site.unit(role)], check=True, capture_output=True, text=True)
        self.error = None
        return 200, dict(stopped=True)

    def end_game(self, data):
        reason = data.get('reason')
        if reason not in ('human_resigned','agreed_draw','aborted'):
            return 400, dict(error='结束原因无效')
        lock = Path(os.environ['XDG_RUNTIME_DIR'])/'chess-robot-dev-site.lock'
        with lock.open('a') as stream:
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return 409, dict(error='实体任务正在启动或维护')
            if self.active():
                return 409, dict(error='实体任务正在运行或停止')
            game = read_json(GAME)
            if not game or game['status'] == 'over':
                return 400, dict(error='没有进行中的棋局')
            game.update(status='over', result=dict(reason=reason,
                        winner=game['robot_side'] if reason=='human_resigned' else None))
            write_json_atomic(GAME, game)
        return 200, dict(game=game)

    def post(self, path, data):
        if path == '/api/task/start':
            return self.start(data)
        if path == '/api/task/stop':
            return self.stop()
        if path == '/api/game/end':
            return self.end_game(data)
        if path == '/api/settings':
            level = data.get('speed_level')
            if type(level) is not int or not 1 <= level <= 5:
                return 400, dict(error='速度档须为 1–5')
            write_json_atomic(SETTINGS, dict(speed_level=level))
            return 200, dict(speed_level=level)
        return 404, dict(error='未知接口')


def handler(console, web, bind):
    class Handler(BaseHTTPRequestHandler):
        def response(self, status, body, mime='application/json; charset=utf-8'):
            if isinstance(body, dict):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type',mime)
            self.send_header('Content-Length',str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def allowed_host(self):
            host = self.headers.get('Host','').split(':')[0]
            if host not in (bind,'127.0.0.1','localhost'):
                self.response(403,dict(error='Host 不允许'))
                return False
            return True

        def do_GET(self):
            if not self.allowed_host():
                return
            if self.path == '/api/state':
                self.response(200,console.state())
                return
            files = {'/':('index.html','text/html'), '/app.js':('app.js','text/javascript'),
                     '/style.css':('style.css','text/css')}
            if self.path in files:
                name,mime = files[self.path]
                self.response(200,(web/name).read_bytes(),mime+'; charset=utf-8')
            else:
                self.response(404,dict(error='未知路径'))

        def do_POST(self):
            if not self.allowed_host():
                return
            if self.headers.get('X-Console-Request') != '1' or self.headers.get_content_type() != 'application/json':
                self.response(403,dict(error='需要控制台 JSON 请求'))
                return
            try:
                length = int(self.headers.get('Content-Length','0'))
                if not 0 < length <= 8192:
                    raise ValueError('请求体须为 1–8192 字节')
                data = json.loads(self.rfile.read(length))
                if not isinstance(data,dict):
                    raise ValueError('请求须为 JSON 对象')
                status, result = console.post(self.path,data)
            except (OSError, subprocess.CalledProcessError, KeyError) as error:
                console.error = '任务管理或状态操作失败：'+str(error)
                if isinstance(error, subprocess.CalledProcessError) and error.stderr:
                    console.error += ' · '+error.stderr.strip()
                status, result = 400, dict(error=console.error)
            except ValueError as error:
                status, result = 400, dict(error=str(error))
            self.response(status,result)

        def log_message(self, format, *args):
            # 轮询状态不逐条打印。
            if self.path != '/api/state':
                super().log_message(format,*args)
    return Handler


def main():
    config = yaml.safe_load((ROOT/'config/board/board.yaml').read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind-address', default=config['console']['bind_address'])
    parser.add_argument('--port', type=int, default=config['console']['port'])
    args = parser.parse_args()
    rclpy.init()
    console = Console(config)
    web = Path(get_package_share_directory('chess_robot_tasks'))/'web/console'
    server = ThreadingHTTPServer((args.bind_address,args.port),handler(console,web,args.bind_address))
    worker = threading.Thread(target=server.serve_forever,daemon=True)
    worker.start()
    print(f'象棋控制台 http://{args.bind_address}:{args.port}',flush=True)
    try:
        rclpy.spin(console.node)
    finally:
        server.shutdown()
        server.server_close()
        worker.join()
        console.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
