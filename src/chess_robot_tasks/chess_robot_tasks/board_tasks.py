"""开发栈棋盘任务，所有实体动作沿用 RealIO。"""
import argparse
import json
import math
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
import yaml

from . import board_model as bm, xiangqi_rules as rules, xiangqi_engine as engine
from .demo import (complete_detection, distance, execution_blockers, ObservationUnavailable, pick_target_observation,
                   qualified_row_observation, qualified_scene_window, qualified_target)
from .opening_geometry import box_overlaps_footprint, projected_footprint
from .ros_io import RealIO, GetParameters, detection_box, position, yawed_orientation

POSE = Path('state/board/board-pose.json')
OBSERVATION = Path('state/board/last-observation.json')
GAME = Path('state/game/current.json')


def read_json(path):
    return json.loads(path.read_text()) if path.exists() else None


def grip_ready(grip, config):
    return (all(grip[k] is not None for k in ('open_raw', 'finger_outer_half_span_m', 'finger_inner_half_gap_m'))
            and grip['finger_inner_half_gap_m'] >= config['measured']['piece_radius_m']+config['descent_tolerance_m'])


def require_identity(current, prior):
    if tuple(current['scene_identity'][2:]) != tuple(prior['scene_identity'][2:]):
        raise RuntimeError('相机或场景来源已变化')


class BoardMover:
    def __init__(self, io, grip):
        self.io = io
        self.c = io.demo
        self.grip = grip
        self.radius = self.c['measured']['piece_radius_m']
        self.margin = (2*self.c['descent_tolerance_m'] +
                       2*math.sin(io.c['rotation_tolerance_rad']/2)*grip['finger_outer_half_span_m'])
        self.base = self.c['pick_orientation_xyzw']
        self.object_state = 'empty'
        # 从现有夹指联合 hull 得到 TCP 局部开合轴及横向半宽。
        guard = io.transfer_guard
        inverse = np.linalg.inv(np.asarray(guard['tcp']).reshape(4, 4))
        hulls = [np.asarray(h['vertices']) for h in guard['hulls'] if h.get('role') == 'finger_assembly']
        local = [(inverse@np.c_[h, np.ones(len(h))].T).T[:, :3] for h in hulls]
        # 横向半宽只取竖直下降时可能低于邻子顶面的指体截面（同 finger_neighbor_envelope 的 section，
        # 含穿过截面的棱）：截面高度 = 盘上邻子顶面相对裸桌抓取 TCP 的高度 + 2 倍下降容差，单位 m。
        cap = (self.c['table_z_m']+self.c['board_thickness_m']+self.c['piece_thickness_m']
               - self.c['nominal_pick_tcp_base_z_m'] + 2*self.c['descent_tolerance_m'])
        from scipy.spatial import ConvexHull
        from scipy.spatial.transform import Rotation
        self.axes = {}
        for yaw in [0, *self.c['pick_yaw_rechecks_deg']]:
            rotation = Rotation.from_quat(yawed_orientation(self.base, yaw))
            world = [rotation.apply(h) for h in local]
            direction = np.mean(world[0][:, :2],axis=0)-np.mean(world[1][:, :2],axis=0)
            direction /= np.linalg.norm(direction)
            cross = np.array([-direction[1],direction[0]])
            section = []
            for body in world:
                section.append(body[body[:, 2] <= cap, :2])
                faces = ConvexHull(body).simplices
                start, end = body[faces].reshape(-1, 3), body[np.roll(faces, 1, axis=1)].reshape(-1, 3)
                crossing = (start[:, 2]-cap)*(end[:, 2]-cap) < 0
                start, end = start[crossing], end[crossing]
                t = (cap-start[:, 2])/(end[:, 2]-start[:, 2])
                section.append(start[:, :2]+t[:, None]*(end[:, :2]-start[:, :2]))
            width = float(np.max(np.abs(np.concatenate(section)@cross)))
            self.axes[yaw] = dict(axis_xy=direction.tolist(),
                                  half_len=grip['finger_outer_half_span_m']+self.margin,
                                  half_wid=width+self.margin, piece_radius=self.radius)
        io.support_extra_m = self.c['board_thickness_m']

    def level(self, xyz):
        return bm.support_level(xyz[2], self.c['table_z_m'], self.c['piece_thickness_m'], self.c['board_thickness_m'])

    def height(self, level):
        return self.c['board_thickness_m'] if level == 'board' else 0.

    def air(self, xy, object_state):
        io = self.io
        self.xy = list(xy)
        target = [*xy, self.c['transfer_tcp_base_z_m']]
        self.object_state = object_state
        io.at_home = False
        io.held = object_state == 'held'
        if object_state == 'empty' and io.guarded_client is not None:
            io.arm_request('PREGRASP', target, False, constraints=dict(min_tcp_z_m=io.held_transfer_minimum()))
        else:
            io.move('PREGRASP', target, object_state)

    def vertical(self, op, z, object_state, before_send=None):
        io = self.io
        current = position(io.pair()[0])
        if distance(current[:2], self.xy) > .003:
            raise RuntimeError('竖直抓放 XY 偏差超过 3 mm')
        io.at_home = False
        io.held = object_state == 'held'
        self.object_state = object_state
        io.arm_request(op, [*current[:2], z], False, before_send=before_send)

    def orientation(self, yaw):
        self.yaw = yaw
        self.io.active_orientation_xyzw = yawed_orientation(self.base, yaw)

    def clear(self, xy, obstacles):
        geometry = self.axes[self.yaw]
        return bm.finger_rect_clear(xy, geometry['axis_xy'], geometry['half_len'],
                                    geometry['half_wid'], obstacles, self.radius)

    def overlap(self, frame, xy, level):
        shape = self.axes[self.yaw]
        axis = np.asarray(shape['axis_xy'])
        cross = np.array([-axis[1], axis[0]])
        signs = [(-1,-1), (-1,1), (1,1), (1,-1)]
        rect = [a*shape['half_len']*axis+b*shape['half_wid']*cross for a,b in signs]
        square = np.asarray(signs)*(self.c['pick_view_side_m']/2)
        support = self.c['table_z_m']+self.height(level)
        heights = (support-self.margin, support+self.c['piece_thickness_m']+self.margin)
        camera = self.io.base_camera_transform(frame)
        try:
            polygons = [projected_footprint(xy, points, heights, camera, frame['source_K'])
                        for points in (rect, square)]
        except ValueError as error:
            raise ObservationUnavailable(str(error)) from error
        if any(np.any(poly < 10) or np.any(poly >= np.asarray(frame['image_size'])-10) for poly in polygons):
            raise ObservationUnavailable('抓放包络未完全进入图像（10 px 边界）')
        # 观察方框只要求完整入图；未定位框仅与夹指扫掠矩形（含目标棋子）相交时才视为可能障碍。
        return lambda d: box_overlaps_footprint(detection_box(d), polygons[0])

    def pick_window(self, seed, reuse_recent=False):
        n, span = pick_target_observation(self.c)
        frames = self.io.observe(duration_s=span, min_frames=n, reuse_recent=reuse_recent)
        overlaps = {}
        for frame in frames:
            matches = [d for d in frame['detections'] if complete_detection(d) and
                       distance(d['base_surface_center_m'], seed['base_surface_center_m']) <= self.c['reassociate_radius_m']]
            xyz = matches[0]['base_surface_center_m'] if len(matches) == 1 else seed['base_surface_center_m']
            overlaps[frame['stamp_ns']] = self.overlap(frame, xyz[:2], self.level(xyz))
        return qualified_target(self.c, seed, frames, geometry_only=True,
                                neighbor_conflict=lambda p, q: not self.clear(p[:2], [q[:2]]),
                                unlocated_overlap=lambda f,d: overlaps[f['stamp_ns']](d),
                                min_frames=n, min_span_s=span)

    def pick(self, seed_xyz, yaw):
        io = self.io
        self.orientation(yaw)
        seed = dict(base_surface_center_m=seed_xyz, class_name='unknown')
        for attempt in range(self.c['target_recheck_attempts']+1):
            self.air(seed['base_surface_center_m'][:2], 'empty')
            measured = self.pick_window(seed)
            if 'scene_identity' in seed:
                require_identity(measured, seed)
            xyz = measured['base_surface_center_m']
            if distance(xyz[:2], self.xy) <= self.c['descent_tolerance_m']:
                break
            seed = measured
        else:
            raise ObservationUnavailable('抓取位置复核耗尽，偏差超过下降容差')
        level = self.level(xyz)
        z = self.c['nominal_pick_tcp_base_z_m']+self.height(level)
        io.gripper_move(self.grip['open_raw'], False)

        def refresh():
            nonlocal measured
            latest = self.pick_window(measured, reuse_recent=True)
            require_identity(latest, measured)
            if (distance(latest['base_surface_center_m'], xyz) > self.c['descent_tolerance_m'] or
                    distance(latest['base_surface_center_m'][:2], self.xy) > self.c['descent_tolerance_m']):
                raise ObservationUnavailable('下降前棋子位置已变化')
            io.check_descent_age(latest['last_stamp_ns'])
            measured = latest

        self.vertical('DESCEND', z, 'empty', refresh)
        self.object_state = 'unknown'
        io.grasp()
        self.vertical('RETREAT', self.c['transfer_tcp_base_z_m'], 'held')
        return measured

    def clear_window(self, xy, level, source, reuse_recent=False):
        def frame_filter(frame):
            overlap = self.overlap(frame, xy, level)
            points = [d['base_surface_center_m'][:2] for d in frame['detections'] if complete_detection(d)]
            if any(distance(p, xy) <= 2*self.radius for p in points) or not self.clear(xy, points):
                raise ObservationUnavailable('放置位置或夹指包络内有棋子')
            return not any(not complete_detection(d) and overlap(d) for d in frame['detections'])

        frames = self.io.observe(frame_filter=frame_filter, reuse_recent=reuse_recent)
        evidence = qualified_scene_window(frames)
        require_identity(evidence, source)
        self.io.check_descent_age(evidence['last_stamp_ns'])

    def place(self, xy, level, yaw, source):
        io = self.io
        self.orientation(yaw)
        self.air(xy, 'held')
        self.clear_window(xy, level, source)
        z = self.c['nominal_pick_tcp_base_z_m']+self.height(level)
        self.vertical('DESCEND', z, 'held', lambda: self.clear_window(xy, level, source, True))
        io.verify_row_release_pose([*xy, z])
        self.object_state = 'unknown'
        io.release(raw=self.grip['open_raw'])
        self.vertical('RETREAT', self.c['transfer_tcp_base_z_m'], 'released_unverified')
        frames = io.observe(duration_s=self.c['row_verification']['window_s'],
                            window_validator=lambda window: qualified_row_observation(self.c, xy, window))
        measured = qualified_row_observation(self.c, xy, frames)
        require_identity(measured, source)
        p = measured['base_surface_center_m']
        expected_z = source['base_surface_center_m'][2]+self.height(level)-self.height(self.level(source['base_surface_center_m']))
        if (measured['first_stamp_ns'] <= io.last_placement_stamp or
                distance(p[:2], xy) > self.c['row_placement_tolerance_m'] or abs(p[2]-expected_z) > .003):
            raise ObservationUnavailable('释放后位置、顶面高度或观察时间不符合放置要求')
        if io.gripper_state(idle=True).object_detected:
            raise RuntimeError('释放后夹爪仍检测到物体')
        self.object_state = 'empty'
        return measured

    def execute(self, step):
        source = self.pick(step['from_xyz'], step['pick_yaw'])
        return self.place(step['to_xy'], step['to_level'], step['place_yaw'], source)


class BoardTask:
    def __init__(self, io, args, settings):
        self.io = io
        self.args = args
        self.settings = settings
        self.c = io.demo
        self.radius = self.c['measured']['piece_radius_m']
        self.pose = read_json(POSE)
        self.scan_number = 0
        self.game = None
        self.mover = None

    def progress(self, stage, **detail):
        self.io.log_event('BOARD_TASK', level='error' if stage=='任务故障' else 'info',
                          task=self.args.task, stage=stage, **detail)
        bm.write_json_atomic(self.io.out/'progress.json', dict(task=self.args.task, stage=stage,
                             detail=detail, updated_ns=time.time_ns()))

    def scan(self):
        self.progress('扫描工作区')
        self.io.home(reuse_verified_home=True)
        self.scan_number += 1
        report = self.io.scan(force_fresh=True, directory_name=f'scan-{self.scan_number}', recheck_unlocated=False)
        self.pieces = bm.merge_hypotheses(report['target_hypotheses'], self.c['reassociate_radius_m'], self.radius)
        return self.observe_board()

    def observe_board(self):
        self.observed = bm.snap(self.pose, self.pieces, self.settings['board']['snap_radius_ratio']) if self.pose else None
        data = dict(pieces=self.pieces, updated_ns=time.time_ns())
        if self.observed is not None:
            data.update(bm.observation_json(self.observed))
        bm.write_json_atomic(OBSERVATION, data)
        return self.observed

    def calibrate(self):
        self.scan()
        rooks = [p for p in self.pieces if p['class_name'] in ('red_rook','black_rook') and not p['ambiguous']]
        spec = self.settings['board']
        pose = bm.fit_board_pose([(p['class_name'], p['base_surface_center_m'][:2]) for p in rooks],
                                 spec['river_ranks'], spec['calibration_max_residual_m'], self.radius)
        expected_z = self.c['table_z_m']+self.c['board_thickness_m']+self.c['piece_thickness_m']
        tops = [p['base_surface_center_m'][2] for p in rooks]
        for top in tops:
            if abs(top-expected_z) > .003:
                raise RuntimeError(f'实测棋盘上棋子顶面 {top*1000:.2f} mm，与配置棋盘厚 {self.c["board_thickness_m"]*1000:g} mm 不符，请核对 board_thickness_m')
        self.pose = dict(pose, measured_rook_top_z_m=tops)
        bm.write_json_atomic(POSE, self.pose)
        self.observe_board()
        return dict(status='COMPLETE')

    def free_discards(self):
        used = self.game.get('discard_used', []) if self.game else []
        slots = enumerate(self.settings['board']['discard_squares'])
        return [(i, xy) for i, s in slots if i not in used
                for xy in [bm.square_xy(self.pose, *s)]
                if not any(distance(p['base_surface_center_m'][:2], xy) <= 2*self.radius for p in self.pieces)]

    def setup(self):
        game = read_json(GAME)
        if game and game['status'] != 'over':
            bm.write_json_atomic(GAME, dict(game, status='over', result=dict(reason='aborted_by_setup', winner=None)))
        self.scan()
        steps, skipped = bm.plan_setup(self.observed, self.pose, self.free_discards(), self.c['row_placement_tolerance_m'])
        for step in steps:
            sources = [p for p in self.pieces if p['class_name']==step['class_name'] and
                       distance(p['base_surface_center_m'][:2], step['from_xyz'][:2]) <= self.c['reassociate_radius_m']]
            if not sources:
                continue
            source = min(sources, key=lambda p: distance(p['base_surface_center_m'][:2], step['from_xyz'][:2]))
            obstacles = [p['base_surface_center_m'][:2] for p in self.pieces if p is not source]
            pick = bm.choose_yaw(source['base_surface_center_m'][:2], obstacles, self.mover.axes)
            place = bm.choose_yaw(step['to_xy'], obstacles, self.mover.axes)
            if pick is None or place is None:
                skipped.append(source)
                continue
            self.progress('摆棋子', destination=step['to_xy'], class_name=step['class_name'])
            measured = self.mover.execute(dict(step, from_xyz=source['base_surface_center_m'], pick_yaw=pick, place_yaw=place))
            source['base_surface_center_m'] = measured['base_surface_center_m']
            self.observe_board()
        self.scan()
        mismatches, warnings = bm.board_matches(rules.opening(), self.observed, self.pose)
        for s, p in self.observed['squares'].items():
            if rules.opening().board.get(s) is not None and (p['class_name'] == 'unknown' or
                    distance(p['base_surface_center_m'][:2], bm.square_xy(self.pose,*s)) > self.c['row_placement_tolerance_m']):
                mismatches.append(dict(square=rules.square_name(s), reason='身份或中心偏差未达到摆棋要求'))
        return dict(status='PARTIAL' if mismatches else 'COMPLETE', mismatches=mismatches,
                    warnings=warnings, skipped=skipped)

    def save_game(self):
        bm.write_json_atomic(GAME, self.game)

    def commit(self, pos, move):
        self.game['moves'].append(dict(iccs=rules.iccs(move), chinese=rules.chinese(pos, move)))
        pos = rules.apply(pos, move)
        self.game['position'] = rules.position_json(pos)
        self.game['result'] = rules.game_result(pos)
        self.game['status'] = ('over' if self.game['result'] else
                               'awaiting_robot' if pos.side == self.game['robot_side'] else 'awaiting_human')
        self.game.pop('pending', None)
        self.save_game()
        return pos

    def start_game(self):
        self.scan()
        pos = rules.opening()
        mismatches, warnings = bm.board_matches(pos, self.observed, self.pose)
        if mismatches or (warnings and not self.args.accept_unverified_identity):
            self.progress('开局核对未通过', mismatches=mismatches, warnings=warnings)
            return dict(status='PARTIAL', mismatches=mismatches, warnings=warnings)
        robot_side = self.args.robot_side or min(('red','black'), key=lambda side:
            np.linalg.norm(bm.square_xy(self.pose, 4, 0 if side == 'red' else 9)))
        self.game = dict(position=rules.position_json(pos), robot_side=robot_side, moves=[], discard_used=[],
                         status='awaiting_robot' if robot_side == 'red' else 'awaiting_human', result=None)
        self.save_game()
        if robot_side == 'red':
            return self.robot_move(pos)
        return dict(status='COMPLETE', warnings=warnings)

    def pending(self, pos, move, steps, manual=False):
        pending = dict(move=rules.iccs(move), chinese=rules.chinese(pos,move), pre=rules.position_json(pos),
                       post=rules.position_json(rules.apply(pos, move)), steps=steps, manual=manual)
        if not manual and move[1] in pos.board:
            mid = rules.Position(dict(pos.board), pos.side)
            mid.board.pop(move[1])
            pending['mid'] = rules.position_json(mid)
        if steps and 'discard_index' in steps[0]:
            pending['discard_index'] = steps[0]['discard_index']
        self.game.update(status='robot_move_incomplete' if manual else 'robot_moving', pending=pending)
        self.save_game()

    def manual(self, pos, move):
        self.pending(pos, move, [], manual=True)
        self.progress('请代机器人走 '+rules.chinese(pos, move)+'，完成后点核对棋盘', move=rules.iccs(move))
        return dict(status='PARTIAL', manual=True, move=rules.iccs(move), chinese=rules.chinese(pos,move))

    def points(self, pos):
        points = {rules.square_name(s): p['base_surface_center_m'] for s,p in self.observed['squares'].items()}
        for s in pos.board:
            points.setdefault(rules.square_name(s), [*bm.square_xy(self.pose,*s),
                self.c['table_z_m']+self.c['board_thickness_m']+self.c['piece_thickness_m']])
        points.update({f'off-{i}': p['base_surface_center_m'] for i,p in enumerate(self.observed['off_board'])})
        # 歧义目标（已核对时仅剩盘外）同样作为夹指障碍。
        points.update({f'amb-{i}': p['base_surface_center_m'] for i,p in enumerate(self.observed['ambiguous'])})
        return points

    def robot_move(self, pos):
        mismatches, warnings = bm.board_matches(pos, self.observed, self.pose)
        if mismatches:
            return dict(status='PARTIAL', mismatches=mismatches, warnings=warnings)
        moves = rules.legal_moves(pos)
        if not moves:
            self.game.update(status='over', result=rules.game_result(pos))
            self.save_game()
            return dict(status='COMPLETE')
        points = self.points(pos)
        grip = dict(self.c, **self.settings['grip'])
        discards = self.free_discards()
        def plan(move, free):
            return bm.plan_robot_move(pos, move, points, self.pose, free, self.mover.axes, grip)
        candidates = {move: steps for move in moves if (steps := plan(move, discards)) is not None}
        limit = self.settings['engine']['time_limit_s']
        if not candidates:
            return self.manual(pos, engine.search(pos, limit))
        move = engine.search(pos, limit, root_moves=candidates)
        steps = candidates[move]
        if move[1] in pos.board:
            # 弃子槽先验证纯规划，拒绝则换下一个配置槽。
            for slot in discards:
                steps = plan(move, [slot])
                if steps is None:
                    continue
                self.mover.orientation(steps[0]['place_yaw'])
                result = self.io.arm_request('PREGRASP', [*slot[1], self.c['transfer_tcp_base_z_m']],
                                             True, allow_plan_rejection=True)
                if result.code == 0:
                    break
            else:
                return self.manual(pos, move)
        self.pending(pos, move, steps)
        return dict(self.finish_move(pos, move, steps), warnings=warnings)

    def record_discard(self, index):
        if index is not None and index not in self.game['discard_used']:
            self.game['discard_used'].append(index)
            self.save_game()

    def finish_move(self, pos, move, steps):
        for step in steps:
            self.progress('移走被吃棋子' if step['kind']=='capture_removal' else '机器人走棋',
                          move=rules.iccs(move), step=step)
            measured = self.mover.execute(step)
            if step['kind'] == 'capture_removal':
                self.record_discard(step['discard_index'])
            self.game['pending']['verified_step'] = step['kind']
            self.game['pending']['measurement'] = measured
            self.save_game()
        self.commit(pos, move)
        return dict(status='COMPLETE')

    def turn(self):
        self.game = read_json(GAME)
        if self.game is None or self.game['status']=='over':
            raise RuntimeError('没有进行中的棋局')
        self.scan()
        pos = rules.position_from_json(self.game['position'])
        if self.game['status'] in ('robot_moving','robot_move_incomplete'):
            pending = self.game['pending']
            stage = bm.reconcile_pending(pending, self.observed)
            move = rules.parse_move(pending['move'])
            if stage in ('mid','post') and 'discard_index' in pending:
                index = pending['discard_index']
                xy = bm.square_xy(self.pose,*self.settings['board']['discard_squares'][index])
                if any(distance(p['base_surface_center_m'][:2],xy) <= 2*self.radius for p in self.pieces):
                    self.record_discard(index)
            if stage == 'post':
                self.commit(pos, move)
                return dict(status='COMPLETE')
            if stage == 'mid':
                if pending['manual']:
                    return dict(status='PARTIAL', manual=True, move=pending['move'])
                step = dict(pending['steps'][-1], from_xyz=self.observed['squares'][move[0]]['base_surface_center_m'])
                self.game['status'] = 'robot_moving'
                self.save_game()
                return self.finish_move(pos, move, [step])
            if stage != 'pre':
                mismatches = {key: bm.board_matches(rules.position_from_json(pending[key]), self.observed, self.pose)[0]
                              for key in ('pre','mid','post') if key in pending}
                if not mismatches['post']:
                    # 落子后局面只差吃子目标点身份：说明原因，请人工核对该棋子或重新扫描。
                    mismatches['post'] = [dict(square=rules.square_name(move[1]), reason='吃子目标点棋子身份未识别')]
                return dict(status='PARTIAL', mismatches=mismatches)
            self.game.update(status='awaiting_robot')
            self.game.pop('pending',None)
            self.save_game()
        if self.game['status']=='awaiting_human':
            move, mismatches = bm.infer_human_move(pos, self.observed)
            if move is None:
                return dict(status='PARTIAL', mismatches=mismatches)
            pos = self.commit(pos, move)
        if self.game['status']=='awaiting_robot':
            return self.robot_move(pos)
        return dict(status='COMPLETE')

    def run(self):
        if self.args.task == 'scan':
            self.scan()
            return dict(status='COMPLETE')
        if self.args.task == 'calibrate':
            return self.calibrate()
        if self.pose is None:
            raise RuntimeError('请先标定棋盘')
        if not grip_ready(self.settings['grip'], self.c):
            raise RuntimeError('请实测并填写 config/board/board.yaml 的 grip 开度及夹指跨度，内间距须满足棋子半径与下降容差')
        self.mover = BoardMover(self.io, self.settings['grip'])
        return {'setup':self.setup, 'game-start':self.start_game, 'game-turn':self.turn}[self.args.task]()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('task', choices=('scan','calibrate','setup','game-start','game-turn'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speed-level', type=int, choices=range(1,6), default=2)
    parser.add_argument('--robot-side', choices=('red','black'))
    parser.add_argument('--accept-unverified-identity', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    io = task = None
    try:
        settings = yaml.safe_load(Path('config/board/board.yaml').read_text())
        config = json.loads(Path(settings['pick_config']).read_text())
        config['row_speedups'] = ['guarded-moves']
        # 与 ros_io.execute 相同：操作设备前先应用抓放配置的执行条件。
        blockers = execution_blockers(config)
        if blockers:
            raise RuntimeError('; '.join(blockers))
        rclpy.init()
        io = RealIO(config, args.output)
        signal.signal(signal.SIGINT, lambda *_: setattr(io, 'abort', True))
        signal.signal(signal.SIGTERM, lambda *_: setattr(io, 'abort', True))
        task = BoardTask(io, args, settings)
        profile = f'speed_{args.speed_level}'
        names = ['profiles.names', f'profiles.{profile}.speed_rad_s', f'profiles.{profile}.acceleration_rad_s2']
        values = io.wait(io.params.call_async(GetParameters.Request(names=names)),5).values
        # Humble 中任一名称未声明时整次返回空列表。
        if (len(values) != 3 or values[0].type != 9 or profile not in values[0].string_array_value
                or any(v.type != 3 for v in values[1:])):
            raise RuntimeError('机械臂未加载五档速度：正常停机后用 run_dev_site.sh start 重启开发栈')
        io.log_event('BOARD_SPEED', profile=profile, speed_rad_s=values[1].double_value, acceleration_rad_s2=values[2].double_value)
        io.c['profile'] = profile
        io.support_extra_m = config['board_thickness_m']
        io.c['min_tcp_z_m'] = io.held_transfer_minimum()
        io.connect_guarded_moves()
        io.startup_precheck(config)
        io.home(reuse_measured_home=True)
        io.precheck()
        result = task.run()
        io.home()
        task.progress('任务完成' if result['status']=='COMPLETE' else '任务未完成', **result)
        bm.write_json_atomic(io.out/'result.json', result)
        return 0 if result['status']=='COMPLETE' else 3
    except Exception as error:
        result = dict(status='FAULT', error='棋盘任务失败：'+str(error))
        try:
            if io is not None:
                io.halt(task.mover.object_state if task and task.mover else 'empty')
            if task and task.game and task.game['status']=='robot_moving':
                task.game['status']='robot_move_incomplete'
                task.save_game()
        finally:
            bm.write_json_atomic(args.output/'result.json', result)
            if task:
                task.progress('任务故障', **result)
        raise
    finally:
        if io is not None:
            io.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
