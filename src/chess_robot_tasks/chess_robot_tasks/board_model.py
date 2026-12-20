"""棋盘坐标、视觉清点和抓放步骤的纯计算。"""
import json
import math
import os
from collections import Counter
from pathlib import Path
import tempfile

import numpy as np

from .xiangqi_rules import (CLASSES, apply, legal_moves, opening, parse_move,
                            position_from_json, square_name)


def fit_board_pose(rooks, river_ranks, calibration_max_residual_m=.005, piece_radius=.02):
    red = [np.asarray(xy) for label, xy in rooks if label == 'red_rook']
    black = [np.asarray(xy) for label, xy in rooks if label == 'black_rook']
    if len(red) != 2 or len(black) != 2 or len(rooks) != 4:
        raise ValueError('标定需要两枚红车、两枚黑车')
    w = np.mean(black, axis=0)-np.mean(red, axis=0)
    if np.linalg.norm(w) == 0:
        raise ValueError('红黑底线中心重合，无法拟合棋盘')
    w = w / np.linalg.norm(w)
    u = np.array([w[1], -w[0]])
    points = np.array(sorted(red, key=lambda p: p@u) + sorted(black, key=lambda p: p@u))
    f = np.array([0, 8, 0, 8])
    r = np.array([0, 0, 8+river_ranks, 8+river_ranks])
    a, su = np.linalg.lstsq(np.c_[np.ones(4), f], points@u, rcond=None)[0]
    b, sv = np.linalg.lstsq(np.c_[np.ones(4), r], points@w, rcond=None)[0]
    origin = a*u+b*w
    residuals = np.linalg.norm(points-origin-f[:, None]*su*u-r[:, None]*sv*w, axis=1)
    if max(residuals) > calibration_max_residual_m or min(su, sv) <= 2*piece_radius:
        raise ValueError(f'棋盘标定残差 {max(residuals)*1000:.2f} mm，间距 {su*1000:.2f}/{sv*1000:.2f} mm 不符合要求')
    return dict(origin_xy=origin.tolist(), file_axis_xy=u.tolist(), rank_axis_xy=w.tolist(),
                file_spacing_m=float(su), rank_spacing_m=float(sv), river_ranks=river_ranks,
                residuals_m=residuals.tolist())


def square_xy(pose, f, r):
    rank = r+(pose['river_ranks']-1 if r >= 5 else 0)
    return (np.array(pose['origin_xy']) + f*pose['file_spacing_m']*np.array(pose['file_axis_xy'])
            + rank*pose['rank_spacing_m']*np.array(pose['rank_axis_xy'])).tolist()


def board_coords(pose, xy):
    delta = np.asarray(xy)-pose['origin_xy']
    f = delta@np.asarray(pose['file_axis_xy'])/pose['file_spacing_m']
    r = delta@np.asarray(pose['rank_axis_xy'])/pose['rank_spacing_m']
    river = pose['river_ranks']
    if r >= 4+river:
        r -= river-1
    elif r > 4:
        r = 4+(r-4)/river
    return float(f), float(r)


def merge_hypotheses(targets, radius=.012, piece_radius=.02):
    groups = []
    for target in targets:
        point = np.asarray(target['base_surface_center_m'])
        linked = [g for g in groups if any(np.linalg.norm(point-t['base_surface_center_m']) <= radius for t in g)]
        group = [target]
        for old in linked:
            group.extend(old)
            groups.remove(old)
        groups.append(group)
    pieces = []
    for group in groups:
        points = np.array([t['base_surface_center_m'] for t in group])
        votes = Counter(t['class_name'] for t in group)
        label = next((k for k, n in votes.items() if k in CLASSES and n > len(group)/2), 'unknown')
        ambiguous = (np.linalg.norm(points[:, None]-points[None, :], axis=2).max() > piece_radius
                     or len({(t['view_id'], t.get('attempt', 0)) for t in group}) != len(group)
                     or any(t['association_state'] != 'within_view_unique' for t in group))
        pieces.append(dict(base_surface_center_m=np.median(points, axis=0).tolist(),
                           class_name=label, votes=dict(votes), ambiguous=bool(ambiguous)))
    return pieces


def snap(pose, pieces, ratio):
    squares, off_board, ambiguous = {}, [], []
    limit = ratio*min(pose['file_spacing_m'], pose['rank_spacing_m'])
    blocked = set()
    for piece in pieces:
        xy = piece['base_surface_center_m'][:2]
        f, r = board_coords(pose, xy)
        s = round(f), round(r)
        on_grid = 0 <= s[0] <= 8 and 0 <= s[1] <= 9
        inside = -.5 <= f <= 8.5 and -.5 <= r <= 9.5
        if piece.get('ambiguous'):
            # 盘外歧义目标（如堆放的被吃棋子）不影响局面，只作为抓放障碍。
            ambiguous.append(piece if inside else dict(piece, snap_reason='off_board'))
        elif on_grid and np.linalg.norm(np.asarray(xy)-square_xy(pose, *s)) <= limit:
            if s in squares:
                ambiguous.extend([dict(squares.pop(s), snap_reason='duplicate_square'),
                                  dict(piece, snap_reason='duplicate_square')])
                blocked.add(s)
            elif s in blocked:
                ambiguous.append(dict(piece, snap_reason='duplicate_square'))
            else:
                squares[s] = piece
        elif inside:
            ambiguous.append(dict(piece, snap_reason='off_center'))
        else:
            off_board.append(piece)
    return dict(squares=squares, off_board=off_board, ambiguous=ambiguous)


def support_level(piece_top_z, table_z, piece_t, board_t):
    return 'board' if piece_top_z > table_z+piece_t+board_t/2 else 'table'


def finger_rect_clear(target_xy, axis_xy, half_len, half_wid, obstacles_xy, piece_radius):
    axis = np.asarray(axis_xy)
    cross = np.array([-axis[1], axis[0]])
    for obstacle in obstacles_xy:
        delta = np.asarray(obstacle)-target_xy
        dx = max(0., abs(delta@axis)-half_len)
        dy = max(0., abs(delta@cross)-half_wid)
        if math.hypot(dx, dy) <= piece_radius:
            return False
    return True


def choose_yaw(target_xy, obstacles_xy, axes_by_yaw):
    for yaw, geometry in axes_by_yaw.items():
        if finger_rect_clear(target_xy, geometry['axis_xy'], geometry['half_len'],
                             geometry['half_wid'], obstacles_xy, geometry['piece_radius']):
            return yaw
    return None


def board_matches(position, observed, pose=None):
    mismatches = []
    warnings = []
    for s in sorted(set(position.board) | set(observed['squares'])):
        expected = position.board.get(s)
        piece = observed['squares'].get(s)
        label = piece['class_name'] if piece else None
        if not expected or not piece or (label != 'unknown' and CLASSES.get(label) != expected):
            mismatches.append(dict(square=square_name(s), expected=expected, observed=label))
        elif label == 'unknown':
            warnings.append(dict(square=square_name(s), expected=expected, observed=label))
    mismatches.extend(dict(ambiguous=p) for p in observed['ambiguous'] if p.get('snap_reason') != 'off_board')
    return mismatches, warnings


def infer_human_move(position, observed):
    matches = []
    for move in legal_moves(position):
        src, dst = move
        if dst in position.board and CLASSES.get(observed['squares'].get(dst, {}).get('class_name')) != position.board[src]:
            continue
        mismatches, _ = board_matches(apply(position, move), observed)
        if not mismatches:
            matches.append(move)
    if len(matches) == 1:
        return matches[0], []
    mismatches, _ = board_matches(position, observed)
    return None, mismatches or ['未识别唯一合法走法']


def plan_robot_move(position, move, pieces_xyz, pose, discard_free, axes_by_yaw, grip):
    src, dst = map(square_name, move)
    points = dict(pieces_xyz)
    steps = []

    def step(key, xy, level, kind, index=None):
        xyz = points.pop(key)
        obstacles = [p[:2] for p in points.values()]
        pick = choose_yaw(xyz[:2], obstacles, axes_by_yaw)
        place = choose_yaw(xy, obstacles, axes_by_yaw)
        if pick is None or place is None:
            return False
        source_level = support_level(xyz[2], grip['table_z_m'], grip['piece_thickness_m'], grip['board_thickness_m'])
        row = dict(kind=kind, from_xyz=xyz, from_level=source_level, to_xy=xy,
                   to_level=level, pick_yaw=pick, place_yaw=place)
        if index is not None:
            row['discard_index'] = index
        steps.append(row)
        points[key] = [*xy, grip['table_z_m']+grip['piece_thickness_m'] +
                       (grip['board_thickness_m'] if level == 'board' else 0)]
        return True

    if move[1] not in position.board:
        return steps if step(src, square_xy(pose, *move[1]), 'board', 'move') else None
    for index, xy in discard_free:
        points = dict(pieces_xyz)
        steps = []
        if not step(dst, xy, 'table', 'capture_removal', index):
            continue
        points['discard-'+str(index)] = points.pop(dst)
        if step(src, square_xy(pose, *move[1]), 'board', 'move'):
            return steps
    return None


def plan_setup(observed, pose, discard_free, placement_tol):
    expected = opening().board
    squares = dict(observed['squares'])
    done = {s for s, p in squares.items() if CLASSES.get(p['class_name']) == expected.get(s)
            and s in expected and np.linalg.norm(np.asarray(p['base_surface_center_m'][:2])-square_xy(pose, *s)) <= placement_tol}
    pending = list(observed['off_board'])
    off_center = [p for p in observed['ambiguous'] if p.get('snap_reason') == 'off_center']
    steps = []
    skipped = [p for p in observed['ambiguous'] if p.get('snap_reason') != 'off_center']
    free_discards = list(discard_free)

    def destinations(piece):
        return [s for s, label in expected.items() if label == CLASSES.get(piece['class_name']) and s not in squares]

    def add(piece, xy, level, index=None):
        steps.append(dict(kind='move', from_xyz=piece['base_surface_center_m'], to_xy=xy,
                          to_level=level, class_name=piece['class_name'], discard_index=index))

    # 先清理占错位置或偏心的盘内棋子，再从盘外补齐开局。
    for s, piece in list(squares.items()) + [(None, p) for p in off_center]:
        if s in done:
            continue
        if piece['class_name'] not in CLASSES:
            skipped.append(piece)
            continue
        if s is not None:
            squares.pop(s)
        choices = destinations(piece)
        if choices:
            dest = min(choices, key=lambda d: np.linalg.norm(np.asarray(piece['base_surface_center_m'][:2])-square_xy(pose, *d)))
            add(piece, square_xy(pose, *dest), 'board')
            squares[dest] = piece
        elif free_discards:
            index, xy = free_discards.pop(0)
            add(piece, xy, 'table', index)
            pending.append(dict(piece, base_surface_center_m=[*xy, piece['base_surface_center_m'][2]]))
        else:
            if s is not None:
                squares[s] = piece
            skipped.append(piece)
    while True:
        pairs = [(p, s) for p in pending for s in destinations(p)]
        if not pairs:
            break
        piece, dest = min(pairs, key=lambda pair:
            np.linalg.norm(np.asarray(pair[0]['base_surface_center_m'][:2])-square_xy(pose, *pair[1])))
        pending.remove(piece)
        add(piece, square_xy(pose, *dest), 'board')
        squares[dest] = piece
    skipped.extend(p for p in pending if p['class_name'] not in CLASSES)
    return steps, skipped


def reconcile_pending(pending, observed):
    # 只按现场清点判断当前已完成的物理阶段。
    pre = position_from_json(pending['pre'])
    src, dst = parse_move(pending['move'])
    for stage in ('post', 'mid', 'pre'):
        if stage in pending:
            if stage == 'post' and dst in pre.board:
                # 吃子落子须在目标点看到已识别的走子方棋子；源点漏检时不能误判为已落子（同人走吃子推断）。
                piece = observed['squares'].get(dst)
                if piece is None or CLASSES.get(piece['class_name']) != pre.board[src]:
                    continue
            mismatches, _ = board_matches(position_from_json(pending[stage]), observed)
            if not mismatches:
                return stage
    return None


def observation_json(observed):
    return dict(observed, squares={square_name(s): p for s, p in observed['squares'].items()})


def write_json_atomic(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        temp = Path(stream.name)
        try:
            json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
            os.replace(temp, path)
        finally:
            if temp.exists():
                temp.unlink()
