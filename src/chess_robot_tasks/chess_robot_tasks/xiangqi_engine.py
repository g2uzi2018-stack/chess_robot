"""确定性的浅层迭代加深搜索（叶节点续搜吃子），第一层始终完整搜索。"""
import time

from .xiangqi_rules import apply, color, iccs, in_check, legal_moves, pseudo_moves

VALUES = dict(K=10000, R=900, C=450, N=400, B=200, A=200, P=100)
MATE = 100000


def evaluate(pos):
    score = 0
    for (f, r), code in pos.board.items():
        side = color(code)
        advance = r if side == 'red' else 9-r
        value = VALUES[code.upper()]
        if code.upper() == 'P':
            value += advance*8 + (30 if advance >= 5 else 0)
        elif code.upper() in ('N', 'C', 'R'):
            value += (4-abs(f-4))*4
        score += value if side == pos.side else -value
    return score


def ordered(pos, moves):
    return sorted(moves, key=lambda m: (-VALUES.get(pos.board.get(m[1], '').upper(), 0), iccs(m)))


def search(pos, time_limit_s, root_moves=None):
    moves = ordered(pos, legal_moves(pos) if root_moves is None else root_moves)
    if not moves:
        return None
    deadline = time.monotonic() + time_limit_s

    def quiesce(position, alpha, beta, timed):
        if timed and time.monotonic() >= deadline:
            raise TimeoutError
        stand = evaluate(position)
        if stand >= beta:
            return stand
        alpha = max(alpha, stand)
        captures = [m for m in pseudo_moves(position, position.side) if m[1] in position.board]
        for move in ordered(position, captures):
            child = apply(position, move)
            if in_check(child, position.side):
                continue
            value = -quiesce(child, -beta, -alpha, timed)
            if value >= beta:
                return value
            alpha = max(alpha, value)
        return alpha

    def negamax(position, depth, alpha, beta, ply, timed):
        if timed and time.monotonic() >= deadline:
            raise TimeoutError
        # 叶节点只续搜吃子，避免停在对方可立即回吃的局面；将死/困毙由上一层生成着法时判定，
        # 根节点子局面（第一层不限时）及被将军的叶节点单独判定，保证一步杀不受时限影响、浅层也能看到被杀。
        if depth == 0:
            if (ply == 1 or in_check(position, position.side)) and not legal_moves(position):
                return -MATE + ply
            return quiesce(position, alpha, beta, timed)
        candidates = legal_moves(position)
        if not candidates:
            return -MATE + ply
        best = -MATE
        for move in ordered(position, candidates):
            value = -negamax(apply(position, move), depth-1, -beta, -alpha, ply+1, timed)
            best = max(best, value)
            alpha = max(alpha, value)
            if alpha >= beta:
                break
        return best

    best = moves[0]
    for depth in range(1, 5):
        score = -MATE
        choice = best
        try:
            for move in moves:
                value = -negamax(apply(pos, move), depth-1, -MATE, -score, 1, depth > 1)
                if value > score:
                    score, choice = value, move
        except TimeoutError:
            break
        best = choice
        if score >= MATE-depth or time.monotonic() >= deadline:
            break
        moves = [best] + [move for move in moves if move != best]
    return best
