"""象棋棋盘、合法走法及记谱，红方底线为 rank 0。"""
from dataclasses import dataclass

CLASSES = {f'{side}_{name}': code if side == 'red' else code.lower()
           for side in ('red', 'black')
           for name, code in zip(('king', 'advisor', 'elephant', 'horse', 'rook', 'cannon', 'pawn'), 'KABNRCP')}
LABELS = {code: label for label, code in CLASSES.items()}
GLYPHS = dict(zip('KABNRCPkabnrcp', '帥仕相傌俥炮兵將士象馬車砲卒'))
ORTHOGONAL = ((1, 0), (-1, 0), (0, 1), (0, -1))
DIAGONAL = ((1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclass
class Position:
    board: dict
    side: str


def other(side):
    return 'black' if side == 'red' else 'red'


def color(code):
    return 'red' if code.isupper() else 'black'


def square_name(square):
    return chr(97 + square[0]) + str(square[1])


def parse_square(name):
    return ord(name[0]) - 97, int(name[1])


def iccs(move):
    return ''.join(map(square_name, move))


def parse_move(name):
    return parse_square(name[:2]), parse_square(name[2:])


def position_json(pos):
    return dict(board={square_name(s): p for s, p in pos.board.items()}, side=pos.side)


def position_from_json(data):
    return Position({parse_square(s): p for s, p in data['board'].items()}, data['side'])


def opening():
    board = {}
    for rank, codes in ((0, 'RNBAKABNR'), (9, 'rnbakabnr')):
        board.update({(f, rank): p for f, p in enumerate(codes)})
    for rank, code in ((2, 'C'), (7, 'c')):
        board.update({(f, rank): code for f in (1, 7)})
    for rank, code in ((3, 'P'), (6, 'p')):
        board.update({(f, rank): code for f in range(0, 9, 2)})
    return Position(board, 'red')


def inside(f, r):
    return 0 <= f <= 8 and 0 <= r <= 9


def palace(f, r, side):
    return 3 <= f <= 5 and (0 <= r <= 2 if side == 'red' else 7 <= r <= 9)


def pseudo_moves(pos, side):
    board = pos.board
    for (f, r), code in board.items():
        if color(code) != side:
            continue
        piece = code.upper()
        forward = 1 if side == 'red' else -1
        crossed = r >= 5 if side == 'red' else r <= 4
        destinations = []
        if piece in ('R', 'C'):
            for df, dr in ORTHOGONAL:
                x, y = f + df, r + dr
                screen = False
                while inside(x, y):
                    occupant = board.get((x, y))
                    if piece == 'R':
                        destinations.append((x, y))
                        if occupant:
                            break
                    elif screen:
                        if occupant:
                            destinations.append((x, y))
                            break
                    elif occupant:
                        screen = True
                    else:
                        destinations.append((x, y))
                    x += df
                    y += dr
        elif piece == 'N':
            for df, dr in ORTHOGONAL:
                if (f + df, r + dr) not in board:
                    destinations.extend((f + 2*df + sign*dr, r + 2*dr + sign*df)
                                        for sign in (-1, 1))
        elif piece == 'B':
            for df, dr in DIAGONAL:
                x, y = f + 2*df, r + 2*dr
                if (f + df, r + dr) not in board and (y <= 4 if side == 'red' else y >= 5):
                    destinations.append((x, y))
        elif piece == 'P':
            destinations.append((f, r + forward))
            if crossed:
                destinations.extend(((f-1, r), (f+1, r)))
        elif piece in ('K', 'A'):
            directions = ORTHOGONAL if piece == 'K' else DIAGONAL
            destinations.extend((f+df, r+dr) for df, dr in directions if palace(f+df, r+dr, side))
            if piece == 'K':
                for y in range(r+forward, 10 if forward == 1 else -1, forward):
                    if (f, y) in board:
                        if board[(f, y)] == ('k' if side == 'red' else 'K'):
                            destinations.append((f, y))
                        break
        for dst in destinations:
            if inside(*dst) and (dst not in board or color(board[dst]) != side):
                yield (f, r), dst


def apply(pos, move):
    src, dst = move
    board = pos.board.copy()
    board[dst] = board.pop(src)
    return Position(board, other(pos.side))


def in_check(pos, side):
    king = next((s for s, p in pos.board.items() if p == ('K' if side == 'red' else 'k')), None)
    return king is None or any(dst == king for _, dst in pseudo_moves(pos, other(side)))


def legal_moves(pos):
    return [move for move in pseudo_moves(pos, pos.side) if not in_check(apply(pos, move), pos.side)]


def game_result(pos):
    if legal_moves(pos):
        return None
    return dict(winner=other(pos.side), reason='checkmate' if in_check(pos, pos.side) else 'stalemate')


def chinese(pos, move):
    src, dst = move
    piece = pos.board[src]
    red = color(piece) == 'red'
    numbers = '一二三四五六七八九' if red else '123456789'
    file_number = lambda f: numbers[8-f if red else f]
    glyph = GLYPHS[piece]
    same = sorted((r for (f, r), p in pos.board.items() if f == src[0] and p == piece), reverse=red)
    if len(same) == 2:
        prefix = ('前' if src[1] == same[0] else '后') + glyph
    elif len(same) > 2:
        prefix = ('前中后' if len(same) == 3 else '一二三四五')[same.index(src[1])] + glyph
    else:
        prefix = glyph + file_number(src[0])
    if src[1] == dst[1]:
        return prefix + '平' + file_number(dst[0])
    direction = '进' if (dst[1] > src[1]) == red else '退'
    number = file_number(dst[0]) if piece.upper() in ('N', 'A', 'B') else numbers[abs(dst[1]-src[1])-1]
    return prefix + direction + number
