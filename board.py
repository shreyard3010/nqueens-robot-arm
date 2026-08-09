"""
Board and supply-stack geometry for the N-Queens robot arm demo.
"""

N = 8

SQUARE_SIZE = 0.04
BOARD_CENTER = (0.6, 0.0)
TABLE_Z = 0.65
APPROACH_HEIGHT = 0.25

PUCK_RADIUS = 0.02
PUCK_HEIGHT = 0.025
PUCK_MASS = 0.02

STACK_POS = (0.6, -0.2)


def square_pos(row: int, col: int):
    cx, cy = BOARD_CENTER
    half = (N - 1) / 2.0
    x = cx + (col - half) * SQUARE_SIZE
    y = cy + (row - half) * SQUARE_SIZE
    return (x, y, TABLE_Z)


def stack_pos(index: int):
    sx, sy = STACK_POS
    return (sx, sy, TABLE_Z + index * PUCK_HEIGHT)


def above(pos, extra_height=APPROACH_HEIGHT):
    x, y, z = pos
    return (x, y, z + extra_height)


def all_board_and_supply_positions():
    positions = []
    for row in range(N):
        for col in range(N):
            positions.append((f"square({row},{col})", square_pos(row, col)))
    for index in range(N):
        positions.append((f"stack[{index}]", stack_pos(index)))
    return positions


if __name__ == "__main__":
    xs, ys = [], []
    for _, (x, y, z) in all_board_and_supply_positions():
        xs.append(x)
        ys.append(y)
    print(f"Board+stack x range: {min(xs):.3f} to {max(xs):.3f}")
    print(f"Board+stack y range: {min(ys):.3f} to {max(ys):.3f}")
    print(f"Table z: {TABLE_Z}, approach height: {APPROACH_HEIGHT}")
    print(f"Stack top (index {N-1}) z: {stack_pos(N-1)[2]:.3f}")
