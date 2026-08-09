"""
N-Queens backtracking solver that yields step-by-step events.
"""

from typing import Generator, List, Tuple

Event = Tuple[str, int, int]


def is_safe(cols, col, row):
    for c in range(col):
        r = cols[c]
        if r == -1:
            continue
        if r == row:
            return False
        if abs(r - row) == abs(c - col):
            return False
    return True


def solve_nqueens_events(n, fixed_row=None):
    cols = [-1] * n

    def backtrack(col):
        if col == n:
            return True

        rows_to_try = [fixed_row] if (col == 0 and fixed_row is not None) else range(n)

        for row in rows_to_try:
            if is_safe(cols, col, row):
                cols[col] = row
                yield ("PLACE", row, col)
                solved = yield from backtrack(col + 1)
                if solved:
                    return True
                yield ("REMOVE", row, col)
                cols[col] = -1

        return False

    solved = yield from backtrack(0)
    return cols if solved else []


def run_and_collect(n, fixed_row=None):
    events = []
    gen = solve_nqueens_events(n, fixed_row)
    try:
        while True:
            events.append(next(gen))
    except StopIteration as stop:
        solution = stop.value
    return events, solution


def print_board(cols, n):
    for row in range(n):
        line = ""
        for col in range(n):
            line += " Q " if cols[col] == row else " . "
        print(line)
    print()


def terminal_animation(n, delay=False):
    import time

    cols = [-1] * n
    gen = solve_nqueens_events(n)
    step = 0
    solution = []
    try:
        while True:
            action, row, col = next(gen)
            step += 1
            if action == "PLACE":
                cols[col] = row
            else:
                cols[col] = -1
            print(f"Step {step}: {action} row={row} col={col}")
            print_board(cols, n)
            if delay:
                time.sleep(0.15)
    except StopIteration as stop:
        solution = stop.value

    if solution:
        print(f"Solution found in {step} steps: {solution}")
    else:
        print(f"No solution exists for n={n} (explored {step} steps)")


if __name__ == "__main__":
    import sys

    n = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    slow = "--slow" in sys.argv
    terminal_animation(n, delay=slow)
