"""
N-Queens, solved by a UR5 robot arm.
"""

import argparse
import time

import pybullet as p
import pybullet_data

import board
from robot import UR5Robotiq85, update_simulation, update_simulation_realtime
from solver import solve_nqueens_events

_HEADLESS = False


def sim_step(steps):
    if _HEADLESS:
        update_simulation(steps)
    else:
        update_simulation_realtime(steps)


GRIPPER_OPEN = 0.085
GRIPPER_CLOSED = 0.035
GRIPPER_CLOSE_FORCE = 8.0

DOWN_ORN = p.getQuaternionFromEuler([3.14159, 0, 0])
SAFE_HOME_POS = (0.6, 0.0, 1.1)
SUCKER_OFFSET = (0, 0, -0.12)


def setup_scene(headless=False):
    global _HEADLESS
    _HEADLESS = headless
    p.connect(p.DIRECT if headless else p.GUI)
    p.setGravity(0, 0, -9.8)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")
    p.loadURDF("table/table.urdf", [0.5, 0, 0], p.getQuaternionFromEuler([0, 0, 0]))
    half = (board.N - 1) / 2.0
    for row in range(board.N):
        for col in range(board.N):
            x, y, z = board.square_pos(row, col)
            color = [0.85, 0.75, 0.55, 1.0] if (row + col) % 2 == 0 else [0.35, 0.25, 0.15, 1.0]
            square = p.createVisualShape(p.GEOM_BOX, halfExtents=[board.SQUARE_SIZE / 2 * 0.95, board.SQUARE_SIZE / 2 * 0.95, 0.002], rgbaColor=color)
            p.createMultiBody(baseVisualShapeIndex=square, basePosition=[x, y, z - 0.001])


def spawn_stack(n):
    piece_ids = []
    for index in range(n):
        x, y, z = board.stack_pos(index)
        col_shape = p.createCollisionShape(p.GEOM_CYLINDER, radius=board.PUCK_RADIUS, height=board.PUCK_HEIGHT)
        vis_shape = p.createVisualShape(p.GEOM_CYLINDER, radius=board.PUCK_RADIUS, length=board.PUCK_HEIGHT, rgbaColor=[0.75, 0.1, 0.15, 1.0])
        body_id = p.createMultiBody(baseMass=board.PUCK_MASS, baseCollisionShapeIndex=col_shape, baseVisualShapeIndex=vis_shape, basePosition=[x, y, z + board.PUCK_HEIGHT / 2])
        piece_ids.append(body_id)
    sim_step(30)
    for index, body_id in enumerate(piece_ids):
        x, y, z = board.stack_pos(index)
        rest_pos = [x, y, z + board.PUCK_HEIGHT / 2]
        p.resetBasePositionAndOrientation(body_id, rest_pos, [0, 0, 0, 1])
        p.resetBaseVelocity(body_id, [0, 0, 0], [0, 0, 0])
        p.changeDynamics(body_id, -1, mass=0)
    return piece_ids


def move_linear(robot, start_pos, end_pos, orn, substeps=15, steps_per_substep=8, carry_piece_id=None):
    for i in range(1, substeps + 1):
        t = i / substeps
        interp = tuple(s + (e - s) * t for s, e in zip(start_pos, end_pos))
        robot.move_arm_ik(interp, orn)
        sim_step(steps_per_substep)
        if carry_piece_id is not None:
            eef = robot.get_current_ee_position()[0]
            piece_pos = (eef[0] + SUCKER_OFFSET[0], eef[1] + SUCKER_OFFSET[1], eef[2] + SUCKER_OFFSET[2])
            p.resetBasePositionAndOrientation(carry_piece_id, piece_pos, [0, 0, 0, 1])
            p.resetBaseVelocity(carry_piece_id, [0, 0, 0], [0, 0, 0])


def move_piece(robot, piece_id, from_pos, to_pos, settle_steps=30):
    hover_from = board.above(from_pos)
    hover_to = board.above(to_pos)
    p.changeDynamics(piece_id, -1, mass=board.PUCK_MASS)
    current = robot.get_current_ee_position()[0]
    move_linear(robot, current, SAFE_HOME_POS, DOWN_ORN)
    move_linear(robot, SAFE_HOME_POS, hover_from, DOWN_ORN)
    move_linear(robot, hover_from, from_pos, DOWN_ORN, substeps=6)
    sim_step(settle_steps)
    move_linear(robot, from_pos, hover_from, DOWN_ORN, substeps=6, carry_piece_id=piece_id)
    move_linear(robot, hover_from, SAFE_HOME_POS, DOWN_ORN, carry_piece_id=piece_id)
    move_linear(robot, SAFE_HOME_POS, hover_to, DOWN_ORN, carry_piece_id=piece_id)
    move_linear(robot, hover_to, to_pos, DOWN_ORN, substeps=6, carry_piece_id=piece_id)
    sim_step(60)
    rest_pos = [to_pos[0], to_pos[1], to_pos[2] + board.PUCK_HEIGHT / 2]
    p.resetBasePositionAndOrientation(piece_id, rest_pos, [0, 0, 0, 1])
    p.resetBaseVelocity(piece_id, [0, 0, 0], [0, 0, 0])
    p.changeDynamics(piece_id, -1, mass=0)
    sim_step(settle_steps)
    move_linear(robot, to_pos, hover_to, DOWN_ORN, substeps=6)
    move_linear(robot, hover_to, SAFE_HOME_POS, DOWN_ORN)


def run_reachability_check(robot):
    print("Checking reachability of all board squares and stack levels...")
    failures = []
    for name, pos in board.all_board_and_supply_positions():
        target = board.above(pos)
        robot.move_arm_ik(target, DOWN_ORN)
        sim_step(600)
        eef_pos = robot.get_current_ee_position()[0]
        err = sum((a - b) ** 2 for a, b in zip(eef_pos, target)) ** 0.5
        if err > 0.02:
            failures.append((name, target, err))
    if failures:
        print(f"{len(failures)} unreachable pose(s):")
        for name, target, err in failures:
            print(f"  {name} at {target}: error={err:.3f}m")
    else:
        print("All board squares and stack levels are reachable. Safe to run the full solve.")
    return failures


def animate_solve(n, step_delay=0.4, headless=False, final_only=False, start_row=None):
    setup_scene(headless=headless)
    robot = UR5Robotiq85([0, 0, 0.62], [0, 0, 0])
    robot.load()
    sim_step(100)
    robot.move_gripper(GRIPPER_OPEN)
    robot.move_arm_ik(SAFE_HOME_POS, DOWN_ORN)
    sim_step(150)
    stack = spawn_stack(n)
    sim_step(30)
    on_board = []

    def grab_top():
        index = len(stack) - 1
        piece_id = stack.pop()
        return piece_id, board.stack_pos(index)

    def return_to_top(piece_id):
        index = len(stack)
        stack.append(piece_id)
        return board.stack_pos(index)

    if final_only:
        from solver import run_and_collect
        events, solution = run_and_collect(n, fixed_row=start_row)
        if not solution:
            print(f"No solution exists with column 0 fixed to row {start_row}.")
            if headless:
                p.disconnect()
            return 0, 0
        step_count = 0
        for col, row in enumerate(solution):
            step_count += 1
            piece_id, from_pos = grab_top()
            move_piece(robot, piece_id, from_pos, board.square_pos(row, col))
            on_board.append(piece_id)
            print(f"Step {step_count}: PLACE queen at row={row} col={col}")
            time.sleep(step_delay)
    else:
        step_count = 0
        for action, row, col in solve_nqueens_events(n, fixed_row=start_row):
            step_count += 1
            target_square = board.square_pos(row, col)
            if action == "PLACE":
                piece_id, from_pos = grab_top()
                move_piece(robot, piece_id, from_pos, target_square)
                on_board.append(piece_id)
                print(f"Step {step_count}: PLACE queen at row={row} col={col}")
            else:
                piece_id = on_board.pop()
                to_pos = return_to_top(piece_id)
                move_piece(robot, piece_id, target_square, to_pos)
                print(f"Step {step_count}: REMOVE queen from row={row} col={col}")
            time.sleep(step_delay)

    print(f"Done in {step_count} steps. {len(on_board)} queens on the board.")
    if headless:
        p.disconnect()
        return step_count, len(on_board)
    print("Simulation will stay open -- close the window to exit.")
    while True:
        sim_step(240)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--n", type=int, default=board.N)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--delay", type=float, default=0.4)
    parser.add_argument("--final", action="store_true")
    parser.add_argument("--start-row", type=int, default=None)
    args = parser.parse_args()

    if args.start_row is not None and not (0 <= args.start_row < args.n):
        print(f"--start-row must be between 0 and {args.n - 1} for n={args.n}")
        return

    if args.check:
        setup_scene()
        robot = UR5Robotiq85([0, 0, 0.62], [0, 0, 0])
        robot.load()
        sim_step(100)
        run_reachability_check(robot)
        input("Press Enter to close...")
        return

    animate_solve(args.n, step_delay=args.delay, final_only=args.final, start_row=args.start_row)


if __name__ == "__main__":
    main()
