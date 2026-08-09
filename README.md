# N-Queens, solved by a robot arm

A simulated UR5 + Robotiq 85 gripper physically places/removes queen
pieces on an 8x8 board while a backtracking solver works through the
N-Queens problem -- so you watch it explore and backtrack live, in 3D,
instead of as a flat board redraw.

## Why it's built this way

The project is split into four independent pieces on purpose, so each
one can be verified in isolation before combining them:

| File | Responsibility | Depends on |
|---|---|---|
| `solver.py` | Pure-Python N-Queens backtracking, yields `PLACE`/`REMOVE` events | nothing (no PyBullet) |
| `robot.py` | UR5+Robotiq85 motion control (load, IK, gripper) | PyBullet only |
| `board.py` | Converts (row, col) squares and supply slots to world coordinates | nothing (no PyBullet) |
| `arm_driver.py` | Glue: consumes solver events, drives the robot via board coordinates | all of the above |

`robot.py` is adapted from
[leesweqq/ur5_grasp_object_pybullet](https://github.com/leesweqq/ur5_grasp_object_pybullet)
-- the IK/gripper/joint-control logic is unchanged from that repo. The
part that's actually new here is the solver and the board/driver glue
that repurposes a generic pick-and-place arm into something that plays
out a search algorithm.

## Setup

```bash
pip install -r requirements.txt
```

You also need the `urdf/` and `meshes/` folders (UR5 + Robotiq 85 model
files) alongside these scripts -- pulled from the reference repo above.

## Run

**1. Verify the solver alone first** (no PyBullet, just terminal output):
```bash
python3 solver.py 8
```
Confirms the backtracking logic and event stream are correct before any
simulation is involved.

**2. Check arm reachability** before trusting the full animation:
```bash
python3 arm_driver.py --check
```
Runs IK against every board square and supply slot and reports any pose
the UR5 can't actually reach. If this reports failures, adjust
`BOARD_CENTER` / `SQUARE_SIZE` / `SUPPLY_CENTER` in `board.py` (make the
board/pile smaller or closer to the base) and re-run until it's clean.

**3. Watch it solve:**
```bash
python3 arm_driver.py --n 8 --delay 0.4
```
`--n` sets the board size (try 6 for a faster/simpler run), `--delay`
controls the pause between PLACE/REMOVE steps so you can actually follow
the animation instead of it flashing by.

## How PLACE/REMOVE maps to arm motion

Every `PLACE(row, col)` event: hover over the next free supply piece →
descend → close gripper → lift → hover over the target square → descend
→ open gripper → lift.

Every `REMOVE(row, col)` event: same motion, but board square → supply
pile (the piece's original slot), because the backtracking solver's
PLACE/REMOVE events are always properly nested (like balanced
parentheses) -- so the supply pile can be treated as a simple LIFO
stack, and the *last* piece placed is always the *next* one removed.

## Known limitations / things to watch for

- **Timing is fixed-step, not motion-complete.** Each `move_arm_ik` call
  sets a target and then steps the simulation a fixed number of times
  (`sim_steps_per_move`) rather than waiting for the arm to actually
  arrive. If pieces look like they're being dropped mid-motion, increase
  `sim_steps_per_move` in `arm_driver.py`.
- **Grip is friction-based, not a fixed constraint.** The Robotiq gripper
  in this repo closes on the piece and relies on contact friction to
  hold it -- if a queen slips during a fast move, reduce `max_velocity`
  in `robot.py` or increase `settle_steps`.
- **n > 8 will need a wider board/pile** -- `board.py`'s defaults assume
  8 slots; check reachability again if you push `--n` higher.
