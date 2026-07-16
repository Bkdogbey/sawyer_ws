# Sawyer Demo Runbook

Runs entirely from the `src/tasks/` directory inside the Docker container.

---

## Connect to the Robot

From the host machine (`/home/pi/sawyer_ws`):

```bash
./sawyer_shell.sh
```

This starts the `sawyer_noetic` container (if not already running) and drops you into a shell with ROS and the workspace sourced. The robot must be powered on and connected via Ethernet before running any scripts.

Then navigate to tasks:

```bash
cd /root/sawyer_ws/src/tasks
```

---

## One-Time Setup (Before Demo Day)

### Record pick-and-place waypoints

```bash
python3 setup_waypoints.py --out waypoints.json
```

The arm floats in zero-torque gravity comp. Guide it to each pose and press Enter — the arm locks briefly to record a stable position. The gripper is exercised at PICK (closes) and PLACE (opens).

1. **HOME** — safe neutral pose above the table
2. **PICK** — at object level, ready to grip (gripper closes)
3. **LIFT** — raised safe-transit height above PICK
4. **PLACE** — destination drop-off position (gripper opens)

Verify (no motion):

```bash
python3 task1_shelf_pick_place.py --waypoints waypoints.json --dry-run
```

### Record tissue pick-and-place waypoints

```bash
python3 setup_tissue_waypoints.py --out tissue_waypoints.json
```

Same gravity comp recording. Records:
python3 setup_tissue_waypoints.py --out tissue_waypoints.json
1. **HOME** — safe neutral pose
2. **TRAY** — above the drop tray (gripper opens to verify)
3. **LIFT** — raised transit height
4. **TISSUE 1, 2, 3, ...** — each tissue position (gripper closes to verify). Type `done` when finished.

Verify:

```bash
python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json --dry-run
```

### Calibrate vision grasp

Place a colored object on the table:

```bash
python3 task_vision_grasp.py --table-z 0.003 --color red --waypoints waypoints.json --dry-run --save-image
```

Check `detect.png` (annotated frame) and `detect_mask.png` (color filter). The green contour should outline the object. Available colors: `red`, `green`, `blue`, `yellow`, `orange`.

---

## Act 1 — Pick & Place (~5 min)

Place an object at the recorded PICK position.

```bash
python3 task1_shelf_pick_place.py --waypoints waypoints.json
```

Robot moves: HOME → PICK (close) → LIFT → PLACE (open) → HOME.

To loop N times: `--n 3`.

**What to tell students:**
> "Every joint angle was recorded by physically guiding the arm. The robot memorized those exact positions. This is the simplest kind of automation — fixed waypoints, no sensing."

---

## Act 2 — Vision-Guided Grasp (~5 min)

Place a colored object anywhere on the table (within arm's reach).

```bash
python3 task_vision_grasp.py --table-z 0.003 --color red --waypoints waypoints.json
```

Robot scans from HOME, finds the object by color using the head camera, calculates 3D position, moves to grasp it.

**What to tell students:**
> "Now the robot has no idea where the object is. It uses its camera to find the red blob, calculates the 3D coordinates, and plans a path. Move it somewhere else and run it again — it solves the problem from scratch every time."

---

## Act 3 — Tissue Pick-and-Place

### Waypoint mode (recorded positions)

Place tissues at the recorded positions and a tray at the TRAY position.

```bash
python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json
```

Robot picks each tissue in order: HOME → PICK_1 (close) → LIFT → TRAY (open) → LIFT → PICK_2 → ... → HOME.

### Vision mode (camera-detected positions)

Place tissues anywhere on the table. The robot finds them by color and uses recorded TRAY/LIFT/HOME for the drop.

```bash
python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json --vision --color orange
```

To test detection first:

```bash
python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json --vision --color orange --dry-run --save-image
```

Check `detect_table.png` (table ROI), `detect.png` (detected tissue).

**What to tell students:**
> "The robot combines what it learned from being guided (where the tray is, how high to lift) with what it sees through its camera (where the tissues are). Each cycle it rescans and picks the next one."

---

## Act 4 — Vision Pick-and-Place into Bin (~5 min)

Place colored objects on the table and a plate/bin marked with a black X. The robot detects both objects and the bin by vision.

```bash
python3 task_vision_pick_place.py --table-z 0.003 --color red --waypoints waypoints.json
```

To pick up to 5 objects: `--max 5`. To test detection: `--dry-run --save-image`.

**What to tell students:**
> "The robot finds objects AND the bin by vision — everything is detected from scratch each cycle."

---

## Act 5 — Teach & Replay (~10–15 min, interactive)

Students take turns guiding the arm, then watching the robot replay their motion.

**Step 1 — Student teaches:**

```bash
python3 task5_gravity_comp_record.py --out student_demo.npz
```

Arm enters gravity comp. Student guides freely. Press **Ctrl+C** when done.

**Step 2 — Robot replays:**

```bash
python3 task6_replay_demo.py --demo student_demo.npz
```

**For multiple students**, use different filenames:

```bash
python3 task5_gravity_comp_record.py --out alice.npz
python3 task6_replay_demo.py --demo alice.npz
```

**What to tell students:**
> "Instead of programming the robot, you show it. The arm records every joint angle 100 times a second. Then it plays your exact motion back. This is called kinesthetic teaching."

---

## Common Issues

| Problem | Fix |
|---------|-----|
| `TimeoutError: Failed to get robot state` | Robot hostname not resolved in Docker. Run: `echo "169.254.121.3 021611CP00085.local" >> /etc/hosts` inside the container, or recreate with `docker compose down && ./sawyer_shell.sh` |
| Robot not enabled / arm won't move | Check E-stop button on the arm (twist to release). Re-run the script. |
| Gripper doesn't open/close | Gripper may be stuck. Run `gripper.reboot()` then `gripper.calibrate()` then `gripper.start()`. If still stuck, power-cycle the robot. |
| Gripper position stuck at 0.0 | Gripper in bad state. Power-cycle the robot to reset. |
| Vision detects door/wall instead of object | Use `--save-image` to check. The table ROI (`detect_table.png`) should outline just the table. Move objects within the table area and arm's reach. |
| IK failed / object out of reach | Object too far from robot base. Move it closer (within ~0.6 m of base for downward grasp). |
| Arm snaps to position mid-gravity-comp | E-stop was pressed, or `set_command_timeout` expired. Restart the script. |
| `ROS_MASTER_URI` connection refused | Robot not powered on or not on the network. Check Ethernet cable. |
| Script says "node already running" | Previous script didn't exit cleanly. Run `rosnode kill -a` then retry. |

---

## File Reference

| Script | Purpose |
|--------|---------|
| `setup_waypoints.py` | Record HOME/PICK/LIFT/PLACE poses via gravity comp |
| `setup_tissue_waypoints.py` | Record HOME/TRAY/LIFT + multiple tissue PICK positions |
| `task1_shelf_pick_place.py` | Act 1 — waypoint pick-and-place |
| `task_vision_grasp.py` | Act 2 — vision-guided single grasp |
| `task_tissue_pick_place.py` | Act 3 — tissue pick-and-place (waypoint or vision mode) |
| `task_vision_pick_place.py` | Act 4 — vision pick-and-place into bin (black X marker) |
| `task5_gravity_comp_record.py` | Act 5 step 1 — student teaches via gravity comp |
| `task6_replay_demo.py` | Act 5 step 2 — robot replays recorded motion |
| `utils.py` | Shared robot utilities (init, move_to, joint limits) |
| `vision_utils.py` | Shared vision (table ROI, HSV detection, 3D projection, IK) |
