# Resume notes (paused 2026-10-30 ~00:25 by user, "mai làm tiếp")

Git: main checkout D:\mecanum-autonomous-robot is now on `lidar-integration` (fast-forwarded to
origin). fusion/ is still untracked. Pre-existing uncommitted edits (.gitignore, vehicle.urdf.xacro,
sim.launch.py, CLAUDE.md, docs/hardware/orc-lidar-wiring-proposed.*) are NOT ours — do not commit.
Plan: commit only fusion/HackerBu (code, docs, exports, refs, prompts; exclude __pycache__ and
agents/logs) and push to origin/lidar-integration. No Co-Authored-By trailer.

Fusion: design `ORC_K2_Mecanum_AGV` (Default Project) was saved at ~00:02 BEFORE the V4 fork
rebuild; the latest stage-07 build (00:22, OK) is unsaved in the session and is lost if Fusion
closes — just rebuild: `b.run_stage_logged('07_LiDAR_Mount')` (01–06 are in the saved file).

Stage 07 status (00:22 OK): V4 chassis pattern kept — 6 holes (56/72/88, ±48), matches modeled
lattice 6/6; far arms shortened to X=25.5 to clear the hub (V4 arms would hit hub standoffs/cables).
Agent was stopped while applying docs/print_review.md items (screw lengths, fork 5 mm, TB vent) —
check whether lidar_mount.py already contains them before resuming.
Codex session: `01a18809-98b2-71d0-9d13-df650c456cac`.

Remaining: finish print-review items -> rebuild stage 07 -> Claude verifies (validate, rays, views)
-> save Fusion doc -> export STL (Box_Base, Box_Lid, LiDAR_Fork) + STEP/f3d -> commit + push.
