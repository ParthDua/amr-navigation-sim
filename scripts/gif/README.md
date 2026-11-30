# README GIFs

All GIFs in `docs/media/` come from these scripts. Run them on the host from the repo root.
Needs ffmpeg on the host, and Xvfb plus ROS 2 inside the distrobox `humble`.

1. Record a launch on a hidden display (RViz on Xvfb :99, nothing from the desktop):
   ```bash
   bash scripts/gif/record.sh <name> <launch file> <done regex> <timeout s> "<view args>" "<launch args>" [fixed frame]
   bash scripts/gif/record.sh task_b task_b_branches.launch.py mission_done 600 "--frame map --x 6.98 --y 0.0 --scale 59" ""
   ```
   The view args go to `make_rviz_view.py`, which writes a recording copy of `amr.rviz`. Use
   `--frame map --x --y` for a fixed camera, or `--frame base_footprint` to follow the robot.
   `--scale` is in pixels per metre. Output: `build/gif/<name>/capture.mp4`, the launch log, and
   the run's results.
2. Make the GIF (trim, speed-up, crop to the 3D view, width, caption; no ':' or apostrophes in
   the caption):
   ```bash
   bash scripts/gif/to_gif.sh build/gif/task_b/capture.mp4 docs/media/task_b_branches.gif 0 230 10 862:648:393:72 640 "Task B (10x)"
   ```
3. GIFs drawn from recorded data (inside the distrobox, matplotlib):
   ```bash
   python3 scripts/gif/data_gifs.py odometry results/task_a_run20 docs/media/odometry_drift.gif
   python3 scripts/gif/data_gifs.py coverage results/task_c_run6 docs/media/coverage_fill.gif
   ```
