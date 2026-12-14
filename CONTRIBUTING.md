# How we work in this repo

1. Get added to the AVT-Group-Project organisation (send your GitHub username to Sourav).
2. Clone the repo and switch to your squad's branch:
   ```bash
   git clone https://github.com/AVT-Group-Project/Autonomous-Vehicle.git ~/avt_ws
   cd ~/avt_ws
   git checkout m2-perception      # or m1-integration, m3-localization, m4-planning, m5-control
   ```
3. Make your changes, then check the workspace still builds:
   ```bash
   colcon build --symlink-install && bash tests/smoke_test.sh
   ```
4. Commit with a short message that says what changed, push, and open a pull
   request from your squad branch into `main`.
5. Your sub-group master and one person from M1 review it. Nothing goes into
   `main` without a pull request.

Some rules we agreed on:

- Don't commit `build/`, `install/`, `log/` or rosbags (they are in `.gitignore`).
  Share rosbags on the group Drive instead.
- Don't rename the shared topics (`/scan`, `/odom`, `/imu`, `/cmd_vel`, ...)
  without asking the other sub-group masters first.
- Each sub-group master updates their squad report in `docs/reports/` every sprint.
- Every task goes on the sprint board as an issue with one person assigned.
