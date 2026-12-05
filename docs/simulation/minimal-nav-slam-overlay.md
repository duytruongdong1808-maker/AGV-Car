# Gazebo minimal-nav SLAM timer overlay

Jazzy SLAM Toolbox 2.8.5 uses the system clock to wait between TF
publications. A backward system-clock correction can pause map-to-odom
updates long enough to abort simulated navigation. The Gazebo minimal_nav
CI job builds pinned upstream source with one change: a monotonic WallRate
for this loop. Published ROS timestamps, transform timeouts, and navigation
and stop criteria remain unchanged.

The patched prefix is private to the Gazebo acceptance invocation. CI
installs build dependencies in its disposable container but never replaces
the system SLAM Toolbox. Real-robot launch, other simulation suites, and
regular ROS regression tests keep the standard package.

With the AGV workspace built and upstream source build dependencies present:

```bash
slam_workspace="$(mktemp -d)"
bash tools/simulation/build_minimal_nav_slam_overlay.sh prepare "$slam_workspace"
bash tools/simulation/build_minimal_nav_slam_overlay.sh build "$slam_workspace"
AGV_MINIMAL_NAV_SLAM_OVERLAY="$slam_workspace/install" \
  bash scripts/test/acceptance_minimal_nav.sh
```

Pass an already-downloaded archive as the optional third argument to
`prepare` to work offline; the same SHA-256 check applies. Incorrect
source, patch application, installation or package selection fails rather
than falling back to the stock package. To run the stock comparison locally,
leave AGV_MINIMAL_NAV_SLAM_OVERLAY unset.
