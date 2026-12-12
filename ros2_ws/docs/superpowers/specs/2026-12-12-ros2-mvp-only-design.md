# ROS 2 MVP-only design

Keep one physical workflow: PS4 drives while live SLAM maps; RViz takes control, stages one goal, starts, reaches the goal and stops; STOP and Release back to PS4 remain available. Keep Gazebo and fake-hub acceptance.

Chosen direction: remove non-MVP runtime features from ROS 2 instead of keeping legacy profiles. A profile-only change was considered and rejected because it leaves integration code, dependencies and legacy entry points in the repository. KaiaAI and Maker's Pet are architectural references for separating bringup, navigation and hardware transport, not a source of replacement firmware or safety settings.

Remove auto exploration/frontier, docking, Return Home, multi-goal and operator saved-map management, with feature-exclusive launch, config, dependencies and tests. Do not delete the user's saved maps. Preserve offline test map fixtures where necessary to verify localization. Remove MPPI only when no retained configuration or acceptance test needs it. No firmware, hardware protocol, RViz UI, velocity limit, collision, watchdog, lease or stale-command behavior changes. No real vehicle operation, push, worktree or reset. Work from the desktop simplify checkout. A verified local patch plus untracked test archive allows recovery.

Native-first requirement: use existing ROS 2 or Nav2 packages when they meet the behavior and safety requirements; do not reimplement standard functionality. Keep custom code only for ESP32 integration, PS4/RViz ownership, and protections not provided equivalently by the standard stack.
