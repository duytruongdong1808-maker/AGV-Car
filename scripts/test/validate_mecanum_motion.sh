#!/usr/bin/env bash
# Mecanum motion acceptance test, measured against Gazebo ground truth.
#
# Three traps this test exists to avoid, all of which produced convincing but
# wrong answers during development:
#
#   * /odom is wheel dead-reckoning. A wheel spinning in place reports travel
#     that never happened; an early build claimed 1.21 m of strafe while the
#     chassis sat at the origin. Truth comes from `gz model -p`, and the last
#     case asserts /odom actually agrees with it.
#   * Wall-clock is not sim-clock, and `ros2 topic echo --once` costs seconds
#     per call. Sampling through ROS inside the window stretched a nominal 3 s
#     window to 9 s of simulated time. Timing and pose both come from fast gz
#     queries, and elapsed SIM time is what velocities are divided by.
#   * A single before/after yaw difference cannot distinguish +4.5 rad from
#     -1.8 rad. Rotation cases exceed a half turn, so yaw is polled during the
#     window and accumulated unwrapped. Reading it as a plain difference made
#     rotation look inverted when it never was.
#
# Expects an already-running simulation. Commands use the high-priority teleop
# input because /cmd_vel is the mux output and must not be written directly:
#   /cmd_vel_teleop
#   ros2 launch vehicle_bringup bringup.launch.py nav2:=false slam:=false
set -uo pipefail

MODEL=${MODEL:-mecanum_vehicle}
# `ros2 topic pub` needs a couple of seconds to create its node and match the
# controller's subscription; the window opens only after that.
# The conveyor's fixed deck adds a real transient before velocity reaches its
# steady value.  Five seconds occur before (not inside) the sim-time measured
# window, so thresholds and ground-truth acceptance remain unchanged.
SPINUP=${SPINUP:-5.0}
FAILURES=0

need() { command -v "$1" >/dev/null || { echo "missing command: $1" >&2; exit 2; }; }
need gz; need ros2

# "x y z roll pitch yaw" of the model's true world pose.
truth() {
  gz model -m "$MODEL" -p 2>/dev/null \
    | grep -A2 'Pose \[' | tail -2 | tr -d '[]' | tr '\n' ' ' | tr -s ' '
}
yaw_of() { echo "$1" | awk '{print $6}'; }

sim_time() {
  gz topic -e -t /stats -n 1 2>/dev/null \
    | awk '/sim_time/{f=1} f&&/^ *sec:/{s=$2} f&&/^ *nsec:/{n=$2; exit}
           END{if (s=="") print "nan"; else printf "%.3f", s + n/1e9}'
}

# Retries: a single `--once` echo intermittently returns nothing, which used
# to read as zero travel and fail the comparison for the wrong reason.
odom_xy() {
  local out i
  for i in 1 2 3; do
    out=$(timeout 5 ros2 topic echo /odom --once --field pose.pose.position 2>/dev/null \
      | awk '/^x:/{x=$2} /^y:/{y=$2} END{if (x!="") print x, y}')
    [ -n "$out" ] && { echo "$out"; return; }
  done
  echo "nan nan"
}

stop_robot() {
  timeout 2.5 ros2 topic pub -r 20 /cmd_vel_teleop geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1
}

run_case() {
  local name="$1" vx="$2" vy="$3" wz="$4" window="$5" cond="$6" desc="$7"
  local b_pose b_odom b_t a_pose a_odom a_t pub_pid verdict detail
  local prev cur yaw_acc ticks
  sleep 2

  ros2 topic pub -r 20 /cmd_vel_teleop geometry_msgs/msg/Twist \
    "{linear: {x: $vx, y: $vy, z: 0.0}, angular: {x: 0.0, y: 0.0, z: $wz}}" >/dev/null 2>&1 &
  pub_pid=$!
  sleep "$SPINUP"

  b_odom=$(odom_xy)               # slow, deliberately outside the timed window
  b_t=$(sim_time); b_pose=$(truth)
  prev=$(yaw_of "$b_pose"); yaw_acc=0; cur="$b_pose"
  # Close the window on SIMULATED time, not on a fixed number of wall-clock
  # naps. The old form slept 0.5 s a fixed `window/0.5` times, but each tick
  # also runs a `gz model -p`, and on a loaded CI runner with software GL that
  # query is far slower than the nap. A nominal 4 s window measured 12.62 s of
  # sim time on GitHub Actions, and at ~0.28 m/s diagonal that is 2.2 m of
  # travel instead of 1.1 m - far enough to reach the static box at (1.4, 0),
  # stall against it, and drag the average velocity under the threshold. The
  # case failed at vx=0.124 against a 0.130 limit for that reason alone.
  local sim_deadline now_t guard
  sim_deadline=$(awk -v b="$b_t" -v w="$window" 'BEGIN{printf "%.3f", b + w}')
  now_t="$b_t"
  guard=0
  while :; do
    sleep 0.5
    cur=$(truth)
    yaw_acc=$(awk -v p="$prev" -v c="$(yaw_of "$cur")" -v acc="$yaw_acc" 'BEGIN{
      d=c-p; while(d>3.14159265)d-=6.28318531; while(d<=-3.14159265)d+=6.28318531;
      printf "%.6f", acc+d}')
    prev=$(yaw_of "$cur")

    now_t=$(sim_time)
    guard=$((guard + 1))
    # A stalled or unreadable clock must not hang the run, so the iteration cap
    # stays as a backstop. It is generous: on a healthy machine the sim-time
    # deadline closes the window in about `window / 0.5` ticks.
    if [ "$guard" -ge 40 ]; then
      break
    fi
    case "$now_t" in
      nan|'') continue ;;
    esac
    if awk -v n="$now_t" -v d="$sim_deadline" 'BEGIN{exit !(n >= d)}'; then
      break
    fi
  done
  a_pose="$cur"; a_t="$now_t"
  case "$a_t" in
    nan|'') a_t=$(sim_time) ;;
  esac
  kill "$pub_pid" 2>/dev/null; wait "$pub_pid" 2>/dev/null
  a_odom=$(odom_xy)
  stop_robot

  read -r verdict detail < <(
    awk -v b="$b_pose" -v a="$a_pose" -v bo="$b_odom" -v ao="$a_odom" \
        -v bt="$b_t" -v at="$a_t" -v yacc="$yaw_acc" -v cond="$cond" '
      function abs(t){ return t<0 ? -t : t }
      BEGIN{
        split(b,B," "); split(a,A," "); split(bo,BO," "); split(ao,AO," ");
        dt = at - bt;
        if (dt <= 0.5) { print "FAIL sim-clock did not advance (dt=" dt "s)"; exit }

        # /cmd_vel is body-frame, ground truth is world-frame, and heading
        # accumulates across cases: rotate into the body frame this case
        # started in.
        c = cos(B[6]); s = sin(B[6]);
        wx = A[1]-B[1];    wy = A[2]-B[2];
        owx = AO[1]-BO[1]; owy = AO[2]-BO[2];

        vx  = ( wx*c +  wy*s)/dt;  vy  = (- wx*s +  wy*c)/dt;  vyaw = yacc/dt;
        ovx = (owx*c + owy*s)/dt;  ovy = (-owx*s + owy*c)/dt;

        # odom is sampled outside the timed window, so its absolute velocity
        # is biased. A ratio against truth still catches the failure this
        # test exists for: odom reporting travel that never happened.
        tspd = sqrt(vx*vx + vy*vy);
        ospd = sqrt(ovx*ovx + ovy*ovy);
        oratio = (tspd > 0.02) ? ospd/tspd : 999;

        ok = 1;
        n = split(cond,C,";");
        for (i=1; i<=n; i++) {
          split(C[i],P,",");
          v = (P[1]=="vx")    ? vx :
              (P[1]=="vy")    ? vy :
              (P[1]=="vyaw")  ? vyaw :
              (P[1]=="avx")   ? abs(vx) :
              (P[1]=="avy")   ? abs(vy) :
              (P[1]=="avyaw") ? abs(vyaw) :
              (P[1]=="odomx") ? abs(ovx-vx) :
              (P[1]=="odomy") ? abs(ovy-vy) :
              (P[1]=="odomratio") ? oratio : 0;
          lim = P[3]+0;
          if (P[2]=="ge" && !(v >= lim)) ok = 0;
          if (P[2]=="le" && !(v <= lim)) ok = 0;
        }
        printf "%s dt=%.2fs vx=%+.3f vy=%+.3f wz=%+.3f | odom vx=%+.3f vy=%+.3f\n",
               (ok?"PASS":"FAIL"), dt, vx, vy, vyaw, ovx, ovy;
      }')

  printf '[%s] %-22s %s\n         %s\n' "$verdict" "$name" "$detail" "$desc"
  [ "$verdict" = PASS ] || FAILURES=$((FAILURES+1))
}

echo "=== mecanum motion acceptance (ground truth: gz model -p, sim clock) ==="
echo "    velocities in m/s and rad/s over simulated time; yaw accumulated unwrapped"
echo

run_case "1 forward vx=+0.30"  0.30  0.00 0.00 4 \
  "vx,ge,0.225;vx,le,0.375;avy,le,0.030;avyaw,le,0.060" \
  "forward traction, no lateral drift or yaw"

run_case "2 strafe  vy=+0.30"  0.00  0.30 0.00 4 \
  "vy,ge,0.195;vy,le,0.375;avx,le,0.040;avyaw,le,0.060" \
  "left strafe: passive inclined rollers allow lateral motion"

run_case "3 strafe  vy=-0.30"  0.00 -0.30 0.00 4 \
  "vy,le,-0.195;vy,ge,-0.375;avx,le,0.040;avyaw,le,0.060" \
  "right strafe, signed: catches inverted roller handedness"

run_case "4 yaw     wz=+0.50"  0.00  0.00 0.50 4 \
  "vyaw,ge,0.325;vyaw,le,0.650;avx,le,0.050;avy,le,0.050" \
  "rotation in place, signed"

run_case "5 yaw     wz=-0.50"  0.00  0.00 -0.50 4 \
  "vyaw,le,-0.325;vyaw,ge,-0.650;avx,le,0.050;avy,le,0.050" \
  "rotation the other way"

run_case "6 combo   vx=vy=0.20" 0.20 0.20 0.00 4 \
  "vx,ge,0.130;vy,ge,0.110;avyaw,le,0.060;odomratio,ge,0.50;odomratio,le,2.20" \
  "diagonal, and wheel odometry must stay within a slip factor of reality"

echo
if [ "$FAILURES" -eq 0 ]; then
  echo "ALL CASES PASS"
else
  echo "$FAILURES CASE(S) FAILED"
fi
exit "$FAILURES"
