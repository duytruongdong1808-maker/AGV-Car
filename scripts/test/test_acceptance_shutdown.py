#!/usr/bin/env python3
# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Exercise acceptance cleanup using isolated dummy processes, without ROS."""

import os
from pathlib import Path
import shlex
import signal
import subprocess
import unittest


SCRIPT = Path(__file__).with_name("acceptance_headless.sh")


@unittest.skipUnless(os.name == "posix", "requires Bash and POSIX process groups")
class AcceptanceShutdownTest(unittest.TestCase):
    def run_shell(self, body, *, expected_status=0, source_runner=False):
        source = SCRIPT.read_text()
        helpers = source[source.index('launch_pid=""'):source.index("wait_for_topic() {")]
        if source_runner:
            setup = "ros2() { echo 'ROS command ran during source' >&2; exit 97; }\n"
            setup += f"source {shlex.quote(str(SCRIPT))}\n"
        else:
            setup = helpers + "\ninstall_cleanup_traps\n"
        harness = "set -Eeuo pipefail\n" + setup + "\ntrap - EXIT INT TERM\n"
        # Only this test's shell and its dummy child share the new session.
        # Shorten shutdown polling; do not source ROS or run Gazebo.
        harness += "sleep() { command sleep 0.01; }\n" + body
        proc = subprocess.Popen(
            ["bash", "-c", harness],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )
        try:
            stdout, stderr = proc.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.communicate()
            self.fail("dummy shutdown exceeded its timeout")
        self.assertEqual(proc.returncode, expected_status, stdout + stderr)
        return stdout + stderr

    def test_empty_stack(self):
        self.run_shell('stop_stack\n[[ -z "$launch_pid" && -z "$launch_pgid" ]]')

    def test_already_exited_launch(self):
        self.run_shell('''
false &
launch_pid=$!
wait "$launch_pid" || true
stop_stack
echo "continued after exited launch"
''')

    def test_stop_preserves_disabled_errexit(self):
        self.run_shell('set +e\nstop_stack\n[[ $- != *e* ]]')

    def test_same_group_never_signals_runner_or_sibling(self):
        self.run_shell('''
command sleep 30 &
launch_pid=$!
command sleep 30 &
sibling_pid=$!
trap 'kill -KILL "$sibling_pid" 2>/dev/null || true; wait "$sibling_pid" 2>/dev/null || true' EXIT
launch_pgid="$runner_pgid"
stop_stack
kill -0 "$sibling_pid"
[[ -z "$launch_pid" && -z "$launch_pgid" ]]
''')

    def test_start_waits_for_dedicated_group(self):
        self.run_shell('''
LOG_DIR="$(mktemp -d)"
# Deliberately expose the inherited PGID before setsid establishes isolation.
setsid() { command sleep 0.1; exec /usr/bin/setsid "$@"; }
printf '#!/usr/bin/env bash\\nexec sleep 30\\n' > "$LOG_DIR/ros2"
chmod +x "$LOG_DIR/ros2"
export PATH="$LOG_DIR:$PATH"
trap 'stop_stack; rm -f -- "$LOG_DIR/ros2" "$LOG_DIR/dummy.log"; rmdir "$LOG_DIR"' EXIT
start_stack dummy bash -c 'sleep 30'
[[ "$launch_pgid" == "$launch_pid" && "$launch_pgid" != "$runner_pgid" ]]
stop_stack
''')

    def test_graceful_interrupt_targets_launch_before_group_fallback(self):
        output = self.run_shell('''
LOG_DIR="$(mktemp -d)"
EVENTS_FILE="$LOG_DIR/events"
export EVENTS_FILE
cat > "$LOG_DIR/leader.sh" <<'EOF'
#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import time

events = os.environ['EVENTS_FILE']
def record(name):
    with open(events, 'a', encoding='utf-8') as stream:
        stream.write(name + '\\n')

child = subprocess.Popen([sys.executable, os.environ['CHILD_SCRIPT']])
def interrupt(_signum, _frame):
    record('leader-int')
    child.terminate()
    child.wait()
    raise SystemExit(0)

signal.signal(signal.SIGINT, interrupt)
signal.signal(signal.SIGTERM, lambda *_: record('leader-term'))
record('leader-ready')
while True:
    time.sleep(1)
EOF
cat > "$LOG_DIR/child.sh" <<'EOF'
#!/usr/bin/env python3
import os
import signal
import time

events = os.environ['EVENTS_FILE']
def record(name):
    with open(events, 'a', encoding='utf-8') as stream:
        stream.write(name + '\\n')

signal.signal(signal.SIGINT, lambda *_: record('child-int'))
signal.signal(signal.SIGTERM, lambda *_: (record('child-term'), exit(0)))
record('child-ready')
while True:
    time.sleep(1)
EOF
chmod +x "$LOG_DIR/leader.sh" "$LOG_DIR/child.sh"
export CHILD_SCRIPT="$LOG_DIR/child.sh"
setsid python3 "$LOG_DIR/leader.sh" &
launch_pid=$!
for _ in 1 2 3 4 5 6 7 8 9 10; do
  launch_pgid="$(ps -o pgid= -p "$launch_pid" | tr -d " ")"
  grep -q child-ready "$EVENTS_FILE" && break
  sleep 0.01
done
[[ "$launch_pgid" == "$launch_pid" ]]
stop_stack
events_text="$(cat "$EVENTS_FILE")"
printf "%s\n" "$events_text"
[[ "$events_text" == *leader-int* ]]
[[ "$events_text" != *child-int* ]]
rm -f "$LOG_DIR/leader.sh" "$LOG_DIR/child.sh" "$EVENTS_FILE"
rmdir "$LOG_DIR"
''')
        self.assertNotIn('child-int', output)

    def test_failed_motion_still_runs_mux_mapping_and_localization(self):
        stdout = self.run_shell('''
REPO_ROOT="$(mktemp -d)"
mkdir -p "$REPO_ROOT/scripts/test"
trap 'rm -f -- "$REPO_ROOT/scripts/test/validate_mecanum_runtime.sh" "$REPO_ROOT/scripts/test/validate_mecanum_motion.sh"; rmdir "$REPO_ROOT/scripts/test" "$REPO_ROOT/scripts" "$REPO_ROOT"' EXIT
printf '#!/usr/bin/env bash\nexit 0\n' > "$REPO_ROOT/scripts/test/validate_mecanum_runtime.sh"
printf '#!/usr/bin/env bash\nexit 3\n' > "$REPO_ROOT/scripts/test/validate_mecanum_motion.sh"
chmod +x "$REPO_ROOT/scripts/test/"*.sh
prepare_environment() { WORKSPACE="$REPO_ROOT/ros2_ws"; }
install_cleanup_traps() { :; }
start_stack() { current_stage="$1"; }
stop_stack() { echo "cleaned up $current_stage"; }
wait_for_topic() { :; }
wait_for_action() { :; }
ros2() { if [[ "$1" == pkg ]]; then echo /simulation; else echo 'ran mux'; fi; }
python3() { echo "ran ${1##*/} for $current_stage"; }
run_acceptance
''', expected_status=1, source_runner=True)
        self.assertIn('[FAIL] mecanum motion (exit 3)', stdout)
        self.assertIn('ran mux', stdout)
        self.assertIn('ran validate_nav_goal.py for mapping', stdout)
        self.assertIn('ran validate_nav_goal.py for localization', stdout)
        for stage in ('drivetrain', 'mapping', 'localization'):
            self.assertIn(f'cleaned up {stage}', stdout)
        self.assertNotIn('ALL HEADLESS ACCEPTANCE CASES PASS', stdout)

    def test_missing_action_still_checks_mapping_and_localization_tf(self):
        stdout = self.run_shell('''
REPO_ROOT=/repo
WORKSPACE=/workspace
acceptance_failures=0
start_stack() { current_stage="$1"; }
wait_for_action() { return 3; }
python3() { echo "ran ${1##*/} for $current_stage"; }
run_check 'mapping setup' run_mapping
run_check 'localization setup' run_localization
[[ "$acceptance_failures" == 2 ]]
''', source_runner=True)
        self.assertIn('ran validate_map_tf.py for mapping', stdout)
        self.assertIn('ran validate_map_tf.py for localization', stdout)
        self.assertNotIn('validate_nav_goal.py', stdout)

    def test_action_graph_probe_respects_the_stage_deadline(self):
        self.run_shell('''
probe_dir="$(mktemp -d)"
trap 'rm -f -- "$probe_dir/ros2" "$probe_dir/launch.log"; rmdir "$probe_dir"' EXIT
printf '#!/usr/bin/env bash\nexec sleep 4\n' > "$probe_dir/ros2"
chmod +x "$probe_dir/ros2"
export PATH="$probe_dir:$PATH"
unset -f ros2
launch_pid=$$
launch_log="$probe_dir/launch.log"
touch "$launch_log"
SECONDS=0
if wait_for_action /missing 1; then exit 4; fi
(( SECONDS < 4 ))
''', source_runner=True)

    def test_navigate_to_pose_waits_until_bt_navigator_is_active(self):
        source = SCRIPT.read_text()
        wait_helpers = source[
            source.index("wait_for_action() {"):source.index("run_check() {")
        ]
        self.run_shell(wait_helpers + '''
launch_pid=$$
launch_log=/dev/null
lifecycle_query_file="$(mktemp)"
printf '0\\n' > "$lifecycle_query_file"
ros2() {
  if [[ "$1" == action ]]; then
    echo 'Action servers: 1'
  elif [[ "$1" == lifecycle ]]; then
    local lifecycle_queries
    lifecycle_queries="$(cat "$lifecycle_query_file")"
    lifecycle_queries=$((lifecycle_queries + 1))
    printf '%s\\n' "$lifecycle_queries" > "$lifecycle_query_file"
    if (( lifecycle_queries < 2 )); then
      echo 'inactive [1]'
    else
      echo 'active [3]'
    fi
  else
    return 1
  fi
}
timeout() { shift 3; "$@"; }
wait_for_action /navigate_to_pose 5
[[ "$(cat "$lifecycle_query_file")" -eq 2 ]]
rm -f "$lifecycle_query_file"
''')


if __name__ == "__main__":
    unittest.main()
