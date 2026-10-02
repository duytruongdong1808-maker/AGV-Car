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
import signal
import subprocess
import unittest


SCRIPT = Path(__file__).with_name("acceptance_headless.sh")


@unittest.skipUnless(os.name == "posix", "requires Bash and POSIX process groups")
class AcceptanceShutdownTest(unittest.TestCase):
    def run_shell(self, body):
        source = SCRIPT.read_text()
        helpers = source[source.index('launch_pid=""'):source.index("wait_for_topic() {")]
        harness = "set -Eeuo pipefail\n" + helpers + "\ntrap - EXIT INT TERM\n"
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
        self.assertEqual(proc.returncode, 0, stdout + stderr)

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


if __name__ == "__main__":
    unittest.main()
