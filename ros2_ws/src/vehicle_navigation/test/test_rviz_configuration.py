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

from pathlib import Path
import unittest


class NavigationRvizConfigurationTests(unittest.TestCase):
    def test_navigation_profile_is_map_fixed_and_top_down(self):
        config = Path(__file__).resolve().parents[1] / 'rviz' / 'navigation.rviz'
        source = config.read_text(encoding='utf-8')
        visualization = source.split('Visualization Manager:\n', 1)[1]
        global_options = visualization.split('  Displays:\n', 1)[0]
        current_view = visualization.split('  Views:\n', 1)[1].split(
            '    Saved:', 1,
        )[0]

        self.assertIn('    Fixed Frame: map\n', global_options)
        self.assertIn('      Class: rviz_default_plugins/TopDownOrtho\n', current_view)
        self.assertIn('      Target Frame: <Fixed Frame>\n', current_view)
