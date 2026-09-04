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

"""Render the ROS controller parameters from the shared robot geometry."""

from __future__ import annotations

import argparse
from decimal import Decimal
from pathlib import Path

import yaml


def _number(value: object, name: str) -> Decimal:
    if isinstance(value, bool):
        raise ValueError(f'{name} must be numeric')
    try:
        return Decimal(str(value))
    except Exception as exc:
        raise ValueError(f'{name} must be numeric') from exc


def _format(value: Decimal) -> str:
    return format(value, 'f')


def generate(params_path: Path, template_path: Path, output_path: Path) -> None:
    params = yaml.safe_load(params_path.read_text(encoding='utf-8'))
    if not isinstance(params, dict):
        raise ValueError(f'{params_path} must contain a flat mapping')

    wheel_radius = _number(params['wheel_radius'], 'wheel_radius')
    wheel_base_x = _number(params['wheel_base_x'], 'wheel_base_x')
    wheel_base_y = _number(params['wheel_base_y'], 'wheel_base_y')
    wheel_base_sum = wheel_base_x + wheel_base_y

    rendered = template_path.read_text(encoding='utf-8')
    rendered = rendered.replace('"@WHEEL_RADIUS@"', _format(wheel_radius))
    rendered = rendered.replace('"@WHEEL_BASE_SUM@"', _format(wheel_base_sum))
    if '@WHEEL_' in rendered:
        raise ValueError(f'unexpanded controller template token in {template_path}')

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(rendered, encoding='utf-8')


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--params', type=Path, required=True)
    parser.add_argument('--template', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    options = parser.parse_args()
    generate(options.params, options.template, options.output)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
