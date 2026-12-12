# Copyright 2026 Dimensional Inc.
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

"""Writes <package>/<Type>.py next to each <package>/<Type>.lcm here (gitignored), with dimos's generator, before the packages are found."""

import importlib.util
from pathlib import Path

from setuptools import setup

here = Path(__file__).resolve().parent
# Loaded by path: importing dimos here would need its dependencies, which a build does not have.
spec = importlib.util.spec_from_file_location(
    "generate_python", here.parents[2] / "messages" / "generate_python.py"
)
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)
generator.generate(here, here)

setup()
