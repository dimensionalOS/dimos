# Copyright 2025-2026 Dimensional Inc.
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

import fnmatch
import os

from setuptools import setup
from setuptools.command.build_py import build_py as _build_py

TEST_MODULE_PATTERNS = ("test_*.py", "conftest.py")


class build_py(_build_py):
    def find_package_modules(self, package, package_dir):
        return [
            (pkg, mod, filepath)
            for pkg, mod, filepath in super().find_package_modules(package, package_dir)
            if not any(
                fnmatch.fnmatch(os.path.basename(filepath), pat) for pat in TEST_MODULE_PATTERNS
            )
        ]


# The packages are listed in [tool.setuptools.packages.find] of pyproject.toml.
setup(
    package_dir={"": "."},
    cmdclass={"build_py": build_py},
)
