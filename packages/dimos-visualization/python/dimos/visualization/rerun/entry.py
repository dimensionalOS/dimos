# Copyright 2026-2027 Dimensional Inc.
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

"""Console-script entry point for ``rerun-bridge``.

As small as ``dimos.cli.entry``, for the reason given there.
"""

import sys

from dimos.cli.entry import main as dimos_main


def main() -> None:
    """Run the standalone bridge through the shared CLI."""
    sys.argv = ["dimos", "rerun-bridge", *sys.argv[1:]]
    dimos_main()
