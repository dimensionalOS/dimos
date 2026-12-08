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

from dimos.control.joint_estimator.module import JointEstimator
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.xarm.module import XArm6

# The arm's address comes from the command line: `dimos run xarm6 --xarm6.ip=192.168.1.185`.
# JointEstimator puts the arm's links on tf from its joint readings; the arm's joint targets go by that tf.
xarm6 = autoconnect(XArm6.blueprint(), JointEstimator.blueprint())
