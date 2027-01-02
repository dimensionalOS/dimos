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

"""Fixed definitions of the benchmark's score, timing test and iSAM2 baseline; changing one makes results from different runs incomparable."""

# live error needs this many GT keyframes before a fit means anything
MIN_LIVE_KEYFRAMES = 20
# keyframes this far outside GT's time span get no GT
GT_SPAN_SLACK_S = 1.0
# a committed closure whose measured distance is this far from GT's counts as off (an estimate, not truth)
CLOSURE_OFF_M = 10.0
# tag sightings this far apart start a new visit
VISIT_GAP_S = 20.0
# chance the timing test calls a machine slower when it is not
FALSE_FLAG_RATE = 0.05
# iSAM2 baseline: the first keyframe's prior sigma, pinning the map's origin to the odometry's
ANCHOR_SIGMA = 1e-6
# iSAM2 baseline: an odometry step's variance floor, keeping a standing-still step's covariance invertible
MIN_VARIANCE = 1e-12
