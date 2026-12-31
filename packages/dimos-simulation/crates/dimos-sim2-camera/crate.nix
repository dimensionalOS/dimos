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

{ pkgs, ... }:
{
  crateOverrides = {
    # usdcam's intel_tex_2 dependency ISPC-compiles its texture compression in C++; on Linux Rust's own link
    # step omits libstdc++ unless asked, which the binary (not usdcam's own lib) needs at the final link.
    # macOS links libc++ already and has no libstdc++.
    dimos-sim2-camera =
      attrs:
      pkgs.lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
        buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.stdenv.cc.cc.lib ];
        extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-lstdc++" ];
      };
  };
}
