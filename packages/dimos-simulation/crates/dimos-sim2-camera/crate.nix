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
  tests = {
    # It renders with usdcam on a GPU, which the build sandbox has none of; cargo test still runs it.
    skip = [ "the_native_frame_matches_the_python_renderers_frame_for_a_static_world_state" ];
  };
  crateOverrides = {
    # usdcam's ISPC-compiled intel_tex_2 needs libstdc++, which Rust's Linux link omits unless asked (macOS links libc++).
    dimos-sim2-camera =
      attrs:
      pkgs.lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
        buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.stdenv.cc.cc.lib ];
        extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-lstdc++" ];
      };
  };
}
