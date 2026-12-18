{ pkgs, lib, ... }:
{
  crateOverrides.dimos-sim2-camera = attrs: {
    # It links the lidar crate's posing, which links the ray scene's Embree 4.
    buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ];
    # wgpu opens Vulkan (and a GPU's driver through it) at run time: the loader found beside the binary, and Mesa's lavapipe offered too, so a machine without a GPU still draws.
    postFixup = lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
      for binary in $out/bin/*; do
        patchelf --add-rpath ${pkgs.vulkan-loader}/lib "$binary"
        wrapProgram "$binary" --suffix VK_ADD_DRIVER_FILES : ${pkgs.mesa}/share/vulkan/icd.d/lvp_icd.${pkgs.stdenv.hostPlatform.parsed.cpu.name}.json
      done
    '';
    nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.patchelf pkgs.makeWrapper ];
  };
}
