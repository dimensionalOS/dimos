# The package uses software JPEG. The l4t-r36 and l4t-r39 variants (aarch64-linux) use the hardware JPEG path,
# built against NVIDIA's multimedia packages of that L4T release (JetPack 6 and JetPack 7.2). The JPEG ABI changed
# in r38 and again in r39, on Orin and Thor alike, so a build only encodes on the release it names.
{ pkgs, lib, system, ... }:
let
  nvidiaDeb = version: repo: pname: hash: pkgs.fetchurl {
    url = "https://repo.download.nvidia.com/jetson/${repo}/pool/main/n/${pname}/${pname}_${version}_arm64.deb";
    inherit hash;
  };
  # Headers and the two libraries capture.c links; libnvjpeg itself is dlopen'd from the Jetson at runtime.
  multimedia = version: repo: apiHash: utilsHash: multimediaHash:
    pkgs.runCommand "jetson-multimedia-${version}" { nativeBuildInputs = [ pkgs.dpkg ]; } ''
      for deb in ${nvidiaDeb version "common" "nvidia-l4t-jetson-multimedia-api" apiHash} \
                 ${nvidiaDeb version repo "nvidia-l4t-multimedia-utils" utilsHash} \
                 ${nvidiaDeb version repo "nvidia-l4t-multimedia" multimediaHash}; do
        dpkg-deb -x $deb $out
      done
    '';
  r36 = multimedia "36.4.7-20250918154033" "t234"
    "sha256-/z5jNgbhBVuE2fHlSdXBjsEoXqJhWxPA1bQK414Eu6g="
    "sha256-HxTO82T4vzDa9LxIH8K3UhUsuZYZlX8nZAARKUbVelk="
    "sha256-Kt19t3cmVWRMZIIgH5hR2kC00emINZVGolb0mb0r89Y=";
  r39 = multimedia "39.2.1-20260806224157" "som"
    "sha256-/ojb6K/kFY9ZheMv0N3cg3aAkXiLO9H/vI2HhJLO4ws="
    "sha256-cbrXWNEqSGrFX1xcwSsfkIuIERt2lYN647dsaC6XIi0="
    "sha256-XwcPKACP9ZqflI3YsLf2zIZChaWVhkBD62gu/OkT98o=";

  # nix's glibc doesn't read ld.so.cache, so point it at JetPack's driver directories; nvbufsurface's libEGL and libstdc++ come from nix.
  withJetPack = unwrapped:
    let
      launcher = pkgs.writeShellScript "v4l2_camera" ''
        # L4T r39 keeps libcuda in one folder per GPU driver (nvgpu on Orin, openrm on Thor) and names the active one here.
        gpu_libs=$(cat /etc/ld.so.conf.d/000-nvidia-gpu-libs.conf 2>/dev/null)
        export LD_LIBRARY_PATH=${pkgs.libglvnd}/lib:${pkgs.stdenv.cc.cc.lib}/lib:/usr/lib/aarch64-linux-gnu/nvidia:/usr/lib/aarch64-linux-gnu/tegra''${gpu_libs:+:$gpu_libs}:/usr/lib/aarch64-linux-gnu/tegra-egl''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
        [ -e /usr/share/glvnd/egl_vendor.d/10_nvidia.json ] && export __EGL_VENDOR_LIBRARY_FILENAMES=''${__EGL_VENDOR_LIBRARY_FILENAMES:-/usr/share/glvnd/egl_vendor.d/10_nvidia.json}
        exec ${unwrapped}/bin/v4l2_camera "$@"
      '';
    in
    pkgs.runCommand "v4l2-camera-jetson" { } ''
      mkdir -p $out/bin $out/libexec
      ln -s ${launcher} $out/bin/v4l2_camera
      ln -s ${unwrapped}/bin/v4l2_camera $out/libexec/v4l2_camera
    '';

  hardwareJpeg = sdk: {
    crateOverrides.dimos-v4l2-camera = attrs: {
      preConfigure = ''
        export JETSON_MULTIMEDIA_API=${sdk}/usr/src/jetson_multimedia_api/include
        export JETSON_LIBS=${sdk}/usr/lib/aarch64-linux-gnu/nvidia
      '';
      # Those libraries reference the rest of the driver, which only the Jetson has.
      extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-Wl,--allow-shlib-undefined" ];
    };
    wrap = withJetPack;
  };
in
{
  systems = [ "x86_64-linux" "aarch64-linux" ];
  variants = lib.optionalAttrs (system == "aarch64-linux") {
    l4t-r36 = hardwareJpeg r36;
    l4t-r39 = hardwareJpeg r39;
  };
}
