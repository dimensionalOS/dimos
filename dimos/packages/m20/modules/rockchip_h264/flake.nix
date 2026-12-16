{
  description = "dimos-m20-rockchip-h264: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-camera.url = "path:../../../sim2/modules/camera";
    dimos-sim2-camera.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2-camera, ... }: lib.lib.package {
    src = ./.;
    path = "m20/modules/rockchip_h264";
    rust = [ "rust" ];
    siblings = [ dimos-sim2-camera ];
  };
}
