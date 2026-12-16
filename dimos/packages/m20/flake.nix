{
  description = "dimos-m20: dimos.modules.<entry point> and dimos.messages.<message> (made by ../nix/package.nix)";

  inputs = {
    lib.url = "path:../nix";
    dimos-sim2.url = "path:../sim2";
    dimos-m20-airy.url = "path:./modules/airy";
    dimos-m20-yesense.url = "path:./modules/yesense";
    dimos-m20-rockchip-h264.url = "path:./modules/rockchip_h264";
    dimos-sim2.inputs.lib.follows = "lib";
    dimos-m20-airy.inputs.lib.follows = "lib";
    dimos-m20-yesense.inputs.lib.follows = "lib";
    dimos-m20-rockchip-h264.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2, dimos-m20-airy, dimos-m20-yesense, dimos-m20-rockchip-h264, ... }: lib.lib.package {
    src = ./.;
    path = "m20";
    rust = [ "modules/controller/rust" "modules/ctrlmcu/rust" ];
    siblings = [ dimos-sim2 dimos-m20-airy dimos-m20-yesense dimos-m20-rockchip-h264 ];
    children = [ dimos-m20-airy dimos-m20-rockchip-h264 dimos-m20-yesense ];
  };
}
