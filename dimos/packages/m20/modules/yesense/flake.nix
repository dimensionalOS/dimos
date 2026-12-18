{
  description = "dimos-m20-yesense: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-imu.url = "path:../../../sim2/modules/imu";
    dimos-sim2-imu.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2-imu, ... }: lib.lib.package {
    src = ./.;
    path = "m20/modules/yesense";
    rust = [ "rust" ];
    siblings = [ dimos-sim2-imu ];
  };
}
