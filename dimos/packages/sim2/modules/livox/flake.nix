{
  description = "dimos-sim2-livox: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-view-sensor.url = "path:../view_sensor";
    dimos-sim2-view-sensor.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2-view-sensor, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/modules/livox";
    siblings = [ dimos-sim2-view-sensor ];
  };
}
