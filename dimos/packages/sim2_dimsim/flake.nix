{
  description = "dimos-sim2-dimsim: dimos.modules.<entry point> and dimos.messages.<message> (made by ../nix/package.nix)";

  inputs = {
    lib.url = "path:../nix";
    dimos-sim2.url = "path:../sim2";
    dimos-sim2-view-sensor.url = "path:../sim2/modules/view_sensor";
    dimos-sim2.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.dimos-sim2.follows = "dimos-sim2";
  };

  outputs = { lib, dimos-sim2, dimos-sim2-view-sensor, ... }: lib.lib.package {
    src = ./.;
    path = "sim2_dimsim";
    siblings = [ dimos-sim2 dimos-sim2-view-sensor ];
  };
}
