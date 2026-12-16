{
  description = "dimos-sim2-mujoco: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-protocols.url = "path:../../protocols";
    dimos-sim2-view-sensor.url = "path:../view_sensor";
    dimos-sim2-protocols.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
  };

  outputs = { lib, dimos-sim2-protocols, dimos-sim2-view-sensor, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/modules/mujoco";
    siblings = [ dimos-sim2-protocols dimos-sim2-view-sensor ];
  };
}
