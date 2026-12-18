{
  description = "dimos-sim2-pedestrian: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2.url = "path:../..";
    dimos-sim2.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/modules/pedestrian";
    siblings = [ dimos-sim2 ];
  };
}
