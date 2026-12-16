{
  description = "dimos-sim2-dimsim-room: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-protocols.url = "path:../../protocols";
    dimos-sim2-protocols.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2-protocols, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/environments/dimsim_room";
    siblings = [ dimos-sim2-protocols ];
  };
}
