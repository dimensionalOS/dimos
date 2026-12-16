{
  description = "dimos-sim2-dimsim: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-protocols.url = "path:../../protocols";
    dimos-sim2-protocols.inputs.lib.follows = "lib";
    dimos-sim2-mujoco.url = "path:../mujoco";
    dimos-sim2-mujoco.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2-protocols, dimos-sim2-mujoco, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/modules/dimsim";
    siblings = [ dimos-sim2-protocols dimos-sim2-mujoco ];
  };
}
