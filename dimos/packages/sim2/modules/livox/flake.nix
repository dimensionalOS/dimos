{
  description = "dimos-sim2-livox: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2.url = "path:../..";
    dimos-sim2.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/modules/livox";
    rust = [ "rust" ];
    siblings = [ dimos-sim2 ];
  };
}
