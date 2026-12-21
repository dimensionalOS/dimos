{
  description = "dimos-m20-airy: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../../nix";
    dimos-sim2-livox.url = "path:../../../sim2/modules/livox";
    dimos-sim2-livox.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2-livox, ... }: lib.lib.package {
    src = ./.;
    path = "m20/modules/airy";
    rust = [ "rust" ];
    siblings = [ dimos-sim2-livox ];
  };
}
