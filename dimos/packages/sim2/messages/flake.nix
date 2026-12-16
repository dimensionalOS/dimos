{
  description = "dimos-sim2-messages: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../nix";
  };

  outputs = { lib, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/messages";
    messages = [ "world_msgs" ];
  };
}
