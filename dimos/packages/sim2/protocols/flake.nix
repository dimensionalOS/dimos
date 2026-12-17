{
  description = "dimos-sim2-protocols: dimos.modules.<entry point> and dimos.messages.<message> (made by ../../nix/package.nix)";

  inputs = {
    lib.url = "path:../../nix";
  };

  outputs = { lib, ... }: lib.lib.package {
    src = ./.;
    path = "sim2/protocols";
    # sim2's messages, which its world_msgs load
    messages = [ "../messages/world_msgs" ];
    # sim2's scene files, which its scenes load
    data = [ "../environments" ];
  };
}
