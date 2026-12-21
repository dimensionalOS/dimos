{
  description = "dimos-sim2: dimos.modules.<entry point> and dimos.messages.<message> (made by ../nix/package.nix)";

  inputs = {
    lib.url = "path:../nix";
  };

  outputs = { lib, ... }: lib.lib.package {
    src = ./.;
    path = "sim2";
    # its world_msgs, which lcm-loader loads
    messages = [ "messages/world_msgs" ];
    # its scene files, which its scenes load
    data = [ "environments" ];
  };
}
