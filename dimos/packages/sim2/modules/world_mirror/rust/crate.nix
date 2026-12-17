{ lib, source, ... }:
{
  # Its world_msgs types are made from sim2/messages' .lcm files, so it builds from its folder and those files.
  crateOverrides.dimos-sim2-world-mirror = _:
    source [ (lib.fileset.fileFilter (file: file.hasExt "lcm") ../../../messages/world_msgs) ];
}
