{ lib, source, ... }:
{
  # messages! reads the world_msgs .lcm files, so the crate builds from its folder and those files.
  crateOverrides.dimos-sim2 = _:
    source [ (lib.fileset.fileFilter (file: file.hasExt "lcm") ../../msgs) ];
}
