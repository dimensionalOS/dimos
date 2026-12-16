{ lib, source, ... }:
{
  # Its messages are the .lcm files of the folder above it, so it builds from its folder and those files.
  crateOverrides.dimos-sim2-world = _:
    source [ (lib.fileset.fileFilter (file: file.hasExt "lcm") ../.) ];
}
