{ lib, source, ... }:
{
  # build.rs embeds every .lcm file, so the crate builds from its folder and those files.
  crateOverrides.dimos-module-macros = _:
    source [ (lib.fileset.fileFilter (file: file.hasExt "lcm") ../../../dimos/messages) ];
}
