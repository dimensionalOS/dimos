{ pkgs, ... }:
{
  # Cross-built robot binary.
  variants.aarch64.pkgs = pkgs.pkgsCross.aarch64-multiplatform;
}
