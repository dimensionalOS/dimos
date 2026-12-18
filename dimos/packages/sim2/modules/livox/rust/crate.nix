{ pkgs, ... }:
{
  # It links the ray scene's Embree 4.
  crateOverrides.dimos-sim2-livox = attrs: { buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ]; };
}
