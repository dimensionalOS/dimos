{ pkgs, ... }:
{
  # It links the ray scene's Embree 4.
  crateOverrides.dimos-sim2-l1 = attrs: { buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ]; };
}
