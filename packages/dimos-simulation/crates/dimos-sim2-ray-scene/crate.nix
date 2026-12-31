{ pkgs, ... }:
{
  crateOverrides = {
    # Its library links Embree 4.
    dimos-sim2-ray-scene = attrs: {
      buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ];
    };
  };
}
