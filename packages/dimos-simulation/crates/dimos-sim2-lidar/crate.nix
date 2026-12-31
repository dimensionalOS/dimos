{ pkgs, ... }:
{
  crateOverrides = {
    # Its binary links dimos-sim2-ray-scene's Embree 4.
    dimos-sim2-lidar = attrs: {
      buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ];
    };
  };
}
