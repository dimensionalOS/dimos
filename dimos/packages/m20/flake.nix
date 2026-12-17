{
  description = "dimos-m20: dimos.modules.<entry point> and dimos.messages.<message> (made by ../nix/package.nix)";

  inputs = {
    lib.url = "path:../nix";
    dimos-sim2.url = "path:../sim2";
    dimos-sim2-body.url = "path:../sim2/modules/body";
    dimos-sim2-camera.url = "path:../sim2/modules/camera";
    dimos-sim2-imu.url = "path:../sim2/modules/imu";
    dimos-sim2-livox.url = "path:../sim2/modules/livox";
    dimos-sim2-mujoco.url = "path:../sim2_mujoco";
    dimos-sim2-sim-slam.url = "path:../sim2/modules/sim_slam";
    dimos-sim2-view-sensor.url = "path:../sim2/modules/view_sensor";
    dimos-m20-airy.url = "path:./modules/airy";
    dimos-m20-yesense.url = "path:./modules/yesense";
    dimos-m20-rockchip-h264.url = "path:./modules/rockchip_h264";
    dimos-sim2.inputs.lib.follows = "lib";
    dimos-sim2-body.inputs.lib.follows = "lib";
    dimos-sim2-body.inputs.dimos-sim2.follows = "dimos-sim2";
    dimos-sim2-camera.inputs.lib.follows = "lib";
    dimos-sim2-camera.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-imu.inputs.lib.follows = "lib";
    dimos-sim2-imu.inputs.dimos-sim2.follows = "dimos-sim2";
    dimos-sim2-livox.inputs.lib.follows = "lib";
    dimos-sim2-livox.inputs.dimos-sim2.follows = "dimos-sim2";
    dimos-sim2-mujoco.inputs.lib.follows = "lib";
    dimos-sim2-mujoco.inputs.dimos-sim2.follows = "dimos-sim2";
    dimos-sim2-mujoco.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-sim-slam.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.dimos-sim2.follows = "dimos-sim2";
    dimos-m20-airy.inputs.lib.follows = "lib";
    dimos-m20-yesense.inputs.lib.follows = "lib";
    dimos-m20-rockchip-h264.inputs.lib.follows = "lib";
  };

  outputs = { lib, dimos-sim2, dimos-sim2-body, dimos-sim2-camera, dimos-sim2-imu, dimos-sim2-livox, dimos-sim2-mujoco, dimos-sim2-sim-slam, dimos-sim2-view-sensor, dimos-m20-airy, dimos-m20-yesense, dimos-m20-rockchip-h264, ... }: lib.lib.package {
    src = ./.;
    path = "m20";
    rust = [ "modules/controller/rust" "modules/ctrlmcu/rust" ];
    siblings = [ dimos-sim2 dimos-sim2-body dimos-sim2-camera dimos-sim2-imu dimos-sim2-livox dimos-sim2-mujoco dimos-sim2-sim-slam dimos-sim2-view-sensor dimos-m20-airy dimos-m20-yesense dimos-m20-rockchip-h264 ];
    children = [ dimos-m20-airy dimos-m20-rockchip-h264 dimos-m20-yesense ];
  };
}
