{
  description = "dimos-sim2: dimos.modules.<entry point> and dimos.messages.<message> (made by ../nix/package.nix)";

  inputs = {
    lib.url = "path:../nix";
    dimos-sim2-messages.url = "path:./messages";
    dimos-sim2-protocols.url = "path:./protocols";
    dimos-sim2-view-sensor.url = "path:./modules/view_sensor";
    dimos-sim2-mujoco.url = "path:./modules/mujoco";
    dimos-sim2-dimsim.url = "path:./modules/dimsim";
    dimos-sim2-body.url = "path:./modules/body";
    dimos-sim2-camera.url = "path:./modules/camera";
    dimos-sim2-imu.url = "path:./modules/imu";
    dimos-sim2-livox.url = "path:./modules/livox";
    dimos-sim2-l1.url = "path:./modules/l1";
    dimos-sim2-sim-slam.url = "path:./modules/sim_slam";
    dimos-sim2-logistics.url = "path:./environments/logistics";
    dimos-sim2-office-555.url = "path:./environments/office_555";
    dimos-sim2-dimsim-room.url = "path:./environments/dimsim_room";
    dimos-sim2-messages.inputs.lib.follows = "lib";
    dimos-sim2-protocols.inputs.lib.follows = "lib";
    dimos-sim2-protocols.inputs.dimos-sim2-messages.follows = "dimos-sim2-messages";
    dimos-sim2-view-sensor.inputs.lib.follows = "lib";
    dimos-sim2-view-sensor.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
    dimos-sim2-mujoco.inputs.lib.follows = "lib";
    dimos-sim2-mujoco.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
    dimos-sim2-mujoco.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-dimsim.inputs.lib.follows = "lib";
    dimos-sim2-dimsim.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
    dimos-sim2-body.inputs.lib.follows = "lib";
    dimos-sim2-body.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
    dimos-sim2-camera.inputs.lib.follows = "lib";
    dimos-sim2-camera.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-imu.inputs.lib.follows = "lib";
    dimos-sim2-imu.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-livox.inputs.lib.follows = "lib";
    dimos-sim2-livox.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-l1.inputs.lib.follows = "lib";
    dimos-sim2-l1.inputs.dimos-sim2-view-sensor.follows = "dimos-sim2-view-sensor";
    dimos-sim2-sim-slam.inputs.lib.follows = "lib";
    dimos-sim2-logistics.inputs.lib.follows = "lib";
    dimos-sim2-logistics.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
    dimos-sim2-office-555.inputs.lib.follows = "lib";
    dimos-sim2-office-555.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
    dimos-sim2-dimsim-room.inputs.lib.follows = "lib";
    dimos-sim2-dimsim-room.inputs.dimos-sim2-protocols.follows = "dimos-sim2-protocols";
  };

  outputs = { lib, dimos-sim2-messages, dimos-sim2-protocols, dimos-sim2-view-sensor, dimos-sim2-mujoco, dimos-sim2-dimsim, dimos-sim2-body, dimos-sim2-camera, dimos-sim2-imu, dimos-sim2-livox, dimos-sim2-l1, dimos-sim2-sim-slam, dimos-sim2-logistics, dimos-sim2-office-555, dimos-sim2-dimsim-room, ... }: lib.lib.package {
    src = ./.;
    path = "sim2";
    siblings = [ dimos-sim2-messages dimos-sim2-protocols dimos-sim2-view-sensor dimos-sim2-mujoco dimos-sim2-dimsim dimos-sim2-body dimos-sim2-camera dimos-sim2-imu dimos-sim2-livox dimos-sim2-l1 dimos-sim2-sim-slam dimos-sim2-logistics dimos-sim2-office-555 dimos-sim2-dimsim-room ];
    # being deleted, and has no flake
    skip = [ "dimos-sim2-odom-tf" ];
    children = [ dimos-sim2-dimsim-room dimos-sim2-logistics dimos-sim2-office-555 dimos-sim2-messages dimos-sim2-body dimos-sim2-camera dimos-sim2-dimsim dimos-sim2-imu dimos-sim2-l1 dimos-sim2-livox dimos-sim2-mujoco dimos-sim2-sim-slam dimos-sim2-view-sensor dimos-sim2-protocols ];
  };
}
