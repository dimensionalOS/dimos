// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0
//
// CPU-only command path for the stepped G1 evaluator. No DDS, motor SDK,
// renderer or live control thread. The upstream 50 Hz MotionBricks output
// drives the same five-point FK conversion as the deployed policy.
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <iostream>
#include <memory>
#include <nlohmann/json.hpp>
#include "locomotion_planner_motionbricks.hpp"
#include "sparse_observation.hpp"
#include "planner_foot_separation.hpp"
#include "input_interface/planner_turn_input.hpp"
using json = nlohmann::json;
int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: anchor-planner MODEL.onnx G1.xml\n";
    return 1;
  }
  // Upstream writes diagnostics on std::cout. Reserve stdout for packets.
  std::ostream wire(std::cout.rdbuf());
  std::cout.rdbuf(std::cerr.rdbuf());
  Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "Anchor");
  Ort::AllocatorWithDefaultOptions allocator;
  PlannerConfig cfg;
  cfg.model_path = argv[1];
  cfg.tuning = PlannerTuning::Load(cfg.model_path + ".tuning.json");
  cfg.motion_look_ahead_steps = cfg.tuning.look_ahead_frames;
  LocomotionPlannerMotionBricks planner(env, allocator, cfg);
  RobotFK fk(argv[2]);
  SparseRobotLinkIndices links{};
  std::array<std::string, 5> names = {"pelvis", "left_wrist_yaw_link", "right_wrist_yaw_link",
                                      "left_ankle_roll_link", "right_ankle_roll_link"};
  for (int i = 0; i < 5; i++) links[i] = fk.FindNodeIndex(names[i]);
  json x;
  if (!(std::cin >> x)) return 0;
  if (!planner.Initialize(x["quat"].get<std::array<double, 4>>(),
                          x["q"].get<std::array<double, 29>>()))
    return 2;
  planner.planner_state_.enabled = true;
  auto active = std::make_shared<MotionSequence>(planner.planner_motion_50hz_);
  PlannerFootSeparation feet(fk, cfg.tuning.noncross_pairwise);
  if (cfg.tuning.noncross_sole_margin_m > 0) feet.Apply(*active, cfg.tuning.noncross_sole_margin_m);
  wire << json{{"schema", "anchor_motionbricks_1"}, {"tuning", cfg.tuning.Json()}} << std::endl;
  // G1Deploy::Planner samples the command at 10 Hz. The controller and
  // BuildSparseMotionWindow consume the resulting plan at 50 Hz.
  constexpr double dt = .02;
  constexpr int planner_stride = 5;
  constexpr double planner_dt = dt * planner_stride;
  int frame = 0, tick = 0;
  float interval = 0;
  MovementState last(0, {}, {1, 0, 0}, -1, -1);
  // InitializeContext starts every clip facing +X. The policy aligns
  // that heading to the IMU once when it first sees a sparse window.
  double yaw = 0;
  PlannerTurnInput turn;
  std::string line;
  std::getline(std::cin, line);
  for (; std::getline(std::cin, line); ++tick) {
    x = json::parse(line);
    auto cmd = x.at("twist").get<std::array<double, 3>>();
    double speed = std::hypot(cmd[0], cmd[1]);
    int mode = speed > 0 ? 1 : 0;
    auto& t = cfg.tuning;
    // PlannerKeys maps a full stick to 2 rad/s. Twist is already in
    // SI units, so invert that scale and keep the requested linear speed.
    // MotionBricks applies its own limits when it generates a turn.
    if (cmd[2] == 0) turn.Reset();
    yaw += turn.Step(cmd[2] / 2., dt);
    if (!mode) speed = -1;  // Archon's idle command
    double c = std::cos(yaw), s = std::sin(yaw);
    std::array<double, 3> facing = {c, s, 0};
    std::array<double, 3> movement{};
    if (speed > 0)
      movement = {(c * cmd[0] - s * cmd[1]) / speed,
                  (s * cmd[0] + c * cmd[1]) / speed, 0};
    bool replan = false;
    if (tick % planner_stride == 0) {
      planner.ObserveReferenceTick(tick, dt);
      planner.ObserveCommandHeading(facing, planner_dt);
      interval += planner_dt;
      bool periodic = interval >= t.replan_interval_s;
      if (periodic) interval = 0;
      bool mode_changed = mode != last.locomotion_mode;
      bool speed_changed = speed != last.movement_speed;
      bool moving = !is_static_motion_mode(static_cast<LocomotionMode>(mode));
      bool requested = mode_changed || facing != last.facing_direction ||
                       (moving && (speed_changed || movement != last.movement_direction ||
                                   (periodic && speed != 0)));
      replan = planner.FilterReplanRequest(requested, mode_changed || speed_changed);
    }
    // Match G1Deploy. Consume the current reference before blending and
    // advancing. A rebase at frame zero has no prior frame of displacement.
    SparseHumanWindow w;
    if (!BuildSparseMotionWindow(fk, *active, frame, true, links, w)) return 3;
    wire << json{{"tick", tick},
                 {"plan", replan},
                 {"command_yaw", yaw},
                 {"positions", w.positions},
                 {"orientations", w.orientations}}
         << std::endl;
    if (replan) {
      if (!planner.UpdatePlanning(frame, active, mode, speed, -1,
                                  {float(movement[0]), float(movement[1]), 0},
                                  {float(c), float(s), 0}))
        return 4;
      auto& next = planner.planner_motion_50hz_;
      int delay = planner.gen_frame_ - frame;
      // Rebase at the current tick and blend from the generated frame.
      auto out = std::make_shared<MotionSequence>();
      out->ReserveCapacity(next.timesteps + delay);
      out->timesteps = next.timesteps + delay;
      int blend = t.BlendFrames(planner.generated_mode_ == 0);
      for (int k = 0; k < out->timesteps; k++) {
        int i = std::min(frame + k, active->timesteps - 1),
            j = std::clamp(k - delay, 0, next.timesteps - 1);
        double w = t.Blend((k - std::max(delay, 0)) / double(blend));
        for (int l = 0; l < 29; l++) {
          out->JointPositions(k)[l] =
              std::lerp(active->JointPositions(i)[l], next.JointPositions(j)[l], w);
          out->JointVelocities(k)[l] =
              std::lerp(active->JointVelocities(i)[l], next.JointVelocities(j)[l], w);
        }
        for (int l = 0; l < 3; l++)
          out->BodyPositions(k)[0][l] =
              std::lerp(active->BodyPositions(i)[0][l], next.BodyPositions(j)[0][l], w);
        auto qa = active->BodyQuaternions(i)[0], qb = next.BodyQuaternions(j)[0];
        auto q = Eigen::Quaterniond(qa[0], qa[1], qa[2], qa[3])
                     .slerp(w, Eigen::Quaterniond(qb[0], qb[1], qb[2], qb[3]))
                     .normalized();
        out->BodyQuaternions(k)[0] = {q.w(), q.x(), q.y(), q.z()};
      }
      if (t.noncross_sole_margin_m > 0) feet.Apply(*out, t.noncross_sole_margin_m);
      active = std::move(out);
      frame = 0;
      last = MovementState(mode, movement, facing, speed, -1);
    }
    frame = std::min(frame + 1, active->timesteps - 1);
  }
}
