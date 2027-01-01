// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "sim2.h"
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

// The model belongs to one world. Save authored servo parameters once so
// that an explicit motor law can be replaced by a bare target or a hold.
class Drives {
    struct Servo {
        std::array<mjtNum, mjNGAIN> gain;
        std::array<mjtNum, mjNBIAS> bias;
    };
    struct Target {
        int actuator;
        double control;
        bool authored;
        double kp = 0, kd = 0;
    };

    mjModel* m;
    mjData* d;
    bool mounted;
    std::unordered_map<int64_t, int> drives;
    std::vector<Servo> servos;
    std::vector<uint8_t> seen;
    std::vector<Target> pending;

    int actuator(int64_t id) const {
        auto it = drives.find(id);
        if (it == drives.end())
            throw std::invalid_argument("not a driven joint: " + std::to_string(id));
        return it->second;
    }

    int joint(int a) const { return m->actuator_trnid[2 * a]; }

    std::string name(int a) const { return m->names + m->name_jntadr[joint(a)]; }

    bool position_servo(int a) const {
        return m->actuator_biastype[a] != mjBIAS_NONE && servos[a].bias[1] != 0;
    }

    Target motor(int a, const S2Command& c) const {
        const double kp = std::isnan(c.kp) ? 0 : c.kp;
        const double kd = std::isnan(c.kd) ? 0 : c.kd;
        double position = kp == 0 && std::isnan(c.position) ? 0 : c.position;
        const double velocity = std::isnan(c.velocity) ? 0 : c.velocity;
        const double effort = std::isnan(c.effort) ? 0 : c.effort;
        if (kp < 0 || kd < 0 || !std::isfinite(kp) || !std::isfinite(kd) ||
            !std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(effort))
            throw std::invalid_argument("targets must be finite with nonnegative gains");
        if ((kp || kd) && m->actuator_biastype[a] != mjBIAS_AFFINE)
            throw std::invalid_argument(name(a) + " has no position servo");
        const int j = joint(a);
        if (kp && m->jnt_limited[j]) {
            const auto* range = m->jnt_range + 2 * j;
            const double bounded = std::clamp(position, range[0], range[1]);
            // Same USD degree / radian roundoff allowance as MujocoBackend.
            if (std::abs(position - bounded) > 1e-10)
                throw std::invalid_argument("target outside joint limits: " + name(a));
            position = bounded;
        }
        if (m->actuator_forcelimited[a] && kp == 0 && kd == 0) {
            const auto* range = m->actuator_forcerange + 2 * a;
            if (effort < range[0] || effort > range[1])
                throw std::invalid_argument("effort outside limits: " + name(a));
        }
        return {a, kp * position + kd * velocity + effort, false, kp, kd};
    }

    Target target(int a, const S2Command& c) const {
        if (!std::isnan(c.kp) || !std::isnan(c.kd)) return motor(a, c);
        if (!std::isnan(c.position) + !std::isnan(c.velocity) + !std::isnan(c.effort) != 1)
            throw std::invalid_argument("native actuators require one interface per command");
        const bool effort = m->actuator_biastype[a] == mjBIAS_NONE;
        if (!effort && !std::isnan(c.effort)) return motor(a, c);
        const bool position = position_servo(a);
        const double value = effort ? c.effort : position ? c.position : c.velocity;
        if (!std::isfinite(value)) {
            const char* kind = effort ? "effort" : position ? "position" : "velocity";
            throw std::invalid_argument(name(a) + " requires a finite " + kind + " target");
        }
        const int u = m->actuator_ctrladr[a];
        if (m->actuator_ctrllimited[u]) {
            const auto* range = m->actuator_ctrlrange + 2 * u;
            if (value < range[0] || value > range[1])
                throw std::invalid_argument("target outside actuator limits: " + name(a));
        }
        return {a, value, true};
    }

    void commit() {
        for (const Target& t : pending) {
            const int a = t.actuator;
            auto* gain = m->actuator_gainprm + mjNGAIN * a;
            auto* bias = m->actuator_biasprm + mjNBIAS * a;
            const int u = m->actuator_ctrladr[a];
            if (t.authored) {
                std::copy_n(servos[a].gain.begin(), mjNGAIN, gain);
                std::copy_n(servos[a].bias.begin(), mjNBIAS, bias);
                d->ctrl[u] = t.control;
            } else {
                // Mounted USD servos express their control limits in position units.
                std::fill_n(gain, mjNGAIN, 0);
                std::fill_n(bias, mjNBIAS, 0);
                gain[0] = mounted && t.kp > 0 ? t.kp : 1;
                bias[1] = -t.kp;
                bias[2] = -t.kd;
                d->ctrl[u] = t.control / gain[0];
            }
        }
    }

public:
    Drives(mjModel* model, mjData* data, const std::vector<int64_t>& joint_ids, bool mounted)
        : m(model), d(data), mounted(mounted), servos(m->nactuator), seen(m->nactuator) {
        for (int a = 0; a < m->nactuator; ++a) {
            if (m->actuator_trntype[a] != mjTRN_JOINT) continue;
            drives[joint_ids[joint(a)]] = a;
            std::copy_n(m->actuator_gainprm + mjNGAIN * a, mjNGAIN, servos[a].gain.begin());
            std::copy_n(m->actuator_biasprm + mjNBIAS * a, mjNBIAS, servos[a].bias.begin());
        }
        pending.reserve(drives.size());
    }

    void apply(const S2Command* commands, uint32_t count) {
        pending.clear();
        std::fill(seen.begin(), seen.end(), 0);
        for (uint32_t i = 0; i < count; ++i) {
            const int a = actuator(commands[i].joint_id);
            if (seen[a]) throw std::invalid_argument("duplicate joint target: " + name(a));
            seen[a] = 1;
            pending.push_back(target(a, commands[i]));
        }
        commit();
    }

    void hold(const int64_t* ids, uint32_t count) {
        pending.clear();
        for (uint32_t i = 0; i < count; ++i) {
            const int a = actuator(ids[i]);
            const double value = position_servo(a) ? d->qpos[m->jnt_qposadr[joint(a)]] : 0;
            pending.push_back({a, value, true});
        }
        commit();
        mj_forward(m, d);
    }
};
