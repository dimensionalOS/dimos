// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "sim2.h"
#include <mujoco/mujoco.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

// Sample on a scratch copy so polling contacts never changes solver warm starts.
class Contacts {
    using Json = nlohmann::ordered_json;

    struct Sensor {
        std::string name;
        int body;
        int64_t id;
        double period;
        double next = 0;
        std::vector<uint8_t> payload;
    };

    const mjModel* model;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> scratch;
    std::vector<Sensor> sensors;
    std::vector<std::vector<size_t>> owners;

    void sample(const mjData* data, int64_t stamp_ns) {
        auto* d = mj_copyData(scratch.get(), model, data);
        mj_forward(model, d);
        std::vector<Json> found(sensors.size(), Json::array());
        std::vector<size_t> watching;
        for (int i = 0; i < d->ncon; ++i) {
            const auto& c = d->contact[i];
            if (c.efc_address < 0 || c.geom[0] < 0 || c.geom[1] < 0) continue;
            const int a = model->geom_bodyid[c.geom[0]], b = model->geom_bodyid[c.geom[1]];
            watching.clear();
            // Count a contact within the same subtree only once.
            std::set_union(owners[a].begin(), owners[a].end(), owners[b].begin(), owners[b].end(),
                           std::back_inserter(watching));
            if (watching.empty()) continue;
            mjtNum force[6];
            mj_contactForce(model, d, i, force);
            for (auto index : watching) {
                if (d->time + 1e-9 < sensors[index].next) continue;
                found[index].push_back({
                    {"body_a", model->names + model->name_bodyadr[a]},
                    {"body_b", model->names + model->name_bodyadr[b]},
                    {"point", {c.pos[0], c.pos[1], c.pos[2]}},
                    {"normal_on_b", {c.frame[0], c.frame[1], c.frame[2]}},
                    {"normal_force_n", std::max(0.0, force[0])},
                });
            }
        }
        for (size_t i = 0; i < sensors.size(); ++i) {
            auto& sensor = sensors[i];
            if (d->time + 1e-9 < sensor.next) continue;
            const auto* p = d->xpos + 3 * sensor.body;
            const auto* q = d->xquat + 4 * sensor.body;
            mjtNum v[6];
            mj_objectVelocity(model, d, mjOBJ_XBODY, sensor.body, v, 0);
            sensor.payload = Json::to_cbor({
                {"ts", stamp_ns / 1e9},
                {"entity", sensor.name},
                {"backend", "mujoco"},
                {"pose", {p[0], p[1], p[2], q[1], q[2], q[3], q[0]}},
                {"velocity", {v[3], v[4], v[5], v[0], v[1], v[2]}},
                {"contacts", std::move(found[i])},
            });
            sensor.next = d->time + sensor.period;
        }
    }

public:
    Contacts(const mjModel* m, const nlohmann::json& selectors)
        : model(m), scratch(selectors.empty() ? nullptr : mj_makeData(m), mj_deleteData),
          owners(selectors.empty() ? 0 : m->nbody) {
        for (const auto& spec : selectors) {
            const int root = spec.at("body");
            for (int body = 1; body < m->nbody; ++body) {
                int ancestor = body;
                while (ancestor && ancestor != root) ancestor = m->body_parentid[ancestor];
                if (ancestor == root) owners[body].push_back(sensors.size());
            }
            sensors.push_back({spec.at("name"), root, spec.at("id"), 1 / spec.at("hz").get<double>(),
                               0, {}});
        }
    }

    void reset() {
        for (auto& sensor : sensors) {
            sensor.next = 0;
            sensor.payload.clear();
        }
    }

    void append(const mjData* data, int64_t stamp_ns, std::vector<S2Entry>& entries) {
        for (const auto& sensor : sensors) {
            if (data->time + 1e-9 >= sensor.next) {
                sample(data, stamp_ns);
                break;
            }
        }
        for (const auto& s : sensors)
            entries.push_back({s.id, "contact_state", {s.payload.data(), s.payload.size()}});
    }
};
