// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0

#include "sim2.h"
#include "contacts.hpp"
#include "drives.hpp"
#include <unordered_set>

using Json = nlohmann::json;

namespace {
template <class F>
const char* call(F f) {
    try {
        f();
        return nullptr;
    } catch (const std::exception& e) {
        thread_local std::string error;
        error = e.what();
        return error.c_str();
    } catch (...) {
        return "unknown error in native MuJoCo";
    }
}

struct Paths {
    std::vector<std::string> paths;
    std::vector<const char*> names;
    explicit Paths(const Json& values) : paths(values.get<std::vector<std::string>>()) {
        for (const auto& path : paths) names.push_back(path.c_str());
    }
    S2Names view() const { return {names.data(), static_cast<uint32_t>(names.size())}; }
};

using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
}  // namespace

struct S2World {
    Model model;
    Data data;
    Paths bodies, joints, driven, roots;
    std::vector<int64_t> driven_ids;
    std::unordered_map<int64_t, int> joint_indices, free_joints;
    std::vector<std::pair<int, double>> initial;
    std::unordered_set<std::string> initially_held, held;
    std::unordered_map<int64_t, std::string> owners;
    std::vector<uint8_t> layout;
    std::vector<S2Entry> entries;
    Drives drives;
    Contacts contacts;

    S2World(Model m, const Json& meta)
        : model(std::move(m)), data(mj_makeData(model.get()), mj_deleteData),
          bodies(meta.at("bodies")), joints(meta.at("joints")), driven(meta.at("driven")),
          roots(meta.at("roots")), driven_ids(meta.at("driven_ids").get<std::vector<int64_t>>()),
          initial(meta.at("initial").get<std::vector<std::pair<int, double>>>()),
          initially_held(meta.at("held").get<std::unordered_set<std::string>>()),
          owners(meta.at("owners").get<std::unordered_map<int64_t, std::string>>()),
          layout(meta.at("layout").get_binary()),
          drives(model.get(), data.get(), meta.at("joint_ids").get<std::vector<int64_t>>(), !layout.empty()),
          contacts(model.get(), meta.at("contacts")) {
        for (int j = 0; j < model->njnt; ++j) {
            if (model->jnt_type[j] == mjJNT_FREE)
                free_joints[meta.at("body_ids").at(model->jnt_bodyid[j] - 1).get<int64_t>()] = j;
            else
                joint_indices[meta.at("joint_ids").at(j).get<int64_t>()] = j;
        }
        reset();
    }

    void reset() {
        auto* m = model.get();
        auto* d = data.get();
        mj_resetData(m, d);
        held = initially_held;
        contacts.reset();
        for (const auto& [address, value] : initial) d->qpos[address] = value;
        mj_forward(m, d);
        drives.hold(driven_ids.data(), driven_ids.size());
    }

    void read_bodies(S2Body* rows, uint32_t count) {
        auto* m = model.get();
        auto* d = data.get();
        if (count != m->nbody - 1) throw std::invalid_argument("wrong body row count");
        if (held.empty()) mj_rnePostConstraint(m, d);
        for (int body = 1; body < m->nbody; ++body) {
            auto& row = rows[body - 1];
            row = {};
            std::copy_n(d->xpos + 3 * body, 3, row.position);
            const auto* q = d->xquat + 4 * body;
            std::copy_n(q + 1, 3, row.orientation_xyzw);
            row.orientation_xyzw[3] = q[0];
            if (!held.empty() || !m->body_weldid[body]) continue;
            double v[6], a[6];
            mj_objectVelocity(m, d, mjOBJ_XBODY, body, v, 0);
            mj_objectAcceleration(m, d, mjOBJ_XBODY, body, a, 0);
            std::copy_n(v + 3, 3, row.linear_velocity);
            std::copy_n(v, 3, row.angular_velocity);
            std::copy_n(a, 3, row.angular_acceleration);
            for (int k = 0; k < 3; ++k)
                row.linear_acceleration[k] = a[k + 3] + m->opt.gravity[k];
        }
    }
};

extern "C" {

uint32_t s2_version(void) { return S2_ABI_VERSION; }

const char* s2_load(const S2Scene* scene, S2World** out, S2Layout* layout) {
    return call([&] {
        if (!scene->model.size || !scene->metadata.size)
            throw std::invalid_argument("MuJoCo requires a compiled MJB model and metadata");
        Model model(mj_loadModelBuffer(scene->model.data, scene->model.size), mj_deleteModel);
        if (!model) throw std::invalid_argument("MuJoCo requires a compiled MJB model");
        model->opt.timestep = scene->dt_ns / 1e9;
        std::copy_n(scene->gravity, 3, model->opt.gravity);
        const auto meta = Json::from_cbor(scene->metadata.data, scene->metadata.data + scene->metadata.size);
        auto w = std::make_unique<S2World>(std::move(model), meta);
        *layout = {w->bodies.view(), w->joints.view(), w->driven.view(), w->roots.view()};
        *out = w.release();
    });
}

void s2_close(S2World* world) { delete world; }

const char* s2_apply(S2World* w, const S2Command* commands, uint32_t count,
                     const S2Entry* properties, uint32_t property_count) {
    return call([&] {
        if (property_count)
            throw std::invalid_argument(std::string("unsupported CBOR command: ") + properties->key);
        w->drives.apply(commands, count);
        if (w->held.empty()) return;
        for (uint32_t i = 0; i < count; ++i) {
            auto owner = w->owners.find(commands[i].joint_id);
            if (owner != w->owners.end()) w->held.erase(owner->second);
        }
    });
}

const char* s2_hold(S2World* w, const int64_t* ids, uint32_t count) {
    return call([&] { w->drives.hold(ids, count); });
}

const char* s2_step(S2World* w) {
    auto* m = w->model.get();
    auto* d = w->data.get();
    if (w->held.empty()) {
        mj_step(m, d);
        mj_forward(m, d);  // Refresh derived state at the new integration boundary.
    } else {
        d->time += m->opt.timestep;
    }
    return nullptr;
}

const char* s2_reset(S2World* w) { return call([&] { w->reset(); }); }

const char* s2_place(S2World* w, int64_t id, const double pose[7]) {
    const auto joint = w->free_joints.find(id);
    if (joint == w->free_joints.end() ||
        !std::all_of(pose, pose + 7, [](double x) { return std::isfinite(x); }))
        return "place requires a free root and finite xyz/xyzw pose";
    double q[4] = {pose[6], pose[3], pose[4], pose[5]};
    const double norm = std::sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3] + q[0] * q[0]);
    if (norm == 0) return "Found zero norm quaternions in quat.";
    auto* m = w->model.get();
    auto* d = w->data.get();
    auto* p = d->qpos + m->jnt_qposadr[joint->second];
    std::copy_n(pose, 3, p);
    for (int i = 0; i < 4; ++i) p[3 + i] = q[i] / norm;
    std::fill_n(d->qvel + m->jnt_dofadr[joint->second], 6, 0);
    std::fill_n(d->qfrc_applied, m->nv, 0);
    std::fill_n(d->qacc_warmstart, m->nv, 0);
    mj_forward(m, d);
    return nullptr;
}

const char* s2_read_bodies(S2World* w, S2Body* out, uint32_t count) {
    return call([&] { w->read_bodies(out, count); });
}

const char* s2_read_joints(S2World* w, const int64_t* ids, S2Joint* out, uint32_t count) {
    auto* m = w->model.get();
    auto* d = w->data.get();
    for (uint32_t i = 0; i < count; ++i) {
        const auto joint = w->joint_indices.find(ids[i]);
        if (joint == w->joint_indices.end()) return "only scalar joint coordinates are supported";
        const int q = m->jnt_qposadr[joint->second], v = m->jnt_dofadr[joint->second];
        out[i] = {d->qpos[q], d->qvel[v], d->qfrc_actuator[v]};
    }
    return nullptr;
}

const char* s2_read_cbor(S2World* w, int64_t stamp, const S2Entry** out, uint32_t* count) {
    return call([&] {
        auto& entries = w->entries;
        entries.clear();
        if (!w->layout.empty()) {
            entries.push_back({0, "hardware_layout", {w->layout.data(), w->layout.size()}});
            w->contacts.append(w->data.get(), stamp, entries);
        }
        *out = entries.data();
        *count = static_cast<uint32_t>(entries.size());
    });
}
}  // extern "C"
