// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0
//
// Records what its wrapper's start and stop made it do, for the Python end-to-end test.

#include <fstream>
#include <string>

#include "dimos/native.hpp"

using dimos::native::Builder;
using dimos::native::Config;
using dimos::native::Module;

struct ProbeConfig {
    std::string marker;
};

class LifecycleProbe : public Module {
public:
    void build(Builder& /*builder*/, Config& config) override { config_ = config.parse<ProbeConfig>(); }

    void handle() override {
        handled_ = true;
        default_handle();
    }

    void teardown() override { std::ofstream(config_.marker) << (handled_ ? "handled, stopped" : "stopped"); }

private:
    ProbeConfig config_;
    bool handled_ = false;
};

int main() {
    dimos::native::run_with_transport<LifecycleProbe>();
    return 0;
}
