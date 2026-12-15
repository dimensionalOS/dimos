// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0
//
// DrDDSChannel construction that runs on either DeepRobotics SDK.
//
// drddslib 1.2 constructs a channel from (topic, domain, use_shm, topic_prefix),
// drddslib 1.1 from (topic, domain). libdrdds.so exports the two forms under
// different symbols, and everything else the bridge uses of the class is the
// same in both, so make_channel looks the constructor up in the loaded library
// and calls it on storage it allocated. The process exits when the library has
// neither form.

#pragma once

#include "drdds/core/drdds_core.h"

#include <dlfcn.h>

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <new>
#include <string>
#include <typeinfo>

namespace drdds_channel {

constexpr char kTopicPrefix[] = "rt";
// std::string, as the Itanium C++ ABI mangles it.
constexpr char kString[] = "NSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE";

// The last name of a mangled nested name: "4Gait" of "N5drdds3msg4GaitE".
inline std::string last_name(const std::string& nested) {
    std::string name;
    for (size_t at = 1; at < nested.size() && nested[at] != 'E';) {
        size_t digits = 0;
        const size_t length = std::stoul(nested.substr(at), &digits);
        name = nested.substr(at, digits + length);
        at += digits + length;
    }
    return name;
}

// Calls the constructor libdrdds.so exports. A std::string argument is passed
// by value in C++, which the ABI turns into the address of a caller-owned copy.
template <class Channel, class... Handler>
std::unique_ptr<Channel> construct(const std::string& leading_types,
                                   const char* topic_substitution, std::string topic,
                                   int domain, bool use_shm, Handler... handler) {
    using Sdk11 = void (*)(void*, Handler..., std::string*, int);
    using Sdk12 = void (*)(void*, Handler..., std::string*, int, bool, std::string*);
    const std::string sdk11 =
        std::string("_ZN") + typeid(Channel).name() + "C1E" + leading_types + kString + "i";
    const std::string sdk12 = sdk11 + "b" + topic_substitution;

    void* storage = ::operator new(sizeof(Channel));
    if (void* constructor = dlsym(RTLD_DEFAULT, sdk12.c_str())) {
        std::string prefix = kTopicPrefix;
        reinterpret_cast<Sdk12>(constructor)(storage, handler..., &topic, domain, use_shm,
                                             &prefix);
    } else if (void* constructor = dlsym(RTLD_DEFAULT, sdk11.c_str())) {
        reinterpret_cast<Sdk11>(constructor)(storage, handler..., &topic, domain);
    } else {
        fprintf(stderr,
                "[bridge] libdrdds.so has no DrDDSChannel constructor this bridge knows:\n"
                "[bridge]   %s\n[bridge]   %s\n",
                sdk12.c_str(), sdk11.c_str());
        std::exit(1);
    }
    return std::unique_ptr<Channel>(static_cast<Channel*>(storage));
}

// A publishing channel. use_shm applies on drddslib 1.2 only.
template <class PubSubType>
std::unique_ptr<DrDDSChannel<PubSubType>> make_channel(const std::string& topic, int domain,
                                                       bool use_shm) {
    return construct<DrDDSChannel<PubSubType>>("", "S9_", topic, domain, use_shm);
}

// A subscribing channel. The message has to share the PubSubType's namespace,
// two levels deep (drdds::msg), for the symbol to be found.
template <class PubSubType>
std::unique_ptr<DrDDSChannel<PubSubType>> make_channel(
    const std::function<void(const typename PubSubType::type*)>& handler,
    const std::string& topic, int domain, bool use_shm) {
    const std::string message = last_name(typeid(typename PubSubType::type).name());
    return construct<DrDDSChannel<PubSubType>>("RKSt8functionIFvPKNS1_" + message + "EEE", "SH_",
                                               topic, domain, use_shm, &handler);
}

}  // namespace drdds_channel
