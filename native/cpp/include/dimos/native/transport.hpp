// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0
//
// Transport seam for dimos C++ native modules. The runtime talks to the wire
// only through this interface, so the pub/sub protocol is the sole coupling
// point.

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

namespace dimos::native {

/// Per-channel callback invoked with each inbound message's raw payload bytes.
/// Decoding and routing happen inside the callback, never in the transport.
using Dispatch = std::function<void(const uint8_t* data, std::size_t len)>;

/// Answers one rpc call with None; empty for a call_nowait, which wants no answer.
using Respond = std::function<void()>;
/// Called with each call to an rpc the module serves.
using RpcHandler = std::function<void(Respond respond)>;

/// `RPC_WIRE_VERSION` in dimos/protocol/rpc/pubsubrpc.py.
inline constexpr std::uint64_t RPC_WIRE_VERSION = 1;

/// Abstract transport supporting publishing and subscribing to topics.
class Transport {
public:
    virtual ~Transport() = default;

    /// Publish an owned payload on `channel`. Called from that channel's
    /// dedicated publish worker, so blocking here stalls only its own channel.
    virtual void publish(const std::string& channel, std::vector<uint8_t> data) = 0;

    /// Register `on_msg` to receive every payload delivered on `channel`.
    virtual void subscribe(const std::string& channel, Dispatch on_msg) = 0;

    /// Apply the per-channel publisher QoS the coordinator sends, the `qos`
    /// object off the launch line or null when absent. Called once before the
    /// first publish. Transports without per-topic QoS ignore it.
    virtual void set_publisher_qos(const nlohmann::json& /*qos*/) {}

    /// Send one message on `channel` once a subscriber can hear it; a plain publish by default.
    virtual void publish_once_heard(const std::string& channel, std::vector<uint8_t> data) {
        publish(channel, std::move(data));
    }

    /// Serve the rpc at `address`, a launch-line rpc address. The default speaks python's
    /// pubsub rpc envelope (`PubSubRPCMixin`), like the Rust SDK's `serve_over_pubsub`.
    virtual void serve_rpc(const nlohmann::json& address, RpcHandler on_call) {
        const std::string name = address.at("name").get<std::string>();
        const std::string response = address.at("response").get<std::string>();
        subscribe(address.at("request").get<std::string>(),
                  [this, name, response, on_call = std::move(on_call)](const uint8_t* data,
                                                                        std::size_t len) {
                      const nlohmann::json request = nlohmann::json::from_cbor(
                          data, data + len, true, false, nlohmann::json::cbor_tag_handler_t::ignore);
                      if (!request.is_object() || request.value("v", nlohmann::json()) != RPC_WIRE_VERSION ||
                          request.value("name", nlohmann::json()) != name) {
                          return;
                      }
                      const auto id = request.find("id");
                      if (id == request.end() || !id->is_number()) {
                          on_call(Respond());
                          return;
                      }
                      on_call([this, response, id = id->get<double>()] {
                          const nlohmann::json reply = {
                              {"v", RPC_WIRE_VERSION},
                              {"id", id},
                              {"res", nlohmann::json::binary(nlohmann::json::to_cbor(nullptr))}};
                          publish(response, nlohmann::json::to_cbor(reply));
                      });
                  });
    }
};

}  // namespace dimos::native
