// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0
//
// C++ native module framework.

#pragma once

#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cerrno>
#include <cstdlib>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <unistd.h>

#include "dimos/native/config.hpp"
#include "dimos/native/lcm_codec.hpp"
#include "dimos/native/log.hpp"
#include "dimos/native/transport.hpp"

namespace dimos::native {

template <class T>
using EncodeFn = std::function<std::vector<uint8_t>(const T&)>;
template <class T>
using DecodeFn = std::function<T(const uint8_t*, std::size_t)>;
template <class T>
using HandlerFn = std::function<void(T)>;

constexpr std::size_t INPUT_QUEUE_CAPACITY = 128;
constexpr std::size_t PUBLISH_QUEUE_CAPACITY = 32;

// Process-wide shutdown flag, set from an async-signal-safe handler. A native
// module exits when the coordinator sends SIGTERM (or on Ctrl-C).
inline std::atomic<bool>& shutdown_flag() {
    static std::atomic<bool> flag{false};
    return flag;
}

// Write end of the pipe a stop signal wakes waits through, or -1 when nothing listens.
inline std::atomic<int>& signal_wake_fd() {
    static std::atomic<int> fd{-1};
    return fd;
}

extern "C" inline void dimos_native_handle_signal(int /*sig*/) {
    shutdown_flag().store(true, std::memory_order_relaxed);
    const int fd = signal_wake_fd().load();
    if (fd >= 0) {
        const char byte = 0;
        [[maybe_unused]] const ssize_t written = ::write(fd, &byte, 1);
    }
}

inline void install_signal_handlers() {
    std::signal(SIGINT, dimos_native_handle_signal);
    std::signal(SIGTERM, dimos_native_handle_signal);
}

// Wakes the handle() dispatch loop. The counter lets the loop snapshot before
// draining, so a notify landing mid-round is never lost. Single waiter.
class Notifier {
public:
    void notify() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++pending_;
        }
        cv_.notify_one();
    }

    // Snapshot the notification count. Take this before a drain round so a
    // message that arrives during the round still blocks the following wait.
    std::uint64_t seq() {
        std::lock_guard<std::mutex> lock(mutex_);
        return pending_;
    }

    // Wait until a notify lands after seq, stop fires, or the timeout elapses.
    void wait_for(std::uint64_t seq, std::chrono::milliseconds timeout,
                  const std::function<bool()>& stop) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, timeout, [&] { return pending_ != seq || stop(); });
    }

    // Wait until a notify lands after seq or stop fires.
    void wait(std::uint64_t seq, const std::function<bool()>& stop) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] { return pending_ != seq || stop(); });
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    std::uint64_t pending_ = 0;
};

// Turns a stop signal into a notify, so a wait on the notifier needs no timeout.
class SignalWake {
public:
    explicit SignalWake(Notifier& notifier) {
        int fds[2];
        if (::pipe(fds) != 0) {
            throw std::runtime_error("SignalWake: pipe failed");
        }
        read_fd_ = fds[0];
        write_fd_ = fds[1];
        thread_ = std::thread([this, &notifier] {
            char byte;
            while (true) {
                const ssize_t got = ::read(read_fd_, &byte, 1);
                if (got == 1) {
                    notifier.notify();
                } else if (got == 0 || errno != EINTR) {
                    return;
                }
            }
        });
        signal_wake_fd().store(write_fd_);
    }

    ~SignalWake() {
        signal_wake_fd().store(-1);
        ::close(write_fd_);
        thread_.join();
        ::close(read_fd_);
    }

    SignalWake(const SignalWake&) = delete;
    SignalWake& operator=(const SignalWake&) = delete;

private:
    int read_fd_ = -1;
    int write_fd_ = -1;
    std::thread thread_;
};

// Type-erased handle the dispatch loop uses to drain one message from an input.
struct InputPort {
    virtual ~InputPort() = default;
    virtual bool drain_one() = 0;
    virtual Dispatch make_dispatch() = 0;
};

template <class T>
class InputChannel : public InputPort {
public:
    InputChannel(std::string topic, DecodeFn<T> decode, HandlerFn<T> handler, Notifier* notifier)
        : topic_(std::move(topic)),
          decode_(std::move(decode)),
          handler_(std::move(handler)),
          notifier_(notifier) {}

    // Runs on the transport receive thread: decode, then enqueue for the handler.
    Dispatch make_dispatch() override {
        return [this](const uint8_t* data, std::size_t len) {
            T msg;
            try {
                msg = decode_(data, len);
            } catch (const std::exception& e) {
                DIMOS_ERROR_THROTTLED(log::from_secs(1), "decode error",
                                      log::Field("topic", topic_),
                                      log::Field("error", std::string(e.what())));
                return;
            }
            push(std::move(msg));
        };
    }

    bool drain_one() override {
        T msg;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queue_.empty()) {
                return false;
            }
            msg = std::move(queue_.front());
            queue_.pop_front();
        }
        // A throwing handler drops its message, not the dispatch loop.
        try {
            handler_(std::move(msg));
        } catch (const std::exception& e) {
            DIMOS_ERROR_THROTTLED(log::from_secs(1), "handler error",
                                  log::Field("topic", topic_),
                                  log::Field("error", std::string(e.what())));
        } catch (...) {
            DIMOS_ERROR_THROTTLED(log::from_secs(1), "handler error",
                                  log::Field("topic", topic_),
                                  log::Field("error", std::string("non-standard exception")));
        }
        return true;
    }

private:
    void push(T msg) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queue_.size() >= INPUT_QUEUE_CAPACITY) {
                std::uint64_t n = dropped_.fetch_add(1, std::memory_order_relaxed) + 1;
                if (log::check_and_record(last_warn_ns_, log::from_secs(1))) {
                    log::warn("handler full, dropping message",
                              {log::Field("topic", topic_),
                               log::Field("dropped", static_cast<std::int64_t>(n)),
                               log::Field("capacity",
                                          static_cast<std::int64_t>(INPUT_QUEUE_CAPACITY))});
                }
                return;
            }
            queue_.push_back(std::move(msg));
        }
        notifier_->notify();
    }

    std::string topic_;
    DecodeFn<T> decode_;
    HandlerFn<T> handler_;
    Notifier* notifier_;
    std::mutex mutex_;
    std::deque<T> queue_;
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<std::uint64_t> last_warn_ns_{0};
};

// Bounded outbound queue for one channel, drained by a dedicated worker thread.
class PublishQueue {
public:
    explicit PublishQueue(std::string channel) : channel_(std::move(channel)) {}

    void push(std::vector<uint8_t> data) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopped_) {
                return;
            }
            if (queue_.size() >= PUBLISH_QUEUE_CAPACITY) {
                std::uint64_t n = dropped_.fetch_add(1, std::memory_order_relaxed) + 1;
                if (log::check_and_record(last_warn_ns_, log::from_secs(1))) {
                    log::warn("publish queue full, dropping message",
                              {log::Field("channel", channel_),
                               log::Field("dropped", static_cast<std::int64_t>(n)),
                               log::Field("capacity",
                                          static_cast<std::int64_t>(PUBLISH_QUEUE_CAPACITY))});
                }
                return;
            }
            queue_.push_back(std::move(data));
        }
        cv_.notify_one();
    }

    // Worker blocks here until a message is available or the queue is stopped
    // and drained. Returns false only when there is nothing left to publish.
    bool pop(std::vector<uint8_t>& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return stopped_ || !queue_.empty(); });
        if (!queue_.empty()) {
            out = std::move(queue_.front());
            queue_.pop_front();
            return true;
        }
        return false;
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
        }
        cv_.notify_all();
    }

    const std::string& channel() const { return channel_; }

private:
    std::string channel_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::vector<uint8_t>> queue_;
    bool stopped_ = false;
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<std::uint64_t> last_warn_ns_{0};
};

template <class T>
class Output {
public:
    Output() = default;
    Output(EncodeFn<T> encode, std::shared_ptr<PublishQueue> queue)
        : encode_(std::move(encode)), queue_(std::move(queue)) {}

    void publish(const T& msg) const {
        if (!queue_) {
            throw std::runtime_error("Output published before build() wired it");
        }
        queue_->push(encode_(msg));
    }

private:
    EncodeFn<T> encode_;
    std::shared_ptr<PublishQueue> queue_;
};

class Builder {
public:
    Builder(std::unordered_map<std::string, std::string> topics, Notifier* notifier)
        : topics_(std::move(topics)), notifier_(notifier) {}

    // Explicit decoder + handler form. Use for a lambda or a non-lcm decoder.
    template <class T>
    void input(const std::string& port, DecodeFn<T> decode, HandlerFn<T> handler) {
        std::string topic = topic_for(port);
        auto channel = std::make_unique<InputChannel<T>>(topic, std::move(decode),
                                                         std::move(handler), notifier_);
        routes_.emplace_back(topic, channel->make_dispatch());
        input_ports_.push_back(channel.get());
        owned_inputs_.push_back(std::move(channel));
    }

    /// Handlers run serialized, so they touch module state without locks.
    template <class T, class Self>
    void input(const std::string& port, void (Self::*handler)(const T&), Self* self,
               DecodeFn<T> decode = lcm_decode<T>) {
        input<T>(port, std::move(decode),
                 [self, handler](T msg) { (self->*handler)(msg); });
    }

    /// publish() hands off to a per-channel worker, so it never blocks.
    template <class T>
    Output<T> output(const std::string& port, EncodeFn<T> encode = lcm_encode<T>) {
        std::string topic = topic_for(port);
        auto queue = std::make_shared<PublishQueue>(topic);
        publish_queues_.push_back(queue);
        return Output<T>(std::move(encode), queue);
    }

    std::string topic_for(const std::string& port) {
        requested_.insert(port);
        auto it = topics_.find(port);
        return it == topics_.end() ? "/" + port : it->second;
    }

    // An unsent topic leaves the port on a fallback name nothing else publishes
    // to. Rust also rejects the reverse, a topic no port claimed.
    // TODO: add tf port type to C++ to match rust (so we can better check input)
    void enforce_topics_match_ports() const {
        std::vector<std::string> missing;
        for (const std::string& port : requested_) {
            if (topics_.find(port) == topics_.end()) {
                missing.push_back(port);
            }
        }
        if (missing.empty()) {
            return;
        }
        std::vector<std::string> unexpected;
        for (const auto& topic : topics_) {
            if (requested_.find(topic.first) == requested_.end()) {
                unexpected.push_back(topic.first);
            }
        }
        std::sort(unexpected.begin(), unexpected.end());
        throw std::runtime_error("topics do not match module ports: missing " +
                                 quoted_list(missing) + ", unexpected " +
                                 quoted_list(unexpected));
    }

    const std::vector<std::pair<std::string, Dispatch>>& routes() const { return routes_; }
    const std::vector<InputPort*>& input_ports() const { return input_ports_; }
    const std::vector<std::shared_ptr<PublishQueue>>& publish_queues() const {
        return publish_queues_;
    }

private:
    std::unordered_map<std::string, std::string> topics_;
    std::set<std::string> requested_;
    Notifier* notifier_;
    std::vector<std::pair<std::string, Dispatch>> routes_;
    std::vector<std::unique_ptr<InputPort>> owned_inputs_;
    std::vector<InputPort*> input_ports_;
    std::vector<std::shared_ptr<PublishQueue>> publish_queues_;
};

inline void publish_worker_loop(PublishQueue* queue, Transport* transport) {
    std::vector<uint8_t> data;
    while (queue->pop(data)) {
        transport->publish(queue->channel(), std::move(data));
    }
}

class Module {
public:
    virtual ~Module() = default;

    virtual void build(Builder& builder, Config& config) = 0;
    virtual void setup() {}
    virtual void handle() { default_handle(); }
    virtual void teardown() {}

    // Framework use only: wires the dispatch loop to the built inputs.
    void bind_runtime(const std::vector<InputPort*>* ports, Notifier* notifier) {
        ports_ = ports;
        notifier_ = notifier;
    }

protected:
    bool shutdown_requested() const {
        return shutdown_flag().load(std::memory_order_relaxed);
    }

    // Default main body: round-robin drain inputs (fair, one per input per round)
    // until shutdown. With no inputs, just wait for shutdown.
    void default_handle() {
        constexpr auto POLL_INTERVAL = std::chrono::milliseconds(100);
        while (!shutdown_requested()) {
            // Snapshot before draining so a message that lands mid-round blocks
            // the wait below instead of sleeping until the poll timeout.
            std::uint64_t seq = notifier_ != nullptr ? notifier_->seq() : 0;
            bool progressed = false;
            if (ports_ != nullptr) {
                for (InputPort* port : *ports_) {
                    if (port->drain_one()) {
                        progressed = true;
                    }
                }
            }
            if (!progressed) {
                if (notifier_ != nullptr) {
                    notifier_->wait_for(seq, POLL_INTERVAL, [this] { return shutdown_requested(); });
                } else {
                    std::this_thread::sleep_for(POLL_INTERVAL);
                }
            }
        }
    }

private:
    const std::vector<InputPort*>* ports_ = nullptr;
    Notifier* notifier_ = nullptr;
};

// Serves the wrapper's start and stop and registers them, like the Rust SDK's run_module_core: start runs handle(), stop ends it.
class Lifecycle {
public:
    /// None when the launch line has no start and stop to serve.
    static std::shared_ptr<Lifecycle> from_launch(const nlohmann::json& launch, Transport& transport,
                                                  Notifier& notifier) {
        const auto rpc = launch.find("rpc");
        if (rpc == launch.end() || !rpc->is_object() || !rpc->contains("start")) {
            return nullptr;
        }
        // Shared with the transport's callbacks, which can outlive run_fallible's own handle.
        std::shared_ptr<Lifecycle> lifecycle(new Lifecycle(rpc->at("register"), notifier));
        // The wrapper's rpc message version, which every request and answer carries.
        const auto wire_version = rpc->at("wire_version").get<std::uint64_t>();
        transport.serve_rpc(rpc->at("start"), wire_version, [lifecycle](Respond respond) {
            lifecycle->on_start(std::move(respond));
        });
        transport.serve_rpc(rpc->at("stop"), wire_version, [lifecycle](Respond respond) {
            lifecycle->on_stop(std::move(respond));
        });
        return lifecycle;
    }

    /// Tell the wrapper the module serves its start and stop, and no other rpcs.
    void register_with(Transport& transport) {
        const nlohmann::json registration = {{"kind", register_.at("kind")},
                                             {"name", register_.at("name")},
                                             {"rpcs", nlohmann::json::array()}};
        transport.publish_once_heard(register_.at("channel").get<std::string>(),
                                     nlohmann::json::to_cbor(registration));
    }

    /// Wait for the start call and answer it (true), or a stop call or shutdown first (false).
    bool wait_for_start() {
        while (true) {
            const std::uint64_t seq = notifier_.seq();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (start_.has_value()) {
                    started_ = true;
                    answer(*start_);
                    start_.reset();
                    return true;
                }
                if (stop_.has_value() || shutdown_flag().load(std::memory_order_relaxed)) {
                    return false;
                }
            }
            notifier_.wait(seq, [] { return shutdown_flag().load(std::memory_order_relaxed); });
        }
    }

    /// Answer the stop call, once the module has stopped; a start that came too late goes unanswered.
    void finish() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_.has_value()) {
            answer(*stop_);
            stop_.reset();
        }
        start_.reset();
        // The notifier dies with run_fallible, before the transport's callbacks do.
        finished_ = true;
    }

private:
    Lifecycle(nlohmann::json register_section, Notifier& notifier)
        : register_(std::move(register_section)), notifier_(notifier) {}

    void on_start(Respond respond) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (started_ || finished_ || start_.has_value()) {
            // A repeated start is answered and does nothing.
            answer(respond);
            return;
        }
        start_ = std::move(respond);
        notifier_.notify();
    }

    void on_stop(Respond respond) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (finished_) {
            // Stopped already.
            answer(respond);
            return;
        }
        stop_ = std::move(respond);
        // Ends handle(), or the wait for start.
        shutdown_flag().store(true, std::memory_order_relaxed);
        notifier_.notify();
    }

    static void answer(const Respond& respond) {
        if (!respond) {
            return;
        }
        try {
            respond();
        } catch (const std::exception& e) {
            log::error("failed to answer the wrapper's rpc", {log::Field("error", std::string(e.what()))});
        }
    }

    nlohmann::json register_;
    Notifier& notifier_;
    std::mutex mutex_;
    bool started_ = false;
    bool finished_ = false;
    std::optional<Respond> start_;
    std::optional<Respond> stop_;
};

// The coordinator's stdin line: the topics and config this SDK reads out of it,
// plus the whole blob, which the transport reads its own keys off.
struct StdinConfig {
    std::unordered_map<std::string, std::string> topics;
    nlohmann::json config;
    nlohmann::json launch;
};

inline StdinConfig parse_stdin_config(const std::string& line) {
    constexpr const char* WHITESPACE = " \t\n\v\f\r";
    std::size_t begin = line.find_first_not_of(WHITESPACE);
    std::size_t end = line.find_last_not_of(WHITESPACE);
    std::string trimmed =
        begin == std::string::npos ? std::string() : line.substr(begin, end - begin + 1);

    StdinConfig out;
    nlohmann::json blob = nlohmann::json::parse(trimmed);
    if (!blob.is_object()) {
        throw std::runtime_error("stdin config must be a JSON object");
    }
    if (blob.contains("topics") && blob["topics"].is_object()) {
        for (auto it = blob["topics"].begin(); it != blob["topics"].end(); ++it) {
            if (it.value().is_string()) {
                out.topics[it.key()] = it.value().get<std::string>();
            }
        }
    }
    auto config = blob.find("config");
    if (config == blob.end()) {
        throw std::runtime_error(
            "missing 'config' field in stdin JSON: coordinator must always send a config object");
    }
    out.config = *config;
    out.launch = std::move(blob);
    return out;
}

/// Read the coordinator's launch line off stdin. The transport is built from it,
/// so it is read before the transport exists.
inline StdinConfig read_stdin_config() {
    std::string line;
    std::getline(std::cin, line);
    return parse_stdin_config(line);
}

template <class M>
void run_fallible(std::unique_ptr<Transport> transport, StdinConfig parsed) {
    transport->set_publisher_qos(parsed.launch.contains("qos") ? parsed.launch["qos"]
                                                              : nlohmann::json());

    Notifier notifier;
    Builder builder(std::move(parsed.topics), &notifier);
    M module;
    Config config(std::move(parsed.config));
    module.build(builder, config);
    config.enforce_all_consumed();
    builder.enforce_topics_match_ports();

    std::vector<std::thread> workers;

    // Stop the workers and transport before builder and notifier are destroyed,
    // on every exit path. Declared before anything starts a thread, so a throw
    // part-way through startup still tears down what was already running.
    struct Shutdown {
        Builder& builder;
        std::vector<std::thread>& workers;
        std::unique_ptr<Transport>& transport;
        ~Shutdown() {
            for (const auto& queue : builder.publish_queues()) {
                queue->stop();
            }
            for (std::thread& worker : workers) {
                if (worker.joinable()) {
                    worker.join();
                }
            }
            transport.reset();
        }
    } shutdown{builder, workers, transport};

    for (const auto& route : builder.routes()) {
        transport->subscribe(route.first, route.second);
    }

    workers.reserve(builder.publish_queues().size());
    for (const auto& queue : builder.publish_queues()) {
        workers.emplace_back(publish_worker_loop, queue.get(), transport.get());
    }

    install_signal_handlers();
    SignalWake signal_wake(notifier);
    module.bind_runtime(&builder.input_ports(), &notifier);
    std::shared_ptr<Lifecycle> lifecycle = Lifecycle::from_launch(parsed.launch, *transport, notifier);
    // Answers the stop call after teardown, on every exit path.
    struct Finish {
        Lifecycle* lifecycle;
        ~Finish() {
            if (lifecycle != nullptr) {
                lifecycle->finish();
            }
        }
    } finish{lifecycle.get()};

    // Run teardown on the throw path too, so the module's threads join before it
    // is destroyed. A leftover joinable std::thread would call std::terminate.
    try {
        module.setup();
        if (lifecycle == nullptr) {
            module.handle();
        } else {
            lifecycle->register_with(*transport);
            if (lifecycle->wait_for_start()) {
                module.handle();
            }
        }
    } catch (...) {
        try {
            module.teardown();
        } catch (...) {
        }
        throw;
    }
    module.teardown();
}

/// Run module `M` over `transport`, blocking until shutdown. Any startup error
/// is logged and the process exits non-zero.
template <class M>
void run(std::unique_ptr<Transport> transport, StdinConfig parsed) {
    try {
        run_fallible<M>(std::move(transport), std::move(parsed));
    } catch (const std::exception& e) {
        log::error(e.what());
        std::exit(1);
    }
}

}  // namespace dimos::native
