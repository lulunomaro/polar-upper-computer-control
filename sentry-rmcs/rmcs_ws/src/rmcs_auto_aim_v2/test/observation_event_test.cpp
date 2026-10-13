#include "kernel/command_safety.hpp"

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
static_assert(std::same_as<Clock, std::chrono::steady_clock>);

namespace {
int checks = 0;
auto require(bool value, const char* message) -> void {
    ++checks;
    if (!value) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
struct Frame { Timestamp exposure_timestamp; int gimbal; };
struct StaticTarget {
    Point3d point { 5., 0., 0. };
    auto get_direction() const -> Point3d { return point; }
    auto get_rotation_speed() const -> double { return 0.; }
    auto get_aimpoints() const -> AimPoints { return { AimPoint { point } }; }
    auto transition(double) -> void { }
};
auto target_at(Timestamp t) -> Trackable::Unique {
    return make_trackable(t, StaticTarget { }, DeviceId::HERO);
}
}

int main() {
    const auto t = Timestamp { 1000s };
    ObservationOrder order;
    for (auto bad : { Timestamp { }, Timestamp::min(), t + 1ns, Timestamp::max(), t - 101ms }) {
        require(!order.accept(bad, t), "invalid input rejected before advancing watermark");
        require(order.latest_timestamp() == Timestamp { }, "invalid input cannot poison watermark");
    }
    require(order.accept(t - 100ms, t), "inclusive 100ms accepted");
    require(!order.accept(t - 100ms, t), "duplicate exposure rejected");
    require(order.accept(t - 50ms, t), "newer valid exposure accepted");
    require(!order.accept(t - 75ms, t), "older but still fresh exposure rejected");
    require(!order.accept(t + 5ms, t), "future exposure rejected after prior success");
    require(order.accept(t, t), "future rejection leaves later valid input available");

    OrderedObservationMailbox<Frame> mailbox;
    const auto submit = [&](Timestamp capture, Timestamp now, int gimbal) {
        return mailbox.submit(std::make_shared<Frame>(Frame { capture, gimbal }), now);
    };
    int gimbal = 0, tracker_updates = 0;
    Timestamp model_stamp { };
    const auto consume = [&](Timestamp now) {
        if (auto frame = mailbox.take(now)) {
            // The exact seam used before production gimbal and Tracker updates.
            gimbal = frame->gimbal;
            model_stamp = frame->exposure_timestamp;
            ++tracker_updates;
        }
    };
    require(submit(t - 10ms, t, 10), "enqueue valid frame");
    require(!submit(t - 20ms, t, 20), "arrival order cannot replace newer pending exposure");
    require(!submit(t + 1ns, t, 90), "future frame cannot replace pending frame");
    consume(t);
    require(gimbal == 10 && model_stamp == t - 10ms && tracker_updates == 1,
        "only accepted exposure reaches gimbal/model update boundary");
    require(!submit(t - 10ms, t, 80), "consumed duplicate rejected");
    consume(t);
    require(gimbal == 10 && tracker_updates == 1, "rejected input cannot mutate gimbal/model");
    require(submit(t, t, 30), "fresh frame after rejected future accepted");
    consume(t + 100ms + 1ns);
    require(gimbal == 10 && tracker_updates == 1, "queue ageing rejected before gimbal/model");
    require(submit(t + 101ms, t + 101ms, 40), "new input after queue expiry accepted");
    consume(t + 101ms);
    require(gimbal == 40 && tracker_updates == 2, "normal processing resumes after expiry");
    require(!mailbox.pending(), "slot is drained");

    // Simultaneous callbacks can never replace a newer pending exposure with an old one.
    OrderedObservationMailbox<Frame> concurrent;
    std::vector<std::jthread> writers;
    for (int n = 0; n < 4; ++n) writers.emplace_back([&, n] {
        for (int i = n; i < 100; i += 4)
            concurrent.submit(std::make_shared<Frame>(Frame { t + i * 1ns, i }), t + 100ns);
    });
    writers.clear();
    const auto newest = concurrent.take(t + 100ns);
    require(newest && newest->gimbal == 99, "mutex slot preserves newest exposure under concurrency");

    auto config = FireController::Config { };
    config.bullet_speed = 22.5;
    config.shoot_delay = 0.02;
    config.rune_idle_duration = config.rune_shoot_duration = 0.2;
    FireController fire { config };
    ObservationResultGate gate;
    Trackable::Unique current;
    require(!gate.shoot_allowed(), "no observation starts inhibited");
    auto incoming = target_at(t);
    require(accept_observation_result(gate, current, t, true, incoming, t), "observed result accepted");
    auto state = FireController::State { .timestamp = t };
    auto output = safe_control_tick(fire, current, state, gate.shoot_allowed());
    require(output.should_track, "real trajectory solver tracks valid observation");
    state.yaw = output.aimed.aim_yaw;
    state.pitch = output.aimed.pitch;
    output = safe_control_tick(fire, current, state, gate.shoot_allowed());
    require(output.aimed.shoot, "real aligned fire controller shoots observed target");
    state.timestamp = t + 20ms;
    output = safe_control_tick(fire, current, state, gate.shoot_allowed());
    require(output.should_track && output.aimed.shoot, "no frame retains original short coast/fire behavior");
    require(current->get_timestamp() == t, "no-frame coast never restamps target");

    Trackable::Unique empty;
    require(accept_observation_result(gate, current, t + 30ms, false, empty, t + 30ms),
        "fresh explicit empty is an accepted completed-frame event");
    require(!gate.shoot_allowed() && current && current->get_timestamp() == t,
        "empty inhibits fire while retaining old target at its original timestamp");
    state.timestamp = t + 30ms;
    output = safe_control_tick(fire, current, state, gate.shoot_allowed());
    require(output.should_track && !output.aimed.shoot, "explicit empty preserves coast but inhibits real fire");
    incoming = target_at(t + 20ms);
    require(!accept_observation_result(gate, current, t + 20ms, true, incoming, t + 40ms),
        "late successful result older than empty is rejected");
    incoming = target_at(t + 30ms);
    require(!accept_observation_result(gate, current, t + 30ms, true, incoming, t + 40ms),
        "duplicate success cannot replace same-frame empty");
    incoming = target_at(t + 90ms);
    require(!accept_observation_result(gate, current, t + 90ms, true, incoming, t + 40ms),
        "future result cannot lift inhibition or poison consumer watermark");
    require(gate.latest_timestamp() == t + 30ms, "future event leaves consumer watermark unchanged");
    for (auto invalid : { Timestamp { }, Timestamp::min(), t - 101ms }) {
        incoming = target_at(invalid);
        require(!accept_observation_result(gate, current, invalid, true, incoming, t + 40ms),
            "consumer also rejects zero/negative/over-age events");
    }
    for (auto age : { 40ms, 70ms, 100ms }) {
        state.timestamp = t + age;
        output = safe_control_tick(fire, current, state, gate.shoot_allowed());
        require(output.should_track && !output.aimed.shoot, "silence after empty never automatically re-enables fire");
        require(current->get_timestamp() == t, "empty coast cannot extend observation age");
    }
    state.timestamp = t + 100ms + 1ns;
    output = safe_control_tick(fire, current, state, gate.shoot_allowed());
    require(!output.should_track && !output.aimed.shoot && !current,
        "original 100ms+1ns timeout clears all tracking and firing");

    incoming = target_at(t + 110ms);
    require(accept_observation_result(gate, current, t + 110ms, true, incoming, t + 110ms),
        "new valid observation after empty/timeout restores permission");
    state.timestamp = t + 110ms;
    output = safe_control_tick(fire, current, state, gate.shoot_allowed());
    require(output.should_track && output.aimed.shoot, "reacquired aligned observation can fire");
    output = safe_control_tick(fire, current, state, gate.shoot_allowed() && false);
    require(output.should_track && !output.aimed.shoot, "manual gate remains conjunctive");

    // Outpost/rune retained states and prediction-only rune state times are not observations.
    incoming = target_at(t + 110ms);
    require(accept_observation_result(gate, current, t + 120ms, true, incoming, t + 120ms),
        "mismatched model/event stamp handled as explicit empty");
    require(!gate.shoot_allowed() && current->get_timestamp() == t + 110ms,
        "old model cannot masquerade as a new observation");
    incoming = target_at(t + 130ms);
    require(accept_observation_result(gate, current, t + 130ms, false, incoming, t + 130ms),
        "prediction-only current-stamped model event accepted as no observation");
    require(!gate.shoot_allowed() && current->get_timestamp() == t + 110ms,
        "prediction state cannot renew old coast target or clear inhibition");
    require(accept_observation_result(gate, current, t + 140ms, true, empty, t + 140ms),
        "missing target with observed flag treated conservatively as empty");
    require(!gate.shoot_allowed(), "null observed result cannot permit fire");
    incoming = target_at(t + 150ms);
    require(accept_observation_result(gate, current, t + 150ms, true, incoming, t + 150ms),
        "new valid result still restores permission after malformed retained results");
    require(gate.shoot_allowed() && current->get_timestamp() == t + 150ms,
        "restoration requires exact exposure match plus observed flag plus target");
    require(!accept_observation_result(gate, current, t + 145ms, false, empty, t + 150ms),
        "late empty event older than a fresh success cannot inhibit the newer result");
    require(gate.shoot_allowed() && current->get_timestamp() == t + 150ms,
        "out-of-order empty cannot roll consumer state backward");
    incoming = target_at(t + 10000ms);
    require(!accept_observation_result(gate, current, t + 10000ms, true, incoming, t + 160ms),
        "far-future result rejected without advancing consumer watermark");
    incoming = target_at(t + 160ms);
    require(accept_observation_result(gate, current, t + 160ms, true, incoming, t + 160ms),
        "genuine fresh event before rejected future remains eligible");
    std::cout << "PASS: " << checks << " production observation-order/event/coast/fire checks\n";
}
