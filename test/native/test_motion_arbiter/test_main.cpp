// test_motion_arbiter -- native doctest suite for the shared MotionArbiter core
// Constraints:
// - Hardware-free and deterministic: a synthetic microsecond clock and an ideal
//   emitter that renders the steering word exactly, inside the LP core's fence
//   while its lease is live (lp_quad.c). No IDF, no FreeRTOS.
// - Compiles flagship_p4/src/motion/MotionArbiter.cpp itself, the one copy the
//   board and the sim both link, so a gate change is caught here before either.
// - The arbiter plans with Kinetic² (kinetic2::Engine<1>), the only planner.
//   The STOP cases also compile the pattern generator, the gate's one client.
// See: flagship_p4/src/motion/MotionArbiter.h, bd val-sf7.1

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// Named here so the dependency finder builds them; the .cpp below needs all three.
#include "geiger/geiger.h"
#include "kinetic2/types.hpp"   // the cases name its anomaly kinds
#include "valence/generated/registry_constants.hpp"

#include "../../../flagship_p4/src/motion/MotionArbiter.cpp"
#include "../../../flagship_p4/src/patterns/advanced/AdvancedPattern.cpp"
#include "../../../flagship_p4/src/patterns/PatternEngine.cpp"
#include "../../../sim/neutrino/src/IdealEmitter.h"

using valence::MotionAnomaly;
using valence::MotionArbiter;
using valence::MotionCensus;
using valence::MotionEmitter;
using valence::MotionIntent;
using valence::MotionSource;
using valence::AdvancedGenerator;
using valence::ClassicGenerator;
using valence::PatternEngine;
using valence::PatternInputs;
using valence::PatternSettings;

namespace {

uint64_t g_now_us = 1'000'000;

// A window write landed INSIDE a planner tick, as a hub task preempting the
// planner would (bd val-8es): at the clock read that times the solve (after
// the frame-move block, before the strip fills), or at the strip's publish.
// One shot; armed by the case, idle otherwise.
struct WindowPost {
    enum class At : uint8_t { none, clock, publish };
    MotionArbiter* arb = nullptr;
    At at = At::none;
    float lo = 0.0f, hi = 0.0f, rail = 0.0f;
    bool fired = false;
    void fire(At where) {
        if (arb == nullptr || at != where) return;
        at = At::none;
        fired = true;
        arb->setWindow(lo, hi, rail);
    }
};
WindowPost g_post;

// The planner's solve time: its clock reads land this far past the tick's
// now, as the board's do, so a refill's strip starts off the last strip's
// 1 ms grid. Zero (every other case): the strips share one grid.
uint64_t g_solve_us = 0;
// The solve starts at the tick's first clock read and ends before its next, so
// notePlanCost() sees it; false (every other case): both reads land after it.
bool g_solve_charged = false;

uint64_t testNowUs() {
    g_post.fire(WindowPost::At::clock);
    if (g_solve_charged) {
        g_solve_charged = false;
        return g_now_us;
    }
    return g_now_us + g_solve_us;
}
void testLock(bool hold) {
    if (hold) g_post.fire(WindowPost::At::publish);
}

class TestEmitter final : public MotionEmitter {
public:
    int32_t count() const override { return n; }
    void steer(float v_mm_s) override {
        ++steers;
        if (!std::isfinite(v_mm_s)) ++nonfinite_steers;
        const valence::SteerWord w = valence::steerWord(v_mm_s);
        q8 = w.step_q8;
        if (q8 != 0) fwd = w.forward;
    }
    void park() override { q8 = 0; ++parks; }
    void fence(int32_t lo, int32_t hi) override {
        fence_lo = lo;
        fence_hi = hi;
    }
    void renew() override {
        renewed_us = clock_us;
        live = true;
    }
    uint32_t lapses() const override { return lapse_count; }

    // The LP core over dt_s (lp_quad.c): it renders the word it holds while
    // the lease is live and withholds every edge past the fence; kLeaseUs
    // after the last renewal it stores 0 to the word and counts a lapse.
    // Unleased until the first renewal. The core reads the lease once per
    // pass, so its lapse lands within an edge of the instant modeled here.
    void advance(double dt_s) {
        if (frozen) return;
        const int64_t dt_us = std::llround(dt_s * 1e6);
        const int64_t left_us = renewed_us + int64_t(valence::kLeaseUs) - clock_us;
        const bool lapse = live && dt_us > left_us;
        const int64_t run_us = !live ? 0 : lapse ? std::max<int64_t>(left_us, 0) : dt_us;
        clock_us += dt_us;
        render(double(run_us) * 1e-6);
        if (lapse) {
            live = false;
            q8 = 0;
            phase = 0.0;
            ++lapse_count;
        }
    }

    // With on_edge set, calls it after each edge, so a park from inside it
    // stops the render on that edge.
    void render(double dt_s) {
        if (q8 == 0 || !(dt_s > 0.0)) return;
        const double rate = double(valence::kLpClockHz) * 256.0 / double(q8);
        phase += (fwd ? rate : -rate) * dt_s;
        const double whole = std::trunc(phase);
        phase -= whole;
        const int32_t edges = int32_t(whole);
        const int32_t step = edges > 0 ? 1 : -1;
        for (int32_t k = 0; k != edges; k += step) {
            if (step > 0 ? n >= fence_hi : n <= fence_lo) {
                ++fence_hits;
                continue;
            }
            n += step;
            if (!on_edge) continue;
            on_edge();
            if (q8 == 0) {
                phase = 0.0;
                return;
            }
        }
    }

    int32_t  n = 0;
    uint32_t q8 = 0;
    bool     fwd = true;
    double   phase = 0.0;
    int      parks = 0;
    int      steers = 0;
    int      nonfinite_steers = 0;
    bool     frozen = false;   // steered, never rendering, no lease: a dead emitter
    std::function<void()> on_edge;
    int32_t  fence_lo = INT32_MIN;   // open until the arbiter writes it, as the core loads it
    int32_t  fence_hi = INT32_MAX;
    uint32_t fence_hits = 0;
    int64_t  clock_us = 0;           // the core's own time, advanced by advance()
    int64_t  renewed_us = 0;
    bool     live = false;
    uint32_t lapse_count = 0;
};

// Built on the heap (rig()): the arbiter holds a KB-scale engine. A rig is a
// powered, commissioned machine unless a case says otherwise: the switch
// host's push and the hub's first-run record are part of the board's boot,
// not of the arbiter's.
struct Rig {
    TestEmitter emitter;
    MotionArbiter arb{emitter, &testNowUs, &testLock};

    explicit Rig(bool powered = true) {
        arb.begin(g_now_us);
        arb.setMotorPowered(powered);
        arb.setCommissioned(true);
    }

    bool submit(MotionSource src, float target_mm) {
        MotionIntent in;
        in.source = src;
        in.target_mm = target_mm;
        return arb.accept(in, g_now_us);
    }

    // The board's tick order: the emitter renders the previous word, then the
    // arbiter evaluates and steers.
    void run(uint64_t us) {
        for (uint64_t t = 0; t < us; t += 1000) {
            g_now_us += 1000;
            emitter.advance(1e-3);
            arb.evaluate(g_now_us, 1e-3f);
        }
    }

    MotionCensus census() { return arb.snapshot(g_now_us); }
};

std::unique_ptr<Rig> rig() { return std::make_unique<Rig>(); }

// A point move renders as a rest-to-rest quintic at its analytic minimum time
// (RFC-105 (k)), up to 1.875 times a cruise: a case that waits for a jog, or a
// home cycle with its point-move backoffs, to finish waits twice the cruise.
constexpr uint64_t moveUs(uint64_t us) { return 2 * us; }

}  // namespace

TEST_CASE("steerWord parks on NaN and crawl, flags the emitter floor, keeps direction") {
    CHECK(valence::steerWord(std::numeric_limits<float>::quiet_NaN()).step_q8 == 0);
    CHECK(valence::steerWord(0.5f * valence::kParkMmS).step_q8 == 0);
    const valence::SteerWord back = valence::steerWord(-20.0f);
    CHECK(back.step_q8 != 0);
    CHECK_FALSE(back.forward);
    CHECK_FALSE(back.floored);
    const valence::SteerWord fast = valence::steerWord(1.0e5f);
    CHECK(fast.floored);
    CHECK(fast.step_q8 == valence::kMinCyclesPerEdge * 256u);
}

TEST_CASE("unhomed: every source is refused, Manual included (Valence RFC-127, val-6kgp)") {
    auto r = rig();
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Manual, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 100.0f));
    CHECK(r->census().rejected == 3);
    CHECK(r->census().intents == 0);
    r->run(100'000);
    CHECK(r->census().position_mm == doctest::Approx(0.0f));
    // force_home is the bench's way out, and the jog moves from there.
    r->arb.forceHome(400.0f);
    r->run(1000);
    CHECK(r->submit(MotionSource::Manual, 100.0f));
    CHECK(r->census().intents == 1);
}

TEST_CASE("unhomed under override: the jog and the RETURN are refused, override drops (RFC-127)") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    r->arb.override();
    r->run(10'000);
    REQUIRE(r->census().override_mode);
    REQUIRE(r->submit(MotionSource::Manual, 120.0f));
    r->run(3'000'000);
    // A power loss unhomes; under override that leaves nothing to hand over.
    // The latch waits out the loss and drops once power is back.
    r->arb.setMotorPowered(false);
    r->run(10'000);
    CHECK_FALSE(r->census().homed);
    CHECK(r->arb.returnToPause() == valence::ReturnStart::unhomed);
    r->arb.setMotorPowered(true);
    r->run(10'000);
    CHECK(r->arb.returnToPause() == valence::ReturnStart::none);
    CHECK_FALSE(r->submit(MotionSource::Manual, 50.0f));
    CHECK_FALSE(r->census().override_mode);
    CHECK(r->census().paused);
    // A latch posted unhomed (the hub refuses it, so a race) is refused at
    // RETURN and dropped by the planner.
    r->arb.override();
    CHECK(r->arb.returnToPause() == valence::ReturnStart::unhomed);
    CHECK_FALSE(r->submit(MotionSource::Manual, 50.0f));
    r->run(10'000);
    CHECK_FALSE(r->census().override_mode);
}

TEST_CASE("uncommissioned (RFC-079 first run): Stream and Pattern are refused, Manual moves") {
    auto r = rig();
    r->arb.setCommissioned(false);
    r->arb.forceHome(400.0f);
    r->run(1000);
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 100.0f));
    CHECK(r->submit(MotionSource::Manual, 100.0f));
    CHECK(r->census().rejected == 2);
    r->arb.setCommissioned(true);
    // A sample due before the pending jog's knot is behind the newest knot and
    // refused (RFC-105 (c)), so the jog lands first.
    r->run(5'000'000);
    CHECK(r->submit(MotionSource::Stream, 120.0f));
}

TEST_CASE("PAUSE refuses every source, Manual included; resume is the only re-arm") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    r->arb.pause(true);
    CHECK(r->census().paused);
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Manual, 100.0f));
    CHECK(r->census().rejected == 3);
    // A second pause is idempotent and never a second latch.
    r->arb.pause(true);
    CHECK_FALSE(r->submit(MotionSource::Manual, 100.0f));
    r->arb.pause(false);
    CHECK_FALSE(r->census().paused);
    CHECK(r->submit(MotionSource::Stream, 100.0f));
    CHECK(r->submit(MotionSource::Manual, 120.0f));
}

TEST_CASE("PAUSE brakes a moving carriage to rest and holds it") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 300.0f));
    r->run(3'000'000);   // the quintic starts slowly
    const float v0 = r->census().velocity_mm_s;
    REQUIRE(std::fabs(v0) > 10.0f);
    const float p0 = r->census().position_mm;
    r->arb.pause(true);
    r->run(2'000'000);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.busy);
    CHECK(c.velocity_mm_s == doctest::Approx(0.0f));
    // A controlled decel in its own direction, short of the old target.
    CHECK(c.position_mm >= p0);
    CHECK(c.position_mm < 300.0f);
    const int32_t held = r->emitter.n;
    r->run(500'000);
    CHECK(r->emitter.n == held);
}

TEST_CASE("e-stop refuses every source, parks on the calling task, drops homed when it cuts power") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 100.0f));
    r->run(50'000);
    REQUIRE(r->emitter.q8 != 0);

    r->arb.estop(true);
    CHECK(r->emitter.q8 == 0);
    CHECK(r->emitter.parks == 1);
    CHECK_FALSE(r->submit(MotionSource::Manual, 50.0f));
    CHECK_FALSE(r->submit(MotionSource::Stream, 50.0f));
    const int32_t held = r->emitter.n;
    r->run(100'000);
    CHECK(r->emitter.n == held);
    const MotionCensus c = r->census();
    CHECK(c.estop);
    CHECK_FALSE(c.homed);
    CHECK_FALSE(c.busy);

    // Release lands in PAUSE, never in motion (SPEC 11.2).
    r->arb.estop(false);
    const MotionCensus after = r->census();
    CHECK_FALSE(after.estop);
    CHECK(after.paused);
    CHECK_FALSE(after.homed);
    CHECK_FALSE(r->submit(MotionSource::Manual, 50.0f));
    // The sequence: release, PAUSE unhomed, home, resume.
    r->arb.forceHome(500.0f);
    r->run(1000);
    CHECK_FALSE(r->submit(MotionSource::Stream, 50.0f));
    r->arb.pause(false);
    CHECK(r->submit(MotionSource::Stream, 50.0f));
}

TEST_CASE("motor power off: boots refusing every source, the jog under override included") {
    auto r = std::make_unique<Rig>(false);
    r->arb.forceHome(500.0f);
    r->run(1000);
    CHECK_FALSE(r->census().motor_on);
    // Not the bench profile: the gate is shut with the switch, not advisory.
    REQUIRE_FALSE(valence::kBenchNoMotor);
    CHECK_FALSE(r->census().power_gate);
    CHECK_FALSE(r->submit(MotionSource::Manual, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 100.0f));
    r->arb.override();
    CHECK_FALSE(r->submit(MotionSource::Manual, 100.0f));
    CHECK(r->census().rejected == 4);
    r->run(100'000);
    CHECK(r->emitter.n == 0);
    // Power on is not a loss: home survives it, and the operator's jog moves.
    r->arb.setMotorPowered(true);
    CHECK(r->census().motor_on);
    CHECK(r->census().homed);
    CHECK(r->submit(MotionSource::Manual, 100.0f));
}

TEST_CASE("a power loss mid-move parks on the calling task, drops homed, and nothing resumes") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Stream, 200.0f));
    r->run(50'000);
    REQUIRE(r->emitter.q8 != 0);
    const int parks = r->emitter.parks;

    r->arb.setMotorPowered(false);
    CHECK(r->emitter.q8 == 0);
    CHECK(r->emitter.parks == parks + 1);
    const int32_t held = r->emitter.n;
    r->run(200'000);
    CHECK(r->emitter.n == held);
    MotionCensus c = r->census();
    CHECK_FALSE(c.motor_on);
    CHECK_FALSE(c.homed);
    // The abandoned plan is reset on the owning task, so a release can see rest.
    CHECK_FALSE(c.busy);
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));

    // Power back: still parked, still unhomed; the stream needs a home first.
    r->arb.setMotorPowered(true);
    r->run(200'000);
    CHECK(r->emitter.n == held);
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));
    r->arb.forceHome(500.0f);
    r->run(1000);
    CHECK(r->submit(MotionSource::Stream, 100.0f));
}

TEST_CASE("the release sequence on a power-cutting hub: estop, power off, release, power on, home, resume") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    r->arb.estop(true);
    r->arb.setMotorPowered(false);   // the switch host's push after the cut
    r->run(10'000);
    r->arb.estop(false);
    CHECK(r->census().paused);
    // Pre-charging: released, paused, unpowered. Home lands; resume still
    // finds the power gate shut.
    r->arb.forceHome(500.0f);
    r->run(1000);
    r->arb.pause(false);
    CHECK_FALSE(r->submit(MotionSource::Stream, 50.0f));
    r->arb.setMotorPowered(true);
    CHECK(r->census().homed);
    CHECK(r->submit(MotionSource::Stream, 50.0f));
}

TEST_CASE("e-stop on a hub that does not cut power is a halt that keeps home") {
    auto r = rig();
    r->arb.setEstopCutsPower(false);
    r->arb.forceHome(500.0f);
    r->run(1000);
    r->arb.estop(true);
    CHECK(r->census().homed);
    r->arb.estop(false);
    CHECK(r->census().paused);
    CHECK(r->census().homed);
    r->arb.pause(false);
    CHECK(r->submit(MotionSource::Stream, 50.0f));
}

TEST_CASE("window clamp: every source held in the window; the jog under override reaches the rail") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->arb.setWindow(100.0f, 200.0f, 400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Stream, 250.0f));
    CHECK(r->census().demand_mm == doctest::Approx(200.0f));
    // Two samples arriving in one tick are one knot time; the second is refused.
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Stream, 20.0f));
    CHECK(r->census().demand_mm == doctest::Approx(100.0f));
    REQUIRE(r->submit(MotionSource::Manual, 390.0f));
    CHECK(r->census().demand_mm == doctest::Approx(200.0f));
    r->run(moveUs(5'000'000));
    r->arb.override();
    REQUIRE(r->submit(MotionSource::Manual, 390.0f));
    CHECK(r->census().demand_mm == doctest::Approx(390.0f));
    REQUIRE(r->submit(MotionSource::Manual, 450.0f));
    CHECK(r->census().demand_mm == doctest::Approx(400.0f));
    REQUIRE(r->submit(MotionSource::Manual, -5.0f));
    CHECK(r->census().demand_mm == doctest::Approx(0.0f));
}

TEST_CASE("a Manual move during a stream stops it at the input set, then jogs and lands; a census read changes nothing (val-hlj)") {
    // F: a stream at cruise, then the jog. G: two samples a tick apart, then
    // the jog. Each run twice, the census read every tick and never: the
    // emitter must not tell them apart. The plan ran away to 1,074,850 mm
    // (F) and 37,260 mm (G, census read) before.
    struct Run {
        std::vector<int32_t> n;
        float lo = 1e9f, hi = -1e9f, v = 0.0f, v_jog = 0.0f;
        float dv = 0.0f;   // the emitter's largest speed change in one tick, mm/s
        MotionCensus end{};
    };
    auto go = [](bool cruise, bool read) {
        auto r = rig();
        r->arb.forceHome(500.0f);
        r->arb.setWindow(100.0f, 200.0f, 400.0f);
        r->run(1000);
        Run out;
        bool jog = false;
        uint64_t since = 0;
        auto tick = [&](uint64_t us) {
            for (uint64_t t = 0; t < us; t += 1000, since += 1000) {
                r->run(1000);
                out.n.push_back(r->emitter.n);
                const size_t k = out.n.size();
                if (k >= 3) {
                    const float v1 = float(out.n[k - 1] - out.n[k - 2]) * valence::kMmPerStep * 1e3f;
                    const float v0 = float(out.n[k - 2] - out.n[k - 3]) * valence::kMmPerStep * 1e3f;
                    out.dv = std::max(out.dv, std::fabs(v1 - v0));
                }
                if (!read) continue;
                const MotionCensus c = r->census();
                out.lo = std::min(out.lo, c.plan_mm);
                out.hi = std::max(out.hi, c.plan_mm);
                out.v = std::max(out.v, std::fabs(c.velocity_mm_s));
                if (jog && since >= 50'000) out.v_jog = std::max(out.v_jog, std::fabs(c.velocity_mm_s));
            }
        };
        REQUIRE(r->submit(MotionSource::Stream, 250.0f));
        if (cruise) tick(100'000);
        else {
            tick(1000);
            REQUIRE(r->submit(MotionSource::Stream, 20.0f));
        }
        if (read) (void)r->census();
        REQUIRE(r->submit(MotionSource::Manual, 390.0f));
        jog = true;
        since = 0;
        tick(moveUs(5'000'000));
        out.end = r->census();
        return out;
    };
    for (const bool cruise : {true, false}) {
        CAPTURE(cruise);
        const Run quiet = go(cruise, false), read = go(cruise, true);
        MESSAGE("plan ", read.lo, "..", read.hi, " mm, peak ", read.v, " mm/s, jog ", read.v_jog, " mm/s, emitter step ",
                read.dv, " mm/s per tick, backstops ", read.end.backstops);
        CHECK(quiet.n == read.n);
        CHECK(read.lo >= -0.01f);
        CHECK(read.hi <= 200.01f);
        CHECK(read.v <= DEFAULT_MAX_SPEED_MM_S * 1.001f);
        // The brake ends within 50 ms; from there the jog set holds.
        CHECK(read.v_jog <= DEFAULT_JOG_MAX_SPEED_MM_S * 1.001f);
        // The brake runs under the input set's cap: one tick changes the
        // emitter's speed by at most the plan's accel and the kick, never
        // a stop from 1200 mm/s to the jog cap.
        CHECK(read.dv <= 2.0f * DEFAULT_ACCEL_MM_S2 * 1e-3f + 4.0f * valence::kMmPerStep * 1e3f);
        CHECK_FALSE(read.end.busy);
        CHECK(read.end.position_mm == doctest::Approx(200.0f).epsilon(1e-3));
        CHECK(read.end.backstops == 0);
    }
}

TEST_CASE("a Manual point move lands on target through the emitter, at the jog ceiling") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 60.0f));
    float peak = 0.0f;
    for (int i = 0; i < 4000; ++i) {
        r->run(1000);
        const float v = std::fabs(r->census().velocity_mm_s);
        if (v > peak) peak = v;
    }
    const MotionCensus c = r->census();
    CHECK_FALSE(c.busy);
    CHECK(std::fabs(c.position_mm - 60.0f) <= 2.0f * valence::kMmPerStep);
    CHECK(peak <= DEFAULT_JOG_MAX_SPEED_MM_S * 1.01f);
    CHECK(peak >= DEFAULT_JOG_MAX_SPEED_MM_S * 0.9f);
}

TEST_CASE("a frame move is not motion: force_home re-anchors and parks for one tick") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 30.0f));
    r->run(3'000'000);
    const int32_t before = r->emitter.n;
    REQUIRE(r->census().position_mm == doctest::Approx(30.0f).epsilon(0.01));

    r->arb.forceHome(500.0f);
    r->run(1000);
    CHECK(r->emitter.q8 == 0);
    r->run(100'000);
    CHECK(r->emitter.n == before);
    const MotionCensus c = r->census();
    CHECK(c.homed);
    CHECK(c.position_mm == doctest::Approx(0.0f));
    CHECK(c.plan_mm == doctest::Approx(0.0f).epsilon(0.001));
}

TEST_CASE("Pattern source: gated and window-clamped like Stream, never the live stream") {
    auto r = rig();
    CHECK_FALSE(r->submit(MotionSource::Pattern, 100.0f));   // unhomed
    r->arb.forceHome(500.0f);
    r->arb.setWindow(100.0f, 200.0f, 400.0f);
    r->run(1000);
    r->arb.pause(true);
    CHECK_FALSE(r->submit(MotionSource::Pattern, 150.0f));
    r->arb.pause(false);
    // A generator's durationless point renders as its stop (the brake), so
    // the generator moves by strokes: a timed one here.
    REQUIRE(r->arb.accept(MotionIntent{MotionSource::Pattern, 350.0f, 50'000}, g_now_us));
    CHECK(r->census().demand_mm == doctest::Approx(200.0f));
    r->run(5000);
    const MotionCensus c = r->census();
    CHECK(c.busy);
    CHECK_FALSE(c.stream);
    REQUIRE(r->submit(MotionSource::Stream, 150.0f));
    CHECK(r->census().stream);
}

namespace {

PatternSettings runningPattern() {
    PatternSettings s;
    s.frame = {0.0f, DEFAULT_MAX_RAIL_MM, DEFAULT_MAX_SPEED_MM_S, DEFAULT_ACCEL_MM_S2};
    s.running = true;
    s.speed = 40.0f;
    s.depth = 80.0f;
    s.stroke = 60.0f;
    s.sensation = 50.0f;
    return s;
}

// The pattern task's pass, then the motion task's tick: what the board runs,
// one millisecond at a time. Returns true when the generator's intent landed.
bool generatorPass(Rig& r, PatternEngine& gen, MotionIntent* last) {
    const MotionCensus c = r.census();
    PatternInputs in;
    in.homed = c.homed;
    in.estop = c.estop;
    in.paused = c.paused;
    in.stream_active = c.stream;
    in.position_mm = c.position_mm;
    in.velocity_mm_s = c.velocity_mm_s;
    in.vmax_mm_s = c.input_vmax_mm_s;
    in.amax_mm_s2 = c.input_amax_mm_s2;
    in.jmax_mm_s3 = c.input_jmax_mm_s3;
    bool landed = false;
    if (const auto it = gen.tick(g_now_us, in)) {
        landed = r.arb.accept(*it, g_now_us);
        if (landed && last != nullptr) *last = *it;
    }
    r.run(1000);
    return landed;
}

}  // namespace

TEST_CASE("pause brakes a running generator, which parks; resume re-arms it with no new start") {
    auto r = rig();
    r->arb.forceHome(DEFAULT_MAX_RAIL_MM);
    r->run(1000);
    auto gen = std::make_unique<ClassicGenerator>();
    gen->apply(runningPattern());

    // Run until a half-stroke is moving fast: a stop mid-stroke is the case
    // that needs the brake.
    MotionIntent last{};
    int accepted = 0;
    for (int i = 0; i < 3000 && std::fabs(r->census().velocity_mm_s) < 100.0f; ++i)
        accepted += generatorPass(*r, *gen, &last) ? 1 : 0;
    REQUIRE(accepted >= 1);
    REQUIRE(gen->active());
    const float v0 = r->census().velocity_mm_s;
    REQUIRE(std::fabs(v0) >= 100.0f);
    const float p0 = r->census().position_mm;

    // The hub's pause: the latch, then the brake. The generator keeps its
    // settings and parks on the census's paused bit.
    r->arb.pause(true);
    const uint32_t intents = r->census().intents;

    // The preemption window: a half-stroke the pattern task built from the
    // old settings and submits only now.
    CHECK_FALSE(r->arb.accept(last, g_now_us));

    // Never a reversal: the carriage backs off its furthest point by no more
    // than the residual tracking's own settle, which an ordinary 200 mm stroke
    // end measures at 13 steps (0.06 mm) in this rig.
    const int32_t dir = v0 > 0.0f ? 1 : -1;
    int32_t furthest = r->emitter.n;
    int32_t backoff = 0;
    for (int i = 0; i < 2000; ++i) {
        CHECK_FALSE(generatorPass(*r, *gen, nullptr));
        const int32_t n = r->emitter.n * dir;
        if (n > furthest * dir) furthest = r->emitter.n;
        if (furthest * dir - n > backoff) backoff = furthest * dir - n;
    }
    CHECK(backoff <= 20);
    const MotionCensus after = r->census();
    CHECK(after.intents == intents);
    CHECK_FALSE(gen->active());
    CHECK(after.paused);
    CHECK_FALSE(after.busy);
    CHECK(after.velocity_mm_s == doctest::Approx(0.0f));
    // A controlled decel: it stops within braking distance of where it was,
    // in its own direction, never a second stroke.
    const float brake_mm = v0 * v0 / (2.0f * DEFAULT_ACCEL_MM_S2);
    CHECK(std::fabs(after.position_mm - p0) <= brake_mm + 2.0f);

    const int32_t held = r->emitter.n;
    for (int i = 0; i < 2000; ++i) generatorPass(*r, *gen, nullptr);
    CHECK(r->emitter.n == held);

    // resume is what re-arms it; no new start is needed.
    r->arb.pause(false);
    int restarted = 0;
    for (int i = 0; i < 1000; ++i) restarted += generatorPass(*r, *gen, nullptr) ? 1 : 0;
    CHECK(restarted >= 1);
}

TEST_CASE("e-stop takes the rail from both generators: releasing the latch never restarts one") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    REQUIRE(r->arb.acquireRail(MotionSource::Pattern));
    REQUIRE(r->submit(MotionSource::Pattern, 100.0f));
    r->arb.estop(true);
    r->run(1000);
    r->arb.estop(false);
    r->arb.forceHome(500.0f);
    r->arb.pause(false);
    r->run(1000);
    CHECK_FALSE(r->submit(MotionSource::Pattern, 150.0f));
    CHECK_FALSE(r->submit(MotionSource::Advanced, 150.0f));
    CHECK(r->submit(MotionSource::Stream, 150.0f));
    // Either generator's start reopens it, and it holds the rail.
    CHECK(r->arb.acquireRail(MotionSource::Advanced));
    CHECK(r->submit(MotionSource::Advanced, 150.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 150.0f));
}

TEST_CASE("RFC-093: the two generators never share the rail, and nothing hands it over") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    CHECK_FALSE(r->arb.acquireRail(MotionSource::Stream));
    CHECK_FALSE(r->arb.acquireRail(MotionSource::Manual));

    REQUIRE(r->arb.acquireRail(MotionSource::Pattern));
    CHECK(r->arb.acquireRail(MotionSource::Pattern));          // a repeated start is idempotent
    CHECK_FALSE(r->arb.acquireRail(MotionSource::Advanced));   // SOURCE_CONFLICT
    CHECK(r->submit(MotionSource::Pattern, 100.0f));
    CHECK_FALSE(r->submit(MotionSource::Advanced, 120.0f));
    // A release by the generator that does not hold it changes nothing.
    r->arb.releaseRail(MotionSource::Advanced);
    CHECK_FALSE(r->arb.acquireRail(MotionSource::Advanced));

    // The classic stop frees it; its own brake still lands until another
    // generator takes the rail.
    r->arb.releaseRail(MotionSource::Pattern);
    CHECK(r->submit(MotionSource::Pattern, 110.0f));
    REQUIRE(r->arb.acquireRail(MotionSource::Advanced));
    CHECK(r->submit(MotionSource::Advanced, 140.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 100.0f));
    CHECK_FALSE(r->arb.acquireRail(MotionSource::Pattern));

    // PAUSE suspends the advanced generator as it does every source.
    r->arb.pause(true);
    CHECK_FALSE(r->submit(MotionSource::Advanced, 160.0f));
    r->run(2000);
    r->arb.pause(false);
    CHECK(r->submit(MotionSource::Advanced, 160.0f));
}

TEST_CASE("a stream sample under PAUSE is refused and counted; no motion intent clears it, "
          "resume does") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    // A live stream mid-stroke: chase points walking away from home.
    for (int i = 1; i <= 20; ++i) {
        REQUIRE(r->submit(MotionSource::Stream, 100.0f + 10.0f * float(i)));
        r->run(10'000);
    }
    REQUIRE(std::fabs(r->census().velocity_mm_s) > 10.0f);

    r->arb.pause(true);
    const uint32_t rejected = r->census().rejected;
    // The client keeps streaming through the PAUSE: every sample is refused.
    for (int i = 0; i < 50; ++i) {
        CHECK_FALSE(r->submit(MotionSource::Stream, 400.0f));
        r->run(10'000);
    }
    CHECK(r->census().rejected == rejected + 50);
    CHECK_FALSE(r->census().busy);
    const int32_t held = r->emitter.n;
    for (int i = 0; i < 200; ++i) {
        CHECK_FALSE(r->submit(MotionSource::Stream, 400.0f));
        r->run(10'000);
    }
    CHECK(r->emitter.n == held);

    // A motion intent is not a re-arm (SPEC 11.1): only resume clears PAUSE.
    CHECK_FALSE(r->submit(MotionSource::Manual, r->census().position_mm + 5.0f));
    CHECK(r->emitter.n == held);
    r->arb.pause(false);
    CHECK(r->submit(MotionSource::Stream, 300.0f));
    r->run(200'000);
    CHECK(r->emitter.n != held);
}

TEST_CASE("override: PAUSE holds every source but the jog, which reaches outside the window") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->arb.setWindow(100.0f, 200.0f, 400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Stream, 150.0f));
    r->run(2'000'000);
    r->arb.override();
    const MotionCensus c = r->census();
    CHECK(c.paused);
    CHECK(c.override_mode);
    CHECK_FALSE(r->submit(MotionSource::Stream, 180.0f));
    CHECK_FALSE(r->submit(MotionSource::Pattern, 180.0f));
    REQUIRE(r->submit(MotionSource::Manual, 350.0f));
    CHECK(r->census().demand_mm == doctest::Approx(350.0f));
    r->run(moveUs(10'000'000));
    CHECK(r->census().position_mm == doctest::Approx(350.0f).epsilon(0.01));
    // resume clears override with PAUSE; the hub refuses that resume while
    // override holds, so this is the arbiter's half only.
    r->arb.pause(false);
    CHECK_FALSE(r->census().override_mode);
}

TEST_CASE("return: a jog-set move back to the paused position, then override drops and PAUSE holds") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 120.0f));
    r->run(6'000'000);
    REQUIRE(r->census().position_mm == doctest::Approx(120.0f).epsilon(0.01));
    r->arb.pause(true);
    r->run(1000);
    r->arb.override();
    REQUIRE(r->submit(MotionSource::Manual, 40.0f));
    r->run(4'000'000);
    REQUIRE(r->census().position_mm == doctest::Approx(40.0f).epsilon(0.02));

    const uint32_t before = r->census().returns;
    r->arb.returnToPause();
    r->run(2000);
    CHECK(r->census().returning);
    // Jog is refused while the return runs.
    CHECK_FALSE(r->submit(MotionSource::Manual, 10.0f));
    float peak = 0.0f;
    for (int i = 0; i < 6000 && r->census().returning; ++i) {
        r->run(1000);
        peak = std::max(peak, std::fabs(r->census().velocity_mm_s));
    }
    const MotionCensus c = r->census();
    CHECK_FALSE(c.returning);
    CHECK(c.returns == before + 1);
    CHECK_FALSE(c.override_mode);
    CHECK(c.paused);
    CHECK(c.position_mm == doctest::Approx(120.0f).epsilon(0.01));
    CHECK(peak <= DEFAULT_JOG_MAX_SPEED_MM_S * 1.01f);
    // Plain PAUSE again: the jog is refused until resume.
    CHECK_FALSE(r->submit(MotionSource::Manual, 60.0f));
}

TEST_CASE("ESTOP drops override and a running return; release lands in plain PAUSE") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    r->arb.override();
    REQUIRE(r->submit(MotionSource::Manual, 200.0f));
    r->run(500'000);
    r->arb.returnToPause();
    r->run(2000);
    r->arb.estop(true);
    r->run(1000);
    CHECK_FALSE(r->census().override_mode);
    CHECK_FALSE(r->census().returning);
    r->arb.estop(false);
    CHECK(r->census().paused);
    CHECK_FALSE(r->census().override_mode);
    CHECK_FALSE(r->submit(MotionSource::Manual, 50.0f));
}

TEST_CASE("return with the power gate shut: at the paused position it arrives on the spot") {
    // bd val-96m: nothing renders unpowered, so a return that waited for a
    // planner arrival held override forever.
    auto r = std::make_unique<Rig>(false);
    r->arb.forceHome(400.0f);
    r->run(1000);
    r->arb.pause(true);
    r->run(1000);
    r->arb.override();
    r->run(1000);
    const uint32_t before = r->census().returns;
    CHECK(r->arb.returnToPause() == valence::ReturnStart::arrived);
    const MotionCensus c = r->census();
    CHECK(c.returns == before + 1);
    CHECK_FALSE(c.override_mode);
    CHECK_FALSE(c.returning);
    CHECK(c.paused);
    // Nothing left to return from.
    CHECK(r->arb.returnToPause() == valence::ReturnStart::none);
}

TEST_CASE("return after a power loss: refused unhomed, override drops, pause holds (Valence RFC-127)") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 60.0f));
    r->run(4'000'000);
    REQUIRE(r->census().position_mm == doctest::Approx(60.0f).epsilon(0.01));
    r->arb.pause(true);
    r->run(1000);
    r->arb.override();
    REQUIRE(r->submit(MotionSource::Manual, 30.0f));
    r->run(3'000'000);
    REQUIRE(r->census().position_mm == doctest::Approx(30.0f).epsilon(0.02));
    r->arb.setMotorPowered(false);
    const uint32_t before = r->census().returns;
    CHECK(r->arb.returnToPause() == valence::ReturnStart::unhomed);
    r->run(100'000);
    CHECK(r->census().override_mode);   // the loss holds the latch
    r->arb.setMotorPowered(true);
    r->run(100'000);
    const MotionCensus c = r->census();
    CHECK(c.returns == before);
    CHECK_FALSE(c.homed);
    CHECK_FALSE(c.override_mode);
    CHECK_FALSE(c.returning);
    CHECK(c.paused);
}

TEST_CASE("a pause landing with the power gate shut records the parked carriage as the paused position") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 80.0f));
    r->run(4'000'000);
    REQUIRE(r->census().position_mm == doctest::Approx(80.0f).epsilon(0.01));
    r->arb.setMotorPowered(false);
    r->run(1000);
    r->arb.pause(true);
    r->run(1000);
    // A power loss unhomes: override posted now is refused at the RETURN and
    // dropped by the planner once power is back (Valence RFC-127).
    r->arb.override();
    CHECK(r->arb.returnToPause() == valence::ReturnStart::unhomed);
    r->arb.setMotorPowered(true);
    r->run(1000);
    CHECK_FALSE(r->census().override_mode);
    r->arb.setMotorPowered(false);
    r->run(1000);
    // Homed again with the gate still shut, the return target is where the
    // carriage parked, not a stale earlier pause: nothing to travel.
    r->arb.forceHome(400.0f);
    r->run(1000);
    r->arb.override();
    CHECK(r->arb.returnToPause() == valence::ReturnStart::arrived);
    CHECK_FALSE(r->census().override_mode);
}

TEST_CASE("a 32-segment bundle spanning the 1000 ms schedule horizon parks whole (RFC-087)") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    const uint64_t t_base = g_now_us + 20'000;
    for (int i = 0; i < 32; ++i) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = (i % 2 == 0) ? 260.0f : 140.0f;
        in.duration_us = 30'000;
        in.anchor_us = t_base + uint64_t(i) * 30'000;   // the last start 950 ms ahead
        REQUIRE(r->arb.accept(in, g_now_us));
    }
    r->run(1'100'000);
    const MotionCensus c = r->census();
    CHECK(c.intents == 32);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
}

// ---- bd val-668m: the reaction horizon follows the solve and the lead ------------

TEST_CASE("adaptiveReactUs: the clamps (floor, half the lead, the 64 ms cap)") {
    using valence::adaptiveReactUs;
    using valence::kReactCapUs;
    CHECK(adaptiveReactUs(0.0f, 1'000'000.0f, 4000) == 4000);          // nothing solved yet: the floor
    CHECK(adaptiveReactUs(1000.0f, 1'000'000.0f, 4000) == 6000);       // 2 x 1 ms + 4 ms
    CHECK(adaptiveReactUs(20000.0f, 1'000'000.0f, 4000) == 44000);     // 2 x 20 ms + 4 ms
    CHECK(adaptiveReactUs(40000.0f, 1'000'000.0f, 4000) == kReactCapUs);   // never over 64 ms
    CHECK(adaptiveReactUs(40000.0f, 100'000.0f, 4000) == 50000);       // never over half a 100 ms lead
    CHECK(adaptiveReactUs(40000.0f, 2000.0f, 4000) == 4000);           // a jog's lead: the floor wins
    CHECK(adaptiveReactUs(0.0f, 1'000'000.0f, 10000) == 10000);        // the setting raises the floor
    CHECK(adaptiveReactUs(40000.0f, 0.0f, 4000) == 4000);              // no lead measured: the floor
}

TEST_CASE("the horizon a submit chooses: short lead stays at the floor, slow solves grow it, the lead halves it") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    auto stream = [&](uint32_t lead_us, int n) {
        for (int i = 0; i < n; ++i) {
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = (i % 2 == 0) ? 230.0f : 170.0f;
            in.duration_us = 50'000;
            in.anchor_us = g_now_us + lead_us - 50'000;   // due lead_us from now
            REQUIRE(r->arb.accept(in, g_now_us));
            r->run(50'000);
        }
    };
    // Fast solves (the host's), a long lead: the floor plus twice the solve.
    stream(400'000, 6);
    CHECK(r->arb.leadUsAvg() > 300'000u);
    CHECK(r->arb.reactHorizonUs() >= 4000u);
    CHECK(r->arb.reactHorizonUs() < 20000u);
    // Slow solves (20 ms, as dense reversals cost on the P4): the horizon grows.
    for (int i = 0; i < 24; ++i) r->arb.notePlanCost(20000);   // the alpha 1/8 EMA at 19 ms
    stream(400'000, 2);
    CHECK(r->arb.reactHorizonUs() >= 30000u);
    CHECK(r->arb.reactHorizonUs() <= valence::kReactCapUs);
    // The same slow solves on a short lead (the queue drained first: a knot
    // due before the newest pending one is refused): never past half the lead.
    r->run(600'000);
    for (int i = 0; i < 24; ++i) r->arb.notePlanCost(20000);
    stream(60'000, 6);
    CHECK(r->arb.leadUsAvg() < 100'000u);
    CHECK(r->arb.reactHorizonUs() <= r->arb.leadUsAvg() / 2 + 1000u);
    CHECK(r->arb.reactHorizonUs() >= 4000u);
    // A jog: due at once, the floor.
    REQUIRE(r->submit(MotionSource::Manual, 150.0f));
    CHECK(r->arb.reactHorizonUs() == 4000u);
    const MotionCensus c = r->census();
    CHECK(c.rejected == 0);
}

TEST_CASE("flip: targets mirror in, positions and the window mirror out, the engine stays physical") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->arb.setWindow(50.0f, 300.0f, 400.0f);
    r->run(1000);
    r->arb.setFlipped(true);
    // Client 100 mm is physical 300 mm.
    REQUIRE(r->submit(MotionSource::Manual, 100.0f));
    r->run(moveUs(10'000'000));
    const MotionCensus c = r->census();
    CHECK(c.position_mm == doctest::Approx(100.0f).epsilon(0.01));
    CHECK(float(c.steps) * valence::kMmPerStep == doctest::Approx(300.0f).epsilon(0.01));
    CHECK(c.win_min == doctest::Approx(100.0f));
    CHECK(c.win_max == doctest::Approx(350.0f));
    // A client target past the mirrored window clamps to it: client 380 is
    // physical 20, under the physical window's 50, so it lands at client 350.
    REQUIRE(r->submit(MotionSource::Stream, 380.0f));
    CHECK(r->census().demand_mm == doctest::Approx(350.0f));
    // Away from the client's 0 reads positive, though the carriage runs toward physical 0.
    REQUIRE(r->submit(MotionSource::Manual, 150.0f));
    r->run(300'000);
    CHECK(r->census().velocity_mm_s > 0.0f);
    r->run(moveUs(10'000'000));
    r->arb.setFlipped(false);
    CHECK(r->census().position_mm == doctest::Approx(250.0f).epsilon(0.01));

    // Home swaps ends: force_home under the flip asserts the client's 0, the
    // physical far end of the stroke.
    r->arb.setFlipped(true);
    r->arb.forceHome(400.0f);
    r->run(1000);
    CHECK(r->census().position_mm == doctest::Approx(0.0f).epsilon(0.001));
    r->arb.setFlipped(false);
    CHECK(r->census().position_mm == doctest::Approx(400.0f).epsilon(0.001));
}

TEST_CASE("RFC-095: a dwell lands as a hold segment, a live plan at rest on the bound") {
    auto r = rig();
    r->arb.forceHome(DEFAULT_MAX_RAIL_MM);
    r->run(1000);
    REQUIRE(r->arb.acquireRail(MotionSource::Advanced));
    PatternSettings s;
    s.frame = {0.0f, DEFAULT_MAX_RAIL_MM, DEFAULT_MAX_SPEED_MM_S, DEFAULT_ACCEL_MM_S2};
    s.adv_running = true;
    s.ap.master.set(40);
    s.ap.setBase(advpat::DEPTH_MAX, 80);
    s.ap.setBase(advpat::DEPTH_MIN, 20);
    s.ap.setBase(advpat::DWELL_CREST, 100);   // one stroke
    auto gen = std::make_unique<AdvancedGenerator>();
    gen->apply(s);

    MotionIntent prev{}, cur{};
    int landed = 0;
    bool held = false;
    for (int i = 0; i < 20000 && !held; ++i) {
        if (!generatorPass(*r, *gen, &cur)) continue;
        ++landed;
        held = landed > 1 && cur.target_mm == prev.target_mm;
        if (!held) {
            r->run(10'000);   // past the stroke's lead, which is a hold
            const MotionCensus moving = r->census();
            CHECK(moving.busy);
            CHECK_FALSE(moving.plan_hold);
        }
        prev = cur;
    }
    REQUIRE(held);
    REQUIRE(cur.duration_us > 100'000u);

    // Well inside the hold: a timed plan whose start is its end, the carriage
    // still on the bound, nothing moving.
    r->run(cur.duration_us / 2);
    const MotionCensus c = r->census();
    CHECK(c.busy);
    CHECK(c.plan_hold);
    CHECK(double(c.plan_duration_us) == doctest::Approx(double(cur.duration_us)).epsilon(0.001));
    CHECK(c.position_mm == doctest::Approx(cur.target_mm).epsilon(0.001));
    CHECK(std::fabs(c.velocity_mm_s) < 1.0f);
    r->arb.drainAnomalies();
    CHECK(r->census().anom[size_t(kinetic2::AnomalyKind::DwellZeroed)] == 0);
}

// bd val-0ep: a submit in the later half of a piece commits the curve through
// its knot (Engine::commitHorizon); until the knot's time the census reads
// that piece, never the segment after it.
TEST_CASE("val-0ep: a commit through a knot keeps the plan census on the piece in flight") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    auto segment = [&](float mm, uint32_t dur_us, uint64_t start) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = mm;
        in.duration_us = dur_us;
        in.anchor_us = start;
        return r->arb.accept(in, g_now_us);
    };
    const uint64_t t0 = g_now_us + 10'000;
    REQUIRE(segment(300.0f, 400'000, t0));
    REQUIRE(segment(100.0f, 400'000, t0 + 400'000));
    r->run(310'000);
    const MotionCensus before = r->census();
    REQUIRE(before.target_mm == doctest::Approx(300.0f).epsilon(1e-3));
    REQUIRE(before.plan_elapsed_us > 250'000u);

    REQUIRE(segment(200.0f, 400'000, t0 + 800'000));
    r->run(1000);
    const MotionCensus c = r->census();
    CHECK(c.target_mm == doctest::Approx(300.0f).epsilon(1e-3));
    CHECK(c.plan_start == doctest::Approx(before.plan_start));
    CHECK(double(c.plan_duration_us) == doctest::Approx(double(before.plan_duration_us)).epsilon(1e-3));
    CHECK(double(c.plan_elapsed_us) == doctest::Approx(double(before.plan_elapsed_us) + 1000.0).epsilon(1e-3));

    // Past the knot the next segment reads from it.
    r->run(t0 + 401'000 - g_now_us);
    const MotionCensus n = r->census();
    CHECK(n.target_mm == doctest::Approx(100.0f).epsilon(1e-3));
    CHECK(n.plan_start == doctest::Approx(c.plan_end));
    CHECK(n.plan_elapsed_us < 5'000u);
}

// bd val-y3da: on the board a flash write stops both motion tasks for ~18 ms
// (the cache is off) while the LP core runs on. The census's flash rule holds
// every write until rest; these cases model the write as that stall.
namespace {

using valence::ArbMode;
using valence::FlashRule;
using valence::kArbFlash;
using valence::motionFlashOk;

constexpr uint64_t kFlashWriteUs = 18'000;

MotionCensus flashCensus(Rig& r) {
    MotionCensus c = r.census();
    c.step_q8 = r.emitter.q8;   // the host's field (ValenceMotion.cpp refreshSnapshot())
    return c;
}

// The write as the board takes it: the LP core renders on, the planner and
// the steer run again only after it.
void flashWrite(Rig& r) {
    g_now_us += kFlashWriteUs;
    r.emitter.advance(double(kFlashWriteUs) * 1e-6);
    r.arb.evaluate(g_now_us, float(kFlashWriteUs) * 1e-6f);
}

// A 300 mm stream move from a homed 0, starting 20 ms from now.
std::unique_ptr<Rig> flashStreamRig() {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = 300.0f;
    in.duration_us = 600'000;
    in.anchor_us = g_now_us + 20'000;
    REQUIRE(r->arb.accept(in, g_now_us));
    return r;
}

}  // namespace

TEST_CASE("val-y3da: a write due mid-stream waits for rest, and the stream never lapses the lease") {
    auto r = flashStreamRig();
    r->run(120'000);
    REQUIRE(std::fabs(r->census().velocity_mm_s) > 100.0f);
    // A config-set's persist falls due here, mid-stroke.
    bool written = false;
    uint32_t lapsesMoving = 0;
    for (int i = 0; i < 3000 && !written; ++i) {
        const MotionCensus c = flashCensus(*r);
        if (motionFlashOk(c)) {
            CHECK(c.step_q8 == 0u);
            CHECK(std::fabs(c.velocity_mm_s) < 1e-3f);
            CHECK(r->arb.positionMm() == doctest::Approx(300.0f).epsilon(1e-4));
            lapsesMoving = r->emitter.lapse_count;
            const float at = r->arb.positionMm();
            flashWrite(*r);
            CHECK(r->arb.positionMm() == at);   // the stall moved nothing
            written = true;
        } else {
            r->run(1000);
        }
    }
    REQUIRE(written);
    CHECK(lapsesMoving == 0u);
    const MotionCensus end = r->census();
    CHECK(end.stalls == 1u);   // the write's own, at rest
    CHECK(end.hard_stops == 0u);
}

TEST_CASE("val-y3da: the same write mid-stroke, ungated, lapses the lease under a moving carriage") {
    auto r = flashStreamRig();
    r->run(120'000);
    REQUIRE(std::fabs(r->census().velocity_mm_s) > 100.0f);
    CHECK_FALSE(motionFlashOk(flashCensus(*r)));
    flashWrite(*r);
    CHECK(r->emitter.lapse_count == 1u);   // the LP core parked the carriage at speed
}

TEST_CASE("val-y3da: the flash rule follows the mode: a brake holds, ESTOP and power off open, a cycle holds") {
    {
        auto r = flashStreamRig();
        r->run(120'000);
        r->arb.pause(true);
        r->run(1000);
        MotionCensus c = flashCensus(*r);
        CHECK(c.flash == FlashRule::rest);
        CHECK_FALSE(motionFlashOk(c));   // braking to rest
        r->run(2'000'000);
        c = flashCensus(*r);
        CHECK(c.arb_mode == uint8_t(ArbMode::Paused));
        CHECK(motionFlashOk(c));
    }
    {
        auto r = flashStreamRig();
        r->run(120'000);
        r->arb.estop(true);
        r->run(1000);
        const MotionCensus c = flashCensus(*r);
        CHECK(c.flash == FlashRule::open);
        CHECK(motionFlashOk(c));
    }
    {
        Rig r(false);
        r.run(1000);
        CHECK(flashCensus(r).flash == FlashRule::open);
    }
    for (ArbMode m : {ArbMode::Returning, ArbMode::HomeQueued, ArbMode::HomeApproach, ArbMode::HomeClear,
                      ArbMode::HomeTouch, ArbMode::HomeFinish})
        CHECK(kArbFlash[size_t(m)] == FlashRule::hold);
}

// Homed at 0 mm, the window 0..300 mm, under the factory tuning. Inside it: a
// segment from outside enters by a glide (bd val-xvq0), never planned whole.
std::unique_ptr<Rig> rigAtOrigin() {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->arb.setWindow(0.0f, 300.0f, 400.0f);
    r->run(1000);
    return r;
}

bool tightSegment(Rig& r, uint32_t duration_us) {
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = 280.0f;
    in.duration_us = duration_us;
    in.has_end_vel = true;
    in.end_vel_mm_s = 0.0f;
    return r.arb.accept(in, g_now_us);
}

// ---- Kinetic² (bd val-klo) ------------------------------------------------------
// The knot boundary: what an intent becomes, and what the census reads back.

TEST_CASE("Kinetic² RFC-100: plan_flags from the solver, 0 with nothing in flight") {
    namespace pf = valence::plan_flags;
    auto r = rigAtOrigin();
    // A segment the ceilings meet: nothing spent.
    MotionIntent easy;
    easy.source = MotionSource::Stream;
    easy.target_mm = 120.0f;
    easy.duration_us = 2'000'000;
    REQUIRE(r->arb.accept(easy, g_now_us));
    r->run(1000);
    CHECK(r->census().busy);
    CHECK(r->census().plan_flags == 0);
    r->run(3'000'000);
    REQUIRE_FALSE(r->census().busy);
    CHECK(r->census().plan_flags == 0);

    // The handle renderer never gives a segment time: a deadline the
    // ceilings cannot meet is trimmed (shaped), and stretched is never set.
    auto tight = rigAtOrigin();
    REQUIRE(tightSegment(*tight, 40'000));
    tight->run(1000);
    CHECK((tight->census().plan_flags & pf::shaped) != 0);
    CHECK((tight->census().plan_flags & pf::stretched) == 0);
    tight->run(10'000'000);
    CHECK(tight->census().plan_flags == 0);
    tight->arb.drainAnomalies();
    CHECK(tight->census().anom[size_t(kinetic2::AnomalyKind::KnotTrimmed)] >= 1);

    // The window clamp moved the target: clamped, while that plan is the last.
    auto clamp = rigAtOrigin();
    MotionIntent past;
    past.source = MotionSource::Stream;
    past.target_mm = 350.0f;
    past.duration_us = 5'000'000;
    REQUIRE(clamp->arb.accept(past, g_now_us));
    clamp->run(1000);
    CHECK((clamp->census().plan_flags & pf::clamped) != 0);
}

TEST_CASE("Kinetic² samples: one behind at the grant's latency, a stream that stops rests on the newest, a backwards one refused as kind 5") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    // Off the rail end first: a curve at rest on the wall has no room to round.
    REQUIRE(r->submit(MotionSource::Manual, 100.0f));
    r->run(moveUs(5'000'000));
    REQUIRE_FALSE(r->census().busy);
    // A slow ramp of samples, 20 ms apart, then the sender stops: 5 mm/s, so
    // the stop inside one interval stays under the factory jerk ceiling.
    float target = 100.0f;
    for (int i = 0; i < 40; ++i) {
        target += 0.1f;
        REQUIRE(r->submit(MotionSource::Stream, target));
        r->run(1000);
        CHECK(r->census().mode == 2);   // chase: a sample's knot
        r->run(19'000);
    }
    // The chase (Kinetic kin-j6g): a run of samples renders as the fastest
    // legal move to rest on the newest held sample, re-planned per sample.
    // The sender stops: the plan rests on the last sample, never past it,
    // with no brake and no spend to report.
    const float last = target;
    float peak = 0.0f;
    for (int i = 0; i < 2000; ++i) {
        r->run(1000);
        peak = std::max(peak, r->census().plan_mm);
    }
    CHECK(peak <= last + 0.01f);
    CHECK_FALSE(r->census().busy);
    CHECK(r->census().plan_mm == doctest::Approx(last).epsilon(0.0001));
    r->arb.drainAnomalies();
    CHECK(r->census().anomalies == 0);

    // Two samples in one tick share a knot time: the second goes backwards.
    REQUIRE(r->submit(MotionSource::Stream, 10.0f));
    CHECK_FALSE(r->submit(MotionSource::Stream, 12.0f));
    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    CHECK(c.anom[size_t(kinetic2::AnomalyKind::KnotRefused)] == 1);
    CHECK(c.failures == 1);
    CHECK(c.rejected == 1);
}

TEST_CASE("Kinetic² starved segment stream: the engine brakes a last knot still moving from its own time, as settle") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = 100.0f;
    in.duration_us = 1'000'000;
    in.has_end_vel = true;
    in.end_vel_mm_s = 60.0f;   // and then nothing
    REQUIRE(r->arb.accept(in, g_now_us));
    float v_prev = 0.0f, dv_max = 0.0f;
    bool settled = false;
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        const MotionCensus c = r->census();
        dv_max = std::max(dv_max, std::fabs(c.velocity_mm_s - v_prev));
        v_prev = c.velocity_mm_s;
        settled = settled || c.mode == 3;
    }
    CHECK(settled);
    // No velocity step: one tick at the input decel is the largest change.
    CHECK(dv_max <= DEFAULT_ACCEL_MM_S2 * 1e-3f * 1.01f);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.busy);
    CHECK(c.position_mm > 100.0f);   // the stop runs on past the knot, at rest
    // The speed at the brake leaves in mm/s, the knot's own 60 (0x4100 v_end).
    MotionAnomaly a;
    bool seen = false;
    while (r->arb.popAnomaly(a))
        if (a.kind == uint8_t(kinetic2::AnomalyKind::SettleEngaged)) {
            seen = true;
            CHECK(a.detail == doctest::Approx(60.0f).epsilon(0.05));
        }
    CHECK(seen);
    CHECK(r->census().anom[size_t(kinetic2::AnomalyKind::SettleEngaged)] == 1);
}

// RFC-105 (dd): the brake from a starved knot is the engine's guess that
// nothing follows, so a sample arriving during it re-plans from the braking
// state. An explicit brake would refuse it: its knot is due before the
// brake's end. Here the stream resumes on the line it was moving along.
TEST_CASE("Kinetic² starvation: a sample arriving during the engine's brake re-plans from it, never refused") {
    auto r = rig();
    r->arb.setInputLimits(DEFAULT_MAX_SPEED_MM_S, 100.0f, DEFAULT_INPUT_MAX_JERK_MM_S3);   // a brake of about 0.6 s
    r->arb.forceHome(400.0f);
    r->run(1000);
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = 100.0f;
    in.duration_us = 2'000'000;
    in.has_end_vel = true;
    in.end_vel_mm_s = 60.0f;   // and then a gap
    REQUIRE(r->arb.accept(in, g_now_us));
    for (int i = 0; i < 4000 && r->census().mode != 3; ++i) r->run(1000);
    REQUIRE(r->census().mode == 3);
    r->run(20'000);
    MotionCensus c = r->census();
    REQUIRE(c.mode == 3);
    const float p0 = c.plan_mm, v0 = c.velocity_mm_s;
    REQUIRE(v0 > 40.0f);
    const uint64_t t0 = g_now_us;
    const float latency_s = float(valence::sampleLatencyUs(valence::motionDefaultTuning())) * 1e-6f;
    float prev_p = p0, prev_v = v0, jump = 0.0f;
    for (int k = 0; k < 10; ++k) {
        MotionIntent s;
        s.source = MotionSource::Stream;
        s.target_mm = p0 + v0 * (float(g_now_us - t0) * 1e-6f + latency_s);
        CAPTURE(k);
        REQUIRE(r->arb.accept(s, g_now_us));
        for (int t = 0; t < 17; ++t) {
            r->run(1000);
            c = r->census();
            jump = std::max(jump, std::fabs(c.plan_mm - prev_p) - std::max(std::fabs(c.velocity_mm_s), std::fabs(prev_v)) * 1e-3f);
            prev_p = c.plan_mm;
            prev_v = c.velocity_mm_s;
            if (k == 0 && t == 0) CHECK(c.mode == 2);   // toward the sample's knot: the brake no longer renders
        }
    }
    r->run(3'000'000);
    CHECK(jump <= 0.01f);
    r->arb.drainAnomalies();
    c = r->census();
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    CHECK(c.anom[size_t(kinetic2::AnomalyKind::KnotRefused)] == 0);
    CHECK_FALSE(c.busy);
}

// RFC-105 (bb): a knot arriving while the carriage moves keeps the curve
// under it through the reaction horizon and re-plans from there. Measured
// through the arbiter every tick: a submit does not move the plan at that
// instant, and from one tick to the next the plan moves no further than its
// velocity carries in one tick. Liveness is asserted too, so a case whose
// knots were all refused or dropped cannot pass by standing still.
TEST_CASE("Kinetic² continuity: a segment or a sample arriving mid-piece never moves the plan under the carriage") {
    constexpr float kTolMm = 0.01f;
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 200.0f));
    r->run(moveUs(5'000'000));
    REQUIRE_FALSE(r->census().busy);

    float jump_at_submit = 0.0f, jump_per_tick = 0.0f, travel = 0.0f;
    MotionCensus prev = r->census();
    auto submit = [&](const MotionIntent& in) {
        const float before = r->census().plan_mm;
        const bool ok = r->arb.accept(in, g_now_us);
        jump_at_submit = std::max(jump_at_submit, std::fabs(r->census().plan_mm - before));
        return ok;
    };
    auto tick = [&] {
        r->run(1000);
        const MotionCensus c = r->census();
        const float carried = std::max(std::fabs(c.velocity_mm_s), std::fabs(prev.velocity_mm_s)) * 1e-3f;
        jump_per_tick = std::max(jump_per_tick, std::fabs(c.plan_mm - prev.plan_mm) - carried);
        travel += std::fabs(c.plan_mm - prev.plan_mm);
        prev = c;
    };

    SUBCASE("250 ms segments, each arriving 120 ms before its start") {
        uint64_t start = g_now_us + 120'000;
        for (int i = 0; i < 12; ++i) {
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = 200.0f + 120.0f * std::sin(0.8f * float(i + 1));
            in.duration_us = 250'000;
            in.anchor_us = start;
            REQUIRE(submit(in));
            for (int t = 0; t < 250; ++t) tick();
            start += 250'000;
        }
        for (int t = 0; t < 500; ++t) tick();
    }
    SUBCASE("a 60 Hz sample scrub: a 150 mm/s ramp, a hold, a 1.5 Hz sweep of 60 mm") {
        for (int i = 0; i < 240; ++i) {
            const float p = i < 40   ? 200.0f + 2.5f * float(i + 1)
                            : i < 60 ? 300.0f
                                     : 300.0f + 60.0f * std::sin(9.424778f * float(i - 60) / 60.0f);
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = p;
            (void)submit(in);   // a refusal is counted by the census and checked below
            for (int t = 0; t < (i % 3 == 2 ? 16 : 17); ++t) tick();
        }
        for (int t = 0; t < 500; ++t) tick();
    }
    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    MESSAGE("at submit ", jump_at_submit, " mm, per tick beyond the velocity ", jump_per_tick, " mm, travel ", travel, " mm");
    CHECK(jump_at_submit <= kTolMm);
    CHECK(jump_per_tick <= kTolMm);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    CHECK(travel > 500.0f);
}

TEST_CASE("Kinetic² segments: a start past the newest knot holds until it, so the move begins at its start") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = 50.0f;
    in.duration_us = 500'000;
    in.anchor_us = g_now_us + 300'000;
    REQUIRE(r->arb.accept(in, g_now_us));
    r->run(290'000);
    CHECK(r->census().busy);
    CHECK(r->census().plan_hold);   // a live plan, at rest
    CHECK(std::fabs(r->census().velocity_mm_s) < 1e-3f);
    r->run(260'000);
    CHECK(r->census().velocity_mm_s > 1.0f);
    r->run(500'000);
    CHECK(r->census().plan_mm == doctest::Approx(50.0f).epsilon(1e-4));
}

// RFC-087 (bd val-dz9): a bundle replaces every segment queued at or after its
// first start; the segment in flight runs to that start and hands off there.
TEST_CASE("Kinetic² RFC-087 supersede: a bundle 40 ms out replaces the queue from its start, continuous, nothing refused") {
    constexpr float kTolMm = 0.01f;
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);

    float jump_at_submit = 0.0f, jump_per_tick = 0.0f;
    MotionCensus prev = r->census();
    auto segment = [&](float mm, uint32_t dur_us, uint64_t start, bool first) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = mm;
        in.duration_us = dur_us;
        in.anchor_us = start;
        in.supersede = first;   // what onStreamBundle sets on a bundle's first segment
        const float before = r->census().plan_mm;
        const bool ok = r->arb.accept(in, g_now_us);
        jump_at_submit = std::max(jump_at_submit, std::fabs(r->census().plan_mm - before));
        return ok;
    };
    auto tick = [&] {
        r->run(1000);
        const MotionCensus c = r->census();
        const float carried = std::max(std::fabs(c.velocity_mm_s), std::fabs(prev.velocity_mm_s)) * 1e-3f;
        jump_per_tick = std::max(jump_per_tick, std::fabs(c.plan_mm - prev.plan_mm) - carried);
        prev = c;
    };

    // The first bundle: 250 ms of 25 ms segments climbing 0 -> 50 mm.
    const uint64_t t0 = g_now_us + 10'000;
    for (int i = 0; i < 10; ++i) REQUIRE(segment(5.0f * float(i + 1), 25'000, t0 + uint64_t(i) * 25'000, i == 0));
    for (int t = 0; t < 100; ++t) tick();
    // The seek: a bundle starting 40 ms out, back down to 20 mm and holding.
    const uint64_t t_base = g_now_us + 40'000;
    REQUIRE(segment(20.0f, 150'000, t_base, true));
    REQUIRE(segment(20.0f, 50'000, t_base + 150'000, false));
    while (g_now_us + 1000 < t_base) tick();
    const float at_base_mm = prev.plan_mm;
    const float at_base_v = prev.velocity_mm_s;
    tick();
    for (int t = 0; t < 99; ++t) tick();
    const float mid_mm = prev.plan_mm;   // t_base + 100 ms: the queued climb would be near 48 mm
    for (int t = 0; t < 400; ++t) tick();

    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    MESSAGE("hand-off at ", at_base_mm, " mm moving ", at_base_v, " mm/s, 100 ms later ", mid_mm, " mm, end ", c.plan_mm,
            " mm; at submit ", jump_at_submit, " mm, per tick beyond the velocity ", jump_per_tick, " mm");
    CHECK(at_base_v > 50.0f);   // the climb in flight ran to the hand-off
    CHECK(at_base_mm > 20.0f);
    CHECK(mid_mm < 35.0f);      // the new bundle, not the queue, from t_base
    CHECK(c.plan_mm == doctest::Approx(20.0f).epsilon(1e-3));
    CHECK_FALSE(c.busy);
    CHECK(jump_at_submit <= kTolMm);
    CHECK(jump_per_tick <= kTolMm);
    CHECK(c.intents == 12);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    CHECK(c.anom[size_t(kinetic2::AnomalyKind::KnotRefused)] == 0);
}

// ---- homing (bd val-dbo, val-zsr, val-cp5) -----------------------------------

namespace {

using valence::HomeSense;
using valence::HomeStart;
using valence::kHomeSafetyMarginMm;
using valence::kHomeSearchMarginMm;
using valence::kMmPerStep;

// Hard stops in the emitter's boot frame, each HIGH at or past it on its side
// of 0: the home stop and, when given, the far stop. `forced` overrides the
// pre-cycle probe; `sticky` holds the line HIGH once it has risen. Wired by
// isr(), every rising edge calls the arbiter's interrupt entry from inside
// the emitter's render, between two edges, as the board's GPIO interrupt does.
class FakeSense final : public HomeSense {
public:
    FakeSense(const TestEmitter& e, float stop, std::optional<float> far_stop = std::nullopt)
        : emitter(e), stop_mm(stop), far_mm(far_stop) {}
    bool present() const override { return true; }
    Probe probe() override {
        if (forced) return *forced;
        return level() ? Probe::high : Probe::low;
    }
    bool high() override {
        const bool h = level();
        risen = risen || h;
        return h || (sticky && risen);
    }
    const char* lost() override { return gone; }
    static bool past(float p, float stop) { return stop < 0.0f ? p <= stop : p >= stop; }
    bool level() const {
        const float p = bootMm();
        return past(p, stop_mm) || (far_mm && past(p, *far_mm));
    }
    float bootMm() const { return float(emitter.n) * kMmPerStep; }

    // The emitter's per-edge hook: the board's rising-edge interrupt.
    void edge() {
        const bool now = level();
        if (now && !was) {
            rises.push_back(emitter.n);
            if (arb != nullptr) {
                arb->homeSenseRose();
                if (emitter.q8 == 0) ++isr_parks;
            }
        }
        was = now;
    }

    const TestEmitter& emitter;
    float stop_mm;
    std::optional<float> far_mm;
    std::optional<Probe> forced;
    const char* gone = nullptr;
    bool sticky = false;
    bool risen = false;
    MotionArbiter* arb = nullptr;
    bool was = false;
    std::vector<int32_t> rises;   // the emitter count at each rising edge
    int isr_parks = 0;            // rises the interrupt entry parked on the spot
};

// Edge-level render with the sense's rising edges hooked. `interrupt` false
// keeps the per-edge watch but never calls the arbiter: the tick-side park.
void isr(Rig& r, FakeSense& s, bool interrupt = true) {
    s.arb = interrupt ? &r.arb : nullptr;
    s.was = s.level();
    r.emitter.on_edge = [&s] { s.edge(); };
}

// Runs `us` in 1 ms ticks and records the commanded speed the carriage met the
// stop at, one per rising edge of the stop line (approach or re-touch): the
// speed of the tick before, because the stall parks within the tick it rises.
std::vector<float> contactSpeeds(Rig& r, const FakeSense& s, uint64_t us) {
    std::vector<float> v;
    bool was = s.level();
    float speed = 0.0f;
    for (uint64_t t = 0; t < us; t += 1000) {
        r.run(1000);
        const bool now = s.level();
        if (now && !was) v.push_back(speed);
        was = now;
        speed = std::fabs(r.census().velocity_mm_s);
    }
    return v;
}

// Each datum lies within a tick of re-touch travel and the one-step latency
// correction of its stop: this sense has no latency of its own.
const float kDatumTol = valence::homeTouchMmS(DEFAULT_HOME_SPEED_MM_S) * 0.001f + kMmPerStep;

}  // namespace

// The operator's rulings 2026-10-06: the frame is the usable rail, 0.0 mm a
// safety margin off the home stop's datum, the rail ending one short of the
// far stop's; a 200 mm stop-to-stop rail is a 190 mm usable one.
TEST_CASE("home: two legs, 0.0 mm a safety margin off the home datum, the rail the usable length; it ends at the rail") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    CHECK(r->arb.home() == HomeStart::started);   // one cycle; a repeat changes nothing
    r->run(1000);
    CHECK(r->census().homing);
    CHECK_FALSE(r->census().homed);
    CHECK_FALSE(r->submit(MotionSource::Manual, 100.0f));   // the cycle owns the rail
    r->run(20'000'000);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.homing);
    CHECK(c.homed);
    CHECK(c.homes == 1);
    CHECK(c.home_fails == 0);
    CHECK(std::fabs(c.home_rail_mm - (200.0f - 2.0f * kHomeSafetyMarginMm)) <= 2.0f * kDatumTol);
    CHECK(c.rail_mm == c.home_rail_mm);
    CHECK(r->arb.rail() == c.home_rail_mm);
    // The final backoff lands on the rail's far end, the count, not a plan.
    CHECK(std::fabs(c.position_mm - c.home_rail_mm) <= kMmPerStep);
    CHECK(std::fabs(c.plan_mm - c.position_mm) <= kMmPerStep);   // the planner was reset at the count
    const float zeroBoot = s.bootMm() - c.position_mm;
    CHECK(std::fabs(zeroBoot - (-30.0f + kHomeSafetyMarginMm)) <= kDatumTol);
    CHECK_FALSE(s.level());   // backed off the far stop
    CHECK(r->submit(MotionSource::Stream, 50.0f));   // homed: the input set moves
}

TEST_CASE("home: the window clamp never admits a point inside either safety margin") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    r->run(20'000'000);
    const float rail = r->census().rail_mm;
    REQUIRE(r->census().homed);
    r->arb.setWindow(0.0f, rail, rail);   // the hub's adoption
    r->run(2000);
    REQUIRE(r->submit(MotionSource::Manual, -kHomeSafetyMarginMm + 1.0f));
    r->run(moveUs(6'000'000));
    CHECK(std::fabs(r->census().position_mm) <= kMmPerStep);
    CHECK(std::fabs(s.bootMm() - (-30.0f + kHomeSafetyMarginMm)) <= kDatumTol + kMmPerStep);
    r->arb.override();   // the jog under override reaches the whole rail, and no further
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, rail + kHomeSafetyMarginMm - 1.0f));
    r->run(moveUs(6'000'000));
    CHECK(std::fabs(r->census().position_mm - rail) <= kMmPerStep);
    CHECK_FALSE(s.level());
}

TEST_CASE("home: the approach ramps from rest at kHomeAccelMmS2, then holds home_speed, and no planner") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    const uint32_t plans = r->census().plans;
    // The stock OSSM firmware's 1000 mm/s^2: no velocity step for the stall
    // sense to read as a stall.
    const int rampTicks = int(std::ceil(DEFAULT_HOME_SPEED_MM_S / valence::kHomeAccelMmS2 * 1000.0f)) + 2;
    float was = 0.0f;
    for (int i = 0; i < rampTicks; ++i) {
        r->run(1000);
        const float v = -r->census().velocity_mm_s;
        CAPTURE(i);
        REQUIRE(v >= was);
        REQUIRE(v - was <= valence::kHomeAccelMmS2 * 1e-3f + 1e-3f);
        was = v;
    }
    CHECK_FALSE(r->emitter.fwd);
    CHECK(r->census().velocity_mm_s == doctest::Approx(-DEFAULT_HOME_SPEED_MM_S));
    // Constant: the same word every tick until contact, whatever the jog accel.
    r->arb.setJogLimits(DEFAULT_JOG_MAX_SPEED_MM_S, 1.0f);
    for (int i = 0; i < 500; ++i) {
        r->run(1000);
        REQUIRE(r->emitter.q8 == valence::steerWord(-DEFAULT_HOME_SPEED_MM_S).step_q8);
    }
    // The ramp costs half its time at the home speed.
    const float t_s = float(rampTicks + 500) * 1e-3f;
    const float rampS = DEFAULT_HOME_SPEED_MM_S / valence::kHomeAccelMmS2;
    CHECK(s.bootMm() == doctest::Approx(-DEFAULT_HOME_SPEED_MM_S * (t_s - 0.5f * rampS)).epsilon(0.005));
    CHECK(std::fabs(r->census().plan_mm - r->census().position_mm) < 1e-6f);   // the census plan is the count
    r->run(20'000'000);
    CHECK(r->census().homed);
    CHECK(r->census().plans == plans);   // no knot was ever planned
}

// bd val-tib: the operator saw the zero off the stall and moving between homes.
// Every cycle, wherever it starts and after the hub's max_rail write-through,
// puts 0.0 mm on the same emitter count, measures the same rail, and ends with
// the count on the rail's far end.
TEST_CASE("home: consecutive cycles land the same datums and end on the rail's far end") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    // The window the hub adopts the rail into is the one configured before
    // the cycle: a relabel, never an edit past the carriage (a glide).
    r->arb.setWindow(0.0f, 150.0f, DEFAULT_MAX_RAIL_MM);
    r->run(1000);
    std::optional<float> zero0, rail0;
    for (int i = 0; i < 3; ++i) {
        CAPTURE(i);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(20'000'000);
        const MotionCensus c = r->census();
        REQUIRE(c.homed);
        REQUIRE(c.homes == uint32_t(i + 1));
        CHECK(std::fabs(c.position_mm - c.home_rail_mm) <= kMmPerStep);
        const float zeroBoot = s.bootMm() - c.position_mm;
        CHECK(std::fabs(zeroBoot - (-30.0f + kHomeSafetyMarginMm)) <= kDatumTol);
        if (!zero0) zero0 = zeroBoot;
        if (!rail0) rail0 = c.home_rail_mm;
        CHECK(std::fabs(zeroBoot - *zero0) <= 2.0f * kMmPerStep);
        CHECK(std::fabs(c.home_rail_mm - *rail0) <= 2.0f * kMmPerStep);
        // The hub's adoption (ValenceDevice::adoptMeasuredRail), then a move
        // so the next cycle starts somewhere else.
        r->arb.setWindow(0.0f, 150.0f, c.home_rail_mm);
        r->run(2000);
        CHECK(r->census().position_mm == doctest::Approx(c.position_mm));   // a relabel is not motion
        REQUIRE(r->submit(MotionSource::Manual, 40.0f * float(i + 1)));
        r->run(8'000'000);
        CHECK(std::fabs(r->census().position_mm - 40.0f * float(i + 1)) <= kMmPerStep);
        CHECK(std::fabs(s.bootMm() - (*zero0 + 40.0f * float(i + 1))) <= 3.0f * kMmPerStep);
    }
}

// The bench failure (bd val-tib): the far leg ran its whole search without a
// stall. Positions stay measured from the home datum and the rail at max_rail.
TEST_CASE("home: a far-leg failure leaves positions measured from the home datum and the rail at max_rail") {
    auto r = rig();
    r->arb.setWindow(0.0f, 100.0f, 100.0f);
    r->run(1000);
    FakeSense s{r->emitter, -30.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    for (int i = 0; i < 2; ++i) {
        CAPTURE(i);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(120'000'000);
        const MotionCensus c = r->census();
        REQUIRE(c.home_fails == uint32_t(i + 1));
        REQUIRE(c.home_fail_leg == 1);
        CHECK_FALSE(c.homed);
        CHECK(c.rail_mm == 100.0f);
        // The far search ran out, so it unloaded back to where its sense
        // armed: just off the home stop's datum, which reads minus a margin.
        CHECK(std::fabs(c.position_mm - (-kHomeSafetyMarginMm)) <= kDatumTol + 0.05f);
        CHECK(std::fabs((s.bootMm() - c.position_mm) - (-30.0f + kHomeSafetyMarginMm)) <= kDatumTol);
    }
}

TEST_CASE("home: approach at home_speed held to the jog speed, re-touch at a quarter of it, floored") {
    CHECK(valence::homeTouchMmS(40.0f) == 10.0f);
    CHECK(valence::homeTouchMmS(100.0f) == 25.0f);
    CHECK(valence::homeTouchMmS(20.0f) == valence::kHomeTouchFloorMmS);
    CHECK(valence::homeTouchMmS(6.0f) == 6.0f);   // never above the approach

    SUBCASE("factory") {
        auto r = rig();
        FakeSense s{r->emitter, -30.0f, 170.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        const std::vector<float> v = contactSpeeds(*r, s, 20'000'000);
        REQUIRE(v.size() == 4);   // home approach, home re-touch, far approach, far re-touch
        CHECK(v[0] == doctest::Approx(DEFAULT_HOME_SPEED_MM_S));
        CHECK(v[1] == doctest::Approx(10.0f));
        CHECK(v[2] == doctest::Approx(DEFAULT_HOME_SPEED_MM_S));
        CHECK(v[3] == doctest::Approx(10.0f));
        CHECK(r->census().homed);
    }
    SUBCASE("a live home_speed, held to the jog speed") {
        auto r = rig();
        valence::MotionTuning t = valence::motionDefaultTuning();
        t.home_speed = 20.0f;
        r->arb.applyTuning(t);
        r->arb.setJogLimits(15.0f, DEFAULT_JOG_ACCEL_MM_S2);
        FakeSense s{r->emitter, -30.0f, 70.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        const std::vector<float> v = contactSpeeds(*r, s, 30'000'000);
        REQUIRE(v.size() == 4);
        CHECK(v[0] == doctest::Approx(15.0f));
        CHECK(v[1] == doctest::Approx(valence::kHomeTouchFloorMmS));
        CHECK(v[2] == doctest::Approx(15.0f));
        CHECK(v[3] == doctest::Approx(valence::kHomeTouchFloorMmS));
        CHECK(r->census().homed);
        CHECK(r->census().home_rail_mm == doctest::Approx(100.0f - 2.0f * kHomeSafetyMarginMm).epsilon(0.002));
    }
}

TEST_CASE("home: each backoff is the safety margin, counted on the step count from the stall") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    // The farthest the carriage gets from each stall before its re-touch.
    const int32_t margin = int32_t(std::lround(kHomeSafetyMarginMm * valence::kStepsPerMm));
    int32_t back_home = std::numeric_limits<int32_t>::min();
    int32_t back_far = std::numeric_limits<int32_t>::max();
    for (int t = 0; t < 20'000 && !r->census().homed; ++t) {
        r->run(1000);
        if (s.rises.size() == 1) back_home = std::max(back_home, r->emitter.n);
        if (s.rises.size() == 3) back_far = std::min(back_far, r->emitter.n);
    }
    REQUIRE(s.rises.size() == 4);
    CHECK(std::abs(back_home - (s.rises[0] + margin)) <= 1);
    CHECK(std::abs(back_far - (s.rises[2] - margin)) <= 1);
    // The final backoff: from the far datum to the rail's far end.
    CHECK(std::abs(r->emitter.n - (s.rises[3] - margin)) <= 2);
}

TEST_CASE("home: under the flip the home leg runs to the far end, 0.0 mm is there, and it ends at the client's far end") {
    auto r = rig();
    r->arb.setFlipped(true);
    FakeSense s{r->emitter, 40.0f, -160.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    r->run(20'000'000);
    const MotionCensus c = r->census();
    REQUIRE(c.homed);
    CHECK(c.home_rail_mm == doctest::Approx(200.0f - 2.0f * kHomeSafetyMarginMm).epsilon(0.002));
    // Client frame: 0 a margin off the physical high stop, the carriage at the
    // rail's other end, a margin off the low one.
    CHECK(std::fabs(c.position_mm - c.home_rail_mm) <= kMmPerStep);
    CHECK(s.bootMm() == doctest::Approx(-160.0f + kHomeSafetyMarginMm).epsilon(0.002));
}

// Field 2026-10-30 (bd val-m2tk): a max_rail of 10 mm capped the search at
// 40 mm and the home failed. The search reaches kHomeSearchRailMm whatever
// max_rail holds; the completed cycle's measurement is the rail.
TEST_CASE("home: max_rail 10 never caps the search; the cycle measures a 292.1 mm rail") {
    for (const bool flip : {false, true}) {
        CAPTURE(flip);
        auto r = rig();
        r->arb.setFlipped(flip);
        r->arb.setWindow(0.0f, 10.0f, 10.0f);
        r->run(1000);
        const float stops = 292.1f + 2.0f * kHomeSafetyMarginMm;
        const float home = flip ? 40.0f : -30.0f;
        FakeSense s{r->emitter, home, flip ? home - stops : home + stops};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(40'000'000);
        const MotionCensus c = r->census();
        CHECK(c.home_fails == 0);
        REQUIRE(c.homed);
        CHECK(std::fabs(c.home_rail_mm - 292.1f) <= 2.0f * kDatumTol);
        CHECK(c.rail_mm == c.home_rail_mm);
        CHECK(std::fabs(c.position_mm - c.home_rail_mm) <= kMmPerStep);
        CHECK(r->emitter.fence_hits == 0);
    }
}

TEST_CASE("home: a failure on either leg ends unhomed, names the leg, and stores no rail") {
    SUBCASE("home end: no stall within the rail ceiling") {
        auto r = rig();
        r->arb.setWindow(0.0f, 30.0f, 30.0f);   // max_rail 30 never caps the search
        r->run(1000);
        FakeSense s{r->emitter, -1e6f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(30'000'000);
        CHECK(r->census().homing);   // past max_rail's old 60 mm by far
        CHECK(s.bootMm() < -1000.0f);
        r->run(90'000'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homing);
        CHECK_FALSE(c.homed);
        CHECK(c.homes == 0);
        CHECK(c.home_fails == 1);
        CHECK(c.home_fail_leg == 0);
        CHECK(std::string(c.home_fail_why) == "no stall within the rail ceiling");
        CHECK_FALSE(c.busy);
        // The search ran out pressed or not: the unload returns the command
        // to where the approach armed, the carriage's start.
        CHECK(std::fabs(s.bootMm()) <= kMmPerStep);
        CHECK_FALSE(r->submit(MotionSource::Manual, 10.0f));   // unhomed (RFC-127)
        r->arb.forceHome(400.0f);
        r->run(1000);
        CHECK(r->submit(MotionSource::Manual, 10.0f));   // the rail is free again
    }
    SUBCASE("far end: no stall within the rail ceiling from the home datum") {
        auto r = rig();
        r->arb.setWindow(0.0f, 100.0f, 100.0f);
        r->run(1000);
        FakeSense s{r->emitter, -30.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(120'000'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homing);
        CHECK_FALSE(c.homed);
        CHECK(c.homes == 0);
        CHECK(c.home_fails == 1);
        CHECK(c.home_fail_leg == 1);
        CHECK(std::string(c.home_fail_why) == "no stall within the rail ceiling");
        CHECK(c.home_rail_mm == 0.0f);
        // Unloaded to where the far approach armed, just off the home stop.
        CHECK(s.bootMm() >= -30.0f);
        CHECK(s.bootMm() <= -30.0f + 0.1f);
    }
    SUBCASE("a stop-to-stop rail under the floor plus both margins") {
        auto r = rig();
        FakeSense s{r->emitter, -5.0f, -5.0f + MIN_RAIL_MM + 2.0f * kHomeSafetyMarginMm - 1.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(20'000'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homed);
        CHECK(c.home_fail_leg == 1);
        CHECK(std::string(c.home_fail_why) == "the usable rail between the safety margins is under the rail floor");
    }
    SUBCASE("home end: a line still HIGH after the backoff fails before any re-touch") {
        auto r = rig();
        FakeSense s{r->emitter, -30.0f, 170.0f};
        s.sticky = true;
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(5'000'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homed);
        CHECK(c.home_fails == 1);
        CHECK(c.home_fail_leg == 0);
        CHECK(std::string(c.home_fail_why) == "still on the stop after the backoff (lower home_speed)");
    }
    SUBCASE("far end: ESTOP during the far approach parks at once and ends the cycle") {
        auto r = rig();
        FakeSense s{r->emitter, -30.0f, 170.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(3'000'000);   // the home leg takes about 1.4 s at the factory speeds
        REQUIRE(r->census().homing);
        REQUIRE(r->emitter.q8 != 0);   // seeking
        r->arb.estop(true);
        CHECK(r->emitter.q8 == 0);     // on the calling task, before any tick
        const int32_t n = r->emitter.n;
        r->run(10'000);
        const MotionCensus c = r->census();
        CHECK(r->emitter.n == n);
        CHECK_FALSE(c.homing);
        CHECK_FALSE(c.homed);
        CHECK(c.home_fail_leg == 1);
        CHECK(std::string(c.home_fail_why) == "ESTOP");
    }
}

TEST_CASE("home: the deadline covers every leg at its constant speed and 2 s, and ends a cycle whose count never moves") {
    // max_rail 500 at the factory speeds: (530 + 520) mm of seeks and three
    // 5 mm backoffs at 40 mm/s, two 15 mm re-touches at 10 mm/s, and half the
    // ramp to 40 mm/s for each of the three ramped legs.
    CHECK(valence::homeCycleS(500.0f, 40.0f) ==
          doctest::Approx(1065.0f / 40.0f + 3.0f + 3.0f * 0.5f * 40.0f / valence::kHomeAccelMmS2));

    auto r = rig();
    r->arb.setWindow(0.0f, 200.0f, 200.0f);
    r->run(1000);
    FakeSense s{r->emitter, -30.0f, 170.0f};
    r->arb.setHomeSense(s);
    r->emitter.frozen = true;   // a dead emitter: steered, never counting
    REQUIRE(r->arb.home() == HomeStart::started);
    const float budgetS = valence::homeCycleS(valence::kHomeSearchRailMm, DEFAULT_HOME_SPEED_MM_S) +
                          float(valence::kHomeTimeoutMarginUs) * 1e-6f;
    r->run(uint64_t((budgetS - 0.3f) * 1e6f));
    CHECK(r->census().homing);
    CHECK(r->emitter.q8 != 0);
    r->run(600'000);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.homing);
    CHECK_FALSE(c.homed);
    CHECK(c.home_fail_leg == 0);
    CHECK(std::string(c.home_fail_why) == "timed out");
    CHECK(r->emitter.q8 == 0);   // parked
    CHECK_FALSE(c.busy);
}

TEST_CASE("home: ESTOP and PAUSE abort the cycle unhomed") {
    SUBCASE("ESTOP") {
        auto r = rig();
        FakeSense s{r->emitter, -100.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(1'000'000);
        r->arb.estop(true);
        r->run(10'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homing);
        CHECK_FALSE(c.homed);
        CHECK(c.home_fail_leg == 0);
        CHECK(r->emitter.q8 == 0);
        CHECK(r->arb.home() == HomeStart::estop);
    }
    SUBCASE("PAUSE, latched before the cycle and asked again during it") {
        auto r = rig();
        r->arb.pause(true);   // SPEC 11.1: the home verb runs under PAUSE
        r->run(1000);
        FakeSense s{r->emitter, -100.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(1'000'000);
        CHECK(r->census().homing);
        const float moved = s.bootMm();
        CHECK(moved < -5.0f);   // the approach ran under the latch
        r->arb.pause(true);
        r->run(1000);
        CHECK(r->emitter.q8 == 0);   // a seek has no brake: it parks on the next tick
        const float at = s.bootMm();
        r->run(500'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homing);
        CHECK_FALSE(c.homed);
        CHECK_FALSE(c.busy);
        CHECK(std::string(c.home_fail_why) == "paused");
        CHECK(s.bootMm() == at);
        CHECK(s.bootMm() > -100.0f);   // stopped short of the stop
    }
}

TEST_CASE("home: refused without a sense, with an undriven line, or with a stall already read") {
    auto r = rig();
    CHECK(r->arb.home() == HomeStart::no_sense);   // the absent default
    FakeSense s{r->emitter, -30.0f};
    r->arb.setHomeSense(s);
    s.forced = HomeSense::Probe::undriven;
    CHECK(r->arb.home() == HomeStart::undriven);
    s.forced = HomeSense::Probe::high;
    CHECK(r->arb.home() == HomeStart::sense_high);
    r->run(10'000);
    CHECK_FALSE(r->census().homing);
    CHECK(r->census().intents == 0);   // nothing moved
    s.forced.reset();
    CHECK(r->arb.home() == HomeStart::started);
}

// The operator's ruling 2026-10-06: the stall stops the carriage at once. The
// interrupt parks the emitter on the edge that rises, inside the render and
// before the next tick, and the count never moves further into the stop; the
// next move is the backoff, away from it.
TEST_CASE("home: every stall parks from the interrupt on its own edge; nothing runs on into the stop") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    int32_t worst_overrun = 0;
    size_t seen = 0;
    int32_t dir = -1;   // the home approach runs toward the low stop
    for (int t = 0; t < 40'000 && !r->census().homed; ++t) {
        const int32_t before = r->emitter.n;
        r->run(1000);
        if (s.rises.size() > seen) {
            seen = s.rises.size();
            dir = s.rises.back() > before ? 1 : -1;
            CHECK(r->emitter.q8 == 0);   // still parked when the tick that saw it ends
            for (int k = 0; k < 20; ++k) {
                worst_overrun = std::max(worst_overrun, dir * (r->emitter.n - s.rises.back()));
                r->run(1000);
            }
        }
    }
    MESSAGE(s.rises.size(), " contacts, ", s.isr_parks, " parked in the interrupt, worst overrun ",
            worst_overrun, " steps");
    CHECK(s.rises.size() == 4);   // home approach, home re-touch, far approach, far re-touch
    CHECK(s.isr_parks == 4);
    CHECK(worst_overrun == 0);
    CHECK(r->census().homed);
}

TEST_CASE("home: without the interrupt the tick parks, one tick of travel past contact at most") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s, false);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    int32_t worst_overrun = 0;
    size_t seen = 0;
    for (int t = 0; t < 40'000 && !r->census().homed; ++t) {
        const int32_t before = r->emitter.n;
        r->run(1000);
        if (s.rises.size() > seen) {
            seen = s.rises.size();
            const int32_t dir = s.rises.back() > before ? 1 : -1;
            r->run(1000);   // the tick that reads the line parks
            worst_overrun = std::max(worst_overrun, dir * (r->emitter.n - s.rises.back()));
        }
    }
    CHECK(s.rises.size() == 4);
    CHECK(s.isr_parks == 0);
    CHECK(worst_overrun <= int32_t(std::ceil(DEFAULT_HOME_SPEED_MM_S * 0.001f * valence::kStepsPerMm)));
    CHECK(r->census().homed);
    CHECK(std::fabs(r->census().home_rail_mm - (200.0f - 2.0f * kHomeSafetyMarginMm)) <=
          2.0f * (DEFAULT_HOME_SPEED_MM_S * 0.001f + kDatumTol));
}

TEST_CASE("home: a rise the confirming read rejects parks the seek for one tick, then it seeks on") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    r->run(100'000);
    REQUIRE(r->emitter.q8 != 0);
    r->arb.homeSenseRose();   // a coupled spike: the line is LOW again by the read
    CHECK(r->emitter.q8 == 0);
    const int32_t n = r->emitter.n;
    r->run(1000);   // the read rejects it and the seek steers again
    CHECK(r->emitter.n == n);
    CHECK(r->emitter.q8 == valence::steerWord(-DEFAULT_HOME_SPEED_MM_S).step_q8);
    r->arb.homeSenseRose();   // armed again: a second spike parks too
    CHECK(r->emitter.q8 == 0);
    r->run(20'000'000);
    CHECK(r->census().homed);
    CHECK(std::fabs(r->census().home_rail_mm - (200.0f - 2.0f * kHomeSafetyMarginMm)) <= 2.0f * kDatumTol);
}

// The drive closes every step it was sent, so a command left past a stop is a
// push at its output limit. Every stall reverses within the sense's latency
// plus one planner tick (this sense has none of its own), at the leg's full
// speed: never a ramp off a stop.
TEST_CASE("home: stall at the end: the plan reverses within the stated latency, unramped, at every stall") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    constexpr int kTicksToReverse = 2;   // the parking tick and the next leg's first steer
    size_t seen = 0;
    int since = -1;
    for (int t = 0; t < 20'000 && !r->census().homed; ++t) {
        r->run(valence::kMotionTickUs);
        if (s.rises.size() > seen) {
            seen = s.rises.size();
            since = 0;
        }
        if (since < 0) continue;
        ++since;
        // Rises 1 and 2 are the home stop's (low), 3 and 4 the far stop's.
        const float away = seen <= 2 ? 1.0f : -1.0f;
        const float v = r->census().velocity_mm_s;
        CAPTURE(seen);
        CAPTURE(since);
        if (v * away > 0.0f) {
            CHECK(since <= kTicksToReverse);
            CHECK(std::fabs(v) == doctest::Approx(DEFAULT_HOME_SPEED_MM_S));
            since = -1;
        } else {
            REQUIRE(since < kTicksToReverse);
        }
    }
    CHECK(seen == 4);
    CHECK(r->census().homed);
}

// A re-touch whose sense went deaf runs its whole search into the stop: the
// command ends kHomeSearchMarginMm past the stall, the drive pushing. The
// cycle unloads first: back to where the re-touch armed, off the stop.
TEST_CASE("home: a sensed leg that runs out of search unloads the drive before it fails") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    for (int t = 0; t < 5'000 && s.rises.empty(); ++t) r->run(1000);
    REQUIRE(s.rises.size() == 1);
    const int32_t stall = s.rises[0];
    s.stop_mm = -1000.0f;   // deaf from here: the real stop stays at -30 mm
    float deepest = 0.0f;
    for (int t = 0; t < 10'000 && r->census().homing; ++t) {
        r->run(1000);
        deepest = std::min(deepest, s.bootMm());
    }
    const MotionCensus c = r->census();
    CHECK_FALSE(c.homed);
    REQUIRE(c.home_fail_why != nullptr);
    CHECK(std::string(c.home_fail_why) == "no stall on the slow re-touch");
    CHECK(deepest < -30.0f - 0.5f * kHomeSearchMarginMm);   // the command went well past the stop
    // Back where the re-touch armed: the backoff's end, a margin off the stall.
    const int32_t margin = int32_t(std::lround(kHomeSafetyMarginMm * valence::kStepsPerMm));
    CHECK(std::abs(r->emitter.n - (stall + margin)) <= 2);
    CHECK(s.bootMm() > -30.0f);   // off the stop: nothing left pushing
    CHECK(r->emitter.q8 == 0);
}

// bd val-4fgu: the barnacle's helper gone stale mid-home fails the home,
// never ESTOP. A sensed leg unloads first; a counted leg runs to its end.
TEST_CASE("home: a lost sense fails the cycle unhomed with its reason; never ESTOP") {
    SUBCASE("during the home approach: unloads to where the sense armed") {
        auto r = rig();
        FakeSense s{r->emitter, -30.0f, 170.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        r->run(400'000);
        REQUIRE(r->census().homing);
        REQUIRE(s.bootMm() < -5.0f);
        s.gone = "helper gone";
        r->run(5'000'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homing);
        CHECK_FALSE(c.homed);
        CHECK_FALSE(c.estop);
        CHECK(r->arb.arbMode() != ArbMode::Estop);
        CHECK(c.home_fails == 1);
        CHECK(c.home_fail_leg == 0);
        REQUIRE(c.home_fail_why != nullptr);
        CHECK(std::string(c.home_fail_why) == "helper gone");
        CHECK(std::fabs(s.bootMm()) <= kMmPerStep);   // the approach armed at the start
        CHECK(r->emitter.q8 == 0);
        CHECK_FALSE(r->submit(MotionSource::Manual, 10.0f));   // unhomed (RFC-127)
        r->arb.forceHome(400.0f);
        r->run(1000);
        CHECK(r->submit(MotionSource::Manual, 10.0f));   // the rail is free again
    }
    SUBCASE("during the backoff: the counted leg ends off the stop, then the cycle fails") {
        auto r = rig();
        FakeSense s{r->emitter, -30.0f, 170.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        for (int t = 0; t < 5'000 && r->arb.arbMode() != ArbMode::HomeClear; ++t) r->run(1000);
        REQUIRE(r->arb.arbMode() == ArbMode::HomeClear);
        s.gone = "helper gone";
        r->run(2'000'000);
        const MotionCensus c = r->census();
        CHECK_FALSE(c.homed);
        CHECK_FALSE(c.estop);
        CHECK(std::string(c.home_fail_why) == "helper gone");
        CHECK(std::fabs(s.bootMm() - (-30.0f + kHomeSafetyMarginMm)) <= 2.0f * kDatumTol);   // a margin off the stall
        CHECK_FALSE(s.level());
    }
}

TEST_CASE("home: the interrupt entry does nothing while no seek is armed") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 50.0f));
    r->run(100'000);
    REQUIRE(r->emitter.q8 != 0);
    r->arb.homeSenseRose();   // no cycle: a jog is not the interrupt's
    CHECK(r->emitter.q8 != 0);
    FakeSense s{r->emitter, -1000.0f, 1000.0f};
    r->arb.setHomeSense(s);
    r->run(moveUs(3'000'000));
    REQUIRE(r->arb.home() == HomeStart::started);
    r->run(1000);
    REQUIRE(r->emitter.q8 != 0);
    r->arb.estop(true);
    r->run(1000);
    r->arb.homeSenseRose();   // the cycle ended: disarmed
    CHECK(r->census().home_fails == 1);
}

// ---- the position backstop and the stall rule (bd val-1w8) -------------------

namespace {

// The velocity the emitter holds, mm/s, signed: what it renders until the
// next steer.
double steeredMmS(const TestEmitter& e) {
    if (e.q8 == 0) return 0.0;
    const double v = double(valence::kLpClockHz) * 256.0 / double(e.q8) / double(valence::kStepsPerMm);
    return e.fwd ? v : -v;
}

// The 2026-10-06 incident's machine: rail 268.11 mm, window [92, 176], jog
// 200 mm/s and 200 mm/s^2, input 1000 mm/s, 50,000 mm/s^2, 10,000,000 mm/s^3,
// the carriage parked mid-window.
constexpr float kIncWinLo = 92.0f;
constexpr float kIncWinHi = 176.0f;
constexpr float kIncRail  = 268.11f;
constexpr float kIncVmax  = 1000.0f;
constexpr float kIncAmax  = 50000.0f;

std::unique_ptr<Rig> incidentRig() {
    auto r = rig();
    r->arb.setWindow(kIncWinLo, kIncWinHi, kIncRail);
    r->arb.forceHome(kIncRail);
    r->arb.setJogLimits(200.0f, 200.0f);
    r->arb.setInputLimits(kIncVmax, kIncAmax, 10'000'000.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 134.0f));
    r->run(moveUs(3'000'000));
    REQUIRE(std::fabs(r->arb.positionMm() - 134.0f) <= 2.0f * valence::kMmPerStep);
    return r;
}

// One tick `us` after the last: the emitter renders the word it holds the
// whole time (open loop, as the LP core does while the HP side stalls), then
// the arbiter evaluates with the measured interval.
void lateTick(Rig& r, uint64_t us) {
    g_now_us += us;
    r.emitter.advance(double(us) * 1e-6);
    r.arb.evaluate(g_now_us, float(us) * 1e-6f);
}

// The most any single steer may ask for: vmax plus one capped tick of amax.
constexpr double kSteerCeiling = double(kIncVmax) + double(kIncAmax) * double(valence::kTickDtCapS);
constexpr float  kStepTol = 2.0f * valence::kMmPerStep;

}  // namespace

TEST_CASE("backstop: a brake that runs past the window is held at its edge, flagged, counted once") {
    auto r = incidentRig();
    // An input accel far under the jog's: the PAUSE brake plans at the input
    // set (brakeToRest()) and so runs tens of mm past the window's edge. The
    // pause lands while the jog still accelerates, so the brake starts from a
    // decel no higher than its own ceiling and never reverses.
    r->arb.setInputLimits(kIncVmax, 20.0f, 10'000'000.0f);
    REQUIRE(r->submit(MotionSource::Manual, kIncWinHi));
    for (int i = 0; i < 5000 && r->arb.positionMm() < 145.0f; ++i) r->run(1000);
    REQUIRE(r->census().velocity_mm_s > 20.0f);
    r->arb.pause(true);
    float worst = 0.0f, plan_peak = 0.0f;
    bool flagged = false;
    for (int i = 0; i < 8000; ++i) {
        r->run(1000);
        worst = std::max(worst, r->arb.positionMm());
        if (i % 20 == 0) {
            const MotionCensus c = r->census();
            plan_peak = std::max(plan_peak, kIncWinLo + r->arb.planState(g_now_us).p * (kIncWinHi - kIncWinLo));
            if (c.plan_flags & valence::plan_flags::clamped) flagged = true;
        }
    }
    const MotionCensus c = r->census();
    MESSAGE("plan peak ", plan_peak, " mm, carriage peak ", worst, " mm");
    CHECK(plan_peak > kIncWinHi + 10.0f);   // the brake really ran past the edge
    CHECK(worst <= kIncWinHi + kStepTol);
    CHECK(c.position_mm == doctest::Approx(kIncWinHi).epsilon(0.0001));
    CHECK(c.backstops == 1);
    CHECK(c.hard_stops == 1);   // the jog set could not stop it in the room
    CHECK(c.wall_clamps == 0);
    CHECK(flagged);
    // The paused position is where the carriage rests, not where the plan does.
    CHECK(c.demand_mm == doctest::Approx(kIncWinHi));
}

TEST_CASE("backstop: override lifts it to the asserted rail and nothing else does") {
    auto r = incidentRig();
    // Every source outside override ends inside the window.
    REQUIRE(r->submit(MotionSource::Manual, 250.0f));
    r->run(moveUs(3'000'000));
    CHECK(r->arb.positionMm() == doctest::Approx(kIncWinHi).epsilon(0.0001));
    REQUIRE(r->submit(MotionSource::Stream, 20.0f));
    r->run(moveUs(3'000'000));
    CHECK(r->arb.positionMm() == doctest::Approx(kIncWinLo).epsilon(0.0001));
    // Under override the jog reaches past the window, and the rail ends it.
    r->arb.override();
    REQUIRE(r->submit(MotionSource::Manual, 250.0f));
    r->run(moveUs(5'000'000));
    CHECK(r->arb.positionMm() == doctest::Approx(250.0f).epsilon(0.0001));
    REQUIRE(r->submit(MotionSource::Manual, 400.0f));
    float worst = 0.0f;
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        worst = std::max(worst, r->arb.positionMm());
    }
    CHECK(worst <= kIncRail + kStepTol);
    CHECK(r->arb.positionMm() == doctest::Approx(kIncRail).epsilon(0.0001));
    // The return lands back in the window and override drops with it.
    REQUIRE(r->arb.returnToPause() == valence::ReturnStart::queued);
    r->run(moveUs(5'000'000));
    const MotionCensus c = r->census();
    CHECK_FALSE(c.override_mode);
    CHECK(c.position_mm == doctest::Approx(kIncWinLo).epsilon(0.0001));
    CHECK(c.backstops == 0);   // accept()'s target clamp held every case: no plan left its frame
}

TEST_CASE("stall: a 283 ms tick is counted and re-anchored, never a burst") {
    auto r = incidentRig();
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = kIncWinHi;
    seg.duration_us = 200'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    r->run(50'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
    // The worst residual a stall can leave: the emitter renders nothing while
    // the plan runs to its end.
    const float plan_before = r->census().plan_mm;
    r->emitter.frozen = true;
    lateTick(*r, 283'000);
    r->emitter.frozen = false;
    const float behind = kIncWinHi - r->arb.positionMm();
    REQUIRE(behind > 20.0f);
    const double v = steeredMmS(r->emitter);
    MESSAGE("after the stall: ", behind, " mm behind the plan, steered ", v, " mm/s");
    CHECK(r->census().stalls == 1);
    CHECK(std::fabs(v) <= kSteerCeiling);
    // The steer is the plan's mean velocity across the stall plus the residual
    // kick, one capped tick of amax: never the catch-up the residual asks for.
    const double mean = double(kIncWinHi - plan_before) / 0.283;
    CHECK(std::fabs(v) <= mean + double(kIncAmax) * double(valence::kTickDtCapS) + 1.0);
    const float before = r->arb.positionMm();
    r->run(1000);
    CHECK(std::fabs(r->arb.positionMm() - before) <= float(kSteerCeiling) * 1e-3f + kStepTol);
    // The residual closes at the bounded kick, without passing the edge.
    float worst = 0.0f;
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        worst = std::max(worst, r->arb.positionMm());
    }
    CHECK(worst <= kIncWinHi + kStepTol);
    CHECK(r->arb.positionMm() == doctest::Approx(kIncWinHi).epsilon(0.0001));
    CHECK(r->census().stalls == 1);
}

TEST_CASE("backstop: the incident's jog scrub, without stalls, with isolated 283 ms stalls, and in a stall storm") {
    // storm: every tick 283 ms late for 3 s, as the P4 ran with a 283 ms
    // solve behind every 20 Hz move.
    enum Mode { none, isolated, storm };
    for (const Mode mode : {none, isolated, storm}) {
        CAPTURE(int(mode));
        auto r = incidentRig();
        uint32_t lcg = 20261006u;
        auto rnd = [&lcg] {
            lcg = lcg * 1664525u + 1013904223u;
            return lcg >> 8;
        };
        uint32_t injected = 0, over_ceiling = 0, pushed_out = 0, overran = 0;
        float lo_seen = r->arb.positionMm(), hi_seen = lo_seen;
        const uint64_t t0 = g_now_us;
        uint64_t next_move = t0;
        while (g_now_us - t0 < 10'000'000) {
            if (g_now_us >= next_move) {
                // scrub.py's finger: a 1 Hz triangle across the window plus a
                // 7 Hz wobble, at 20 Hz.
                const double s = double(g_now_us - t0) * 1e-6;
                const double tri = 2.0 * std::fabs(s - std::floor(s + 0.5));
                double p = kIncWinLo + (kIncWinHi - kIncWinLo) * tri + 8.0 * std::sin(s * 2.0 * 3.14159265358979 * 7.0);
                p = std::fmin(std::fmax(p, double(kIncWinLo)), double(kIncWinHi));
                r->submit(MotionSource::Manual, float(p));
                next_move += 50'000;
            }
            const uint64_t at = g_now_us - t0;
            const bool late = mode == storm ? (at >= 3'000'000 && at < 6'000'000)
                                            : (mode == isolated && rnd() % 400 == 0);
            if (late) {
                // The core renders the steer it holds for kLeaseUs and stops.
                const int32_t n0 = r->emitter.n;
                const double v0 = steeredMmS(r->emitter);
                lateTick(*r, 283'000);
                ++injected;
                const double moved = std::fabs(double(r->emitter.n - n0)) * double(valence::kMmPerStep);
                if (moved > std::fabs(v0) * double(valence::kLeaseUs) * 1e-6 + 2.0 * double(valence::kMmPerStep)) ++overran;
            } else {
                r->run(1000);
            }
            const float pos = r->arb.positionMm();
            const double v = steeredMmS(r->emitter);
            lo_seen = std::min(lo_seen, pos);
            hi_seen = std::max(hi_seen, pos);
            if (std::fabs(v) > kSteerCeiling) ++over_ceiling;
            // The demand never leaves the window: a steer never carries the
            // carriage past an edge within kTickDtCapS, nor further outside.
            const double reach = double(pos) + v * double(valence::kTickDtCapS);
            if ((v > 0.0 && reach > kIncWinHi + kStepTol) || (v < 0.0 && reach < kIncWinLo - kStepTol)) ++pushed_out;
        }
        const MotionCensus c = r->census();
        MESSAGE("mode ", int(mode), ", stalls ", injected, ": carriage in [", lo_seen, ", ", hi_seen, "] mm, census stalls ", c.stalls,
                ", backstops ", c.backstops, ", lapses ", c.lease_lapses, ", fence hits ", r->emitter.fence_hits,
                ", plan_us_max ", c.plan_us_max);
        CHECK(over_ceiling == 0);
        CHECK(pushed_out == 0);
        CHECK(c.stalls == injected);
        // Every stall lapses the lease once and renders at most kLeaseUs of
        // the steer it held; the fence keeps the count in the window either
        // way, rounded outward by under a step.
        CHECK(c.lease_lapses == injected);
        CHECK(overran == 0);
        CHECK(lo_seen >= kIncWinLo - valence::kMmPerStep);
        CHECK(hi_seen <= kIncWinHi + valence::kMmPerStep);
        if (mode != none) REQUIRE(injected > 5);
    }
}

// ---- the LP fence and lease (operator ruling 2026-10-06, bd val-fi5) ----------

namespace {

// A fence word as the millimeters the carriage reads at that count.
float fenceMm(Rig& r, int32_t c) { return r.arb.positionMm() + float(c - r.emitter.n) * valence::kMmPerStep; }

// The fence holds [lo, hi] mm, rounded outward by under one step.
void checkFence(Rig& r, float lo, float hi) {
    const float flo = fenceMm(r, r.emitter.fence_lo);
    const float fhi = fenceMm(r, r.emitter.fence_hi);
    CAPTURE(flo);
    CAPTURE(fhi);
    CHECK(flo <= lo + 1e-3f);
    CHECK(flo > lo - valence::kMmPerStep - 1e-3f);
    CHECK(fhi >= hi - 1e-3f);
    CHECK(fhi < hi + valence::kMmPerStep + 1e-3f);
}

}  // namespace

TEST_CASE("fence: the window, the asserted rail under override and through its return, then the window again") {
    auto r = incidentRig();
    checkFence(*r, kIncWinLo, kIncWinHi);
    // The jog under override reaches past the window: the fence moved to the
    // rail before its first steer, or an edge would have been withheld.
    r->arb.override();
    REQUIRE(r->submit(MotionSource::Manual, 250.0f));
    r->run(moveUs(5'000'000));
    CHECK(r->arb.positionMm() == doctest::Approx(250.0f).epsilon(0.0001));
    checkFence(*r, 0.0f, kIncRail);
    REQUIRE(r->arb.returnToPause() == valence::ReturnStart::queued);
    r->run(1000);
    checkFence(*r, 0.0f, kIncRail);
    r->run(moveUs(5'000'000));
    CHECK_FALSE(r->census().override_mode);
    checkFence(*r, kIncWinLo, kIncWinHi);
    CHECK(r->emitter.fence_hits == 0);
}

TEST_CASE("fence: a home cycle searches inside the wide frame and is never fenced; the window follows the new frame") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    // The search ceiling plus a safety margin and two search margins past each end.
    const float wide = valence::kHomeSearchRailMm + 2.0f * (kHomeSafetyMarginMm + 2.0f * kHomeSearchMarginMm);
    int ticks = 0, off = 0;
    for (int i = 0; i < 20'000; ++i) {
        r->run(1000);
        if (!r->census().homing) break;
        ++ticks;
        const float span = float(r->emitter.fence_hi - r->emitter.fence_lo) * kMmPerStep;
        if (std::fabs(span - wide) > 2.0f * kMmPerStep) ++off;
        if (r->emitter.n < r->emitter.fence_lo || r->emitter.n > r->emitter.fence_hi) ++off;
    }
    const MotionCensus c = r->census();
    REQUIRE(c.homes == 1);
    CHECK(ticks > 1000);
    CHECK(off == 0);
    CHECK(r->emitter.fence_hits == 0);
    // The backstop's frame in the measured frame: the window held in the rail.
    r->run(1000);
    checkFence(*r, 0.0f, c.rail_mm);
    // The cycle ends on the rail's far end, past the new window's: the
    // carriage glides in (bd val-5ozv.2), and the fence follows the window.
    r->arb.setWindow(20.0f, 150.0f, c.rail_mm, valence::WindowPost::edit);
    r->run(3'000'000);
    CHECK(r->census().glides == 1);
    CHECK(std::fabs(r->census().position_mm - 150.0f) <= kMmPerStep);
    checkFence(*r, 20.0f, 150.0f);
    CHECK(r->emitter.fence_hits == 0);
}

TEST_CASE("fence: a steer a 3.9 ms stall carries past the window stops on the fence, the count exactly on its edge") {
    // A segment that lands on the edge at the input set's 50 m/s^2, with a
    // 3.9 ms stall in its stop: inside the lease, so the core renders the
    // steer for the whole stall, and the wall bound only promised the edge
    // within a tick.
    auto r = incidentRig();
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = kIncWinHi;
    seg.duration_us = 200'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    int32_t peak = r->emitter.n;
    int stalls = 0;
    for (int i = 0; i < 4000; ++i) {
        r->run(1000);
        // The stall lands with the steer still moving into the edge:
        // rendered 3.9 ms, it runs past what the wall bound budgeted.
        if (stalls == 0 && steeredMmS(r->emitter) > 1.0 &&
            r->arb.positionMm() + steeredMmS(r->emitter) * 3.9e-3 > kIncWinHi) {
            lateTick(*r, 3900);
            ++stalls;
        }
        peak = std::max(peak, r->emitter.n);
    }
    const MotionCensus c = r->census();
    MESSAGE("fence hits ", r->emitter.fence_hits, ", peak count ", peak, ", fence ", r->emitter.fence_hi, ", rest ",
            c.position_mm, " mm");
    REQUIRE(stalls == 1);
    CHECK(r->emitter.fence_hits > 0);
    CHECK(peak == r->emitter.fence_hi);
    CHECK(r->emitter.n == r->emitter.fence_hi);
    CHECK(c.stalls == 1);
    CHECK(c.lease_lapses == 0);
    checkFence(*r, kIncWinLo, kIncWinHi);
}

TEST_CASE("lease: a 283 ms stall stops the core kLeaseUs after the last tick; the next tick counts it and steers no burst") {
    auto r = incidentRig();
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = kIncWinHi;
    seg.duration_us = 200'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    r->run(50'000);
    const double v0 = steeredMmS(r->emitter);
    REQUIRE(std::fabs(v0) > 100.0);
    const float plan_before = r->census().plan_mm;
    const int32_t n0 = r->emitter.n;
    lateTick(*r, 283'000);
    const double moved = double(r->emitter.n - n0) * double(kMmPerStep);
    const double v = steeredMmS(r->emitter);
    const MotionCensus c = r->census();
    MESSAGE("held ", v0, " mm/s, moved ", moved, " mm through the stall, then steered ", v, " mm/s");
    // The steer it held, for kLeaseUs, and nothing after.
    CHECK(std::fabs(moved - v0 * double(valence::kLeaseUs) * 1e-6) <= 2.0 * double(kMmPerStep));
    CHECK(r->emitter.lapse_count == 1);
    CHECK(c.lease_lapses == 1);
    CHECK(c.stalls == 1);
    // The resume is the plan's mean velocity across the stall plus one capped
    // kick, never the catch-up the residual asks for.
    const double mean = double(kIncWinHi - plan_before) / 0.283;
    CHECK(std::fabs(v) <= mean + double(kIncAmax) * double(valence::kTickDtCapS) + 1.0);
    float worst = 0.0f;
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        worst = std::max(worst, r->arb.positionMm());
    }
    CHECK(worst <= kIncWinHi + kMmPerStep);
    CHECK(r->arb.positionMm() == doctest::Approx(kIncWinHi).epsilon(0.0001));
    CHECK(r->census().lease_lapses == 1);
    CHECK(r->emitter.fence_hits == 0);
}

// The board's run() takes now and dt BEFORE the drain, so a stall in a solve
// there lands in an evaluate() whose dt_s reads one tick. The residual the
// lapse left must stay with the bounded kick: as feedforward over that dt_s
// it is an uncommanded reversal (measured: -600 mm/s against a forward plan).
TEST_CASE("lease: a stall inside the drain resumes along the plan, never a reversal") {
    auto r = incidentRig();
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = kIncWinHi;
    seg.duration_us = 200'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    r->run(50'000);
    const double v0 = steeredMmS(r->emitter);
    REQUIRE(v0 > 100.0);
    const uint64_t now = g_now_us + 1000;
    r->emitter.advance(0.284);
    r->arb.evaluate(now, 1e-3f);
    const double v1 = steeredMmS(r->emitter);
    MESSAGE("held ", v0, " mm/s, first steer after the lapse ", v1, " mm/s");
    CHECK(r->census().lease_lapses == 1);
    // Parked until the planner re-plans from where the core stopped, then
    // forward along the plan.
    CHECK(v1 == 0.0);
    double least = 0.0;
    for (int k = 0; k < 20; ++k) {
        r->run(1000);
        least = std::min(least, steeredMmS(r->emitter));
    }
    CHECK(least == 0.0);
    CHECK(steeredMmS(r->emitter) > 0.0);
    CHECK(steeredMmS(r->emitter) <= kSteerCeiling);
}

TEST_CASE("lease: the core is unleased until the first tick, and an e-stop parks it as before") {
    auto r = rig();
    CHECK_FALSE(r->emitter.live);   // begin() steers 0 and renews nothing
    r->run(1000);
    CHECK(r->emitter.live);
    r->arb.forceHome(400.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 100.0f));
    r->run(500'000);
    REQUIRE(r->emitter.q8 != 0);
    const int parks = r->emitter.parks;
    r->arb.estop(true);
    CHECK(r->emitter.q8 == 0);
    CHECK(r->emitter.parks == parks + 1);
    r->run(10'000);
    CHECK(r->emitter.q8 == 0);
    CHECK(r->emitter.live);   // the tick still renews: a lease is the HP alive, not motion allowed
    CHECK(r->census().lease_lapses == 0);
}

// bd val-3dx: the sim's and kinetic.wasm's emitter keeps the LP core's lease
// (lp_quad.c), as TestEmitter does: unleased until the first renew, then the
// word renders for kLeaseUs after the last renew, stores 0 and counts a lapse.
TEST_CASE("lease: the ideal emitter holds still until a renew and lapses kLeaseUs after the last one") {
    valence::IdealEmitter e;
    const uint64_t t0 = 1'000'000;
    const auto edgesFor = [](double mm_s, uint64_t us) { return mm_s * double(valence::kStepsPerMm) * double(us) * 1e-6; };
    e.advance(t0);
    e.steer(100.0f);
    e.advance(t0 + 10'000);
    CHECK(e.count() == 0);   // unleased: nothing renders before the first renew
    e.renew();
    e.advance(t0 + 11'000);
    CHECK(double(e.count()) == doctest::Approx(edgesFor(100.0, 1000)).epsilon(0.05));
    e.advance(t0 + 30'000);   // a 19 ms stall: the word renders to the lease's end only
    CHECK(std::fabs(double(e.count()) - edgesFor(100.0, valence::kLeaseUs)) <= 2.0);
    CHECK(e.lapses() == 1);
    CHECK(e.stepQ8() == 0);
    const int32_t held = e.count();
    e.steer(100.0f);   // a steer without a renew renders nothing
    e.advance(t0 + 31'000);
    CHECK(e.count() == held);
    e.renew();
    for (uint64_t t = t0 + 32'000; t <= t0 + 52'000; t += valence::kMotionTickUs) {
        e.advance(t);
        e.renew();   // ticked at kMotionTickUs, the lease never lapses
    }
    CHECK(std::fabs(double(e.count() - held) - edgesFor(100.0, 21'000)) <= 2.0);
    CHECK(e.lapses() == 1);
}

// Operator ruling 2026-10-06 (bd val-d11): a jog is live. The newest target
// supersedes every move queued behind the one in flight, so a scrub never
// builds a timeline and the carriage turns toward the newest target within
// the reaction horizon plus a tick.
TEST_CASE("jog is live: a 20 Hz scrub never queues, redirects on receipt, nothing refused") {
    auto r = rig();
    r->arb.forceHome(268.0f);
    r->arb.setWindow(92.0f, 176.0f, 268.0f);
    r->arb.setJogLimits(200.0f, 200.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 134.0f));
    r->run(1'500'000);
    int late_turns = 0;
    for (int i = 0; i < 60; ++i) {
        const float target = (i % 2 == 0) ? 170.0f : 98.0f;
        REQUIRE(r->submit(MotionSource::Manual, target));
        // The redirection is the ACCELERATION, bounded by the jog set: past the
        // reaction horizon the velocity changes toward the newest target (a
        // reversal from 100 mm/s under 200 mm/s^2 takes half a second, so the
        // velocity itself cannot flip within one cadence).
        r->run(6000);
        const float v0 = r->census().velocity_mm_s;
        r->run(14'000);
        const MotionCensus c = r->census();
        const float toward = target - c.plan_mm;
        const bool turned = std::fabs(toward) < 0.5f || (c.velocity_mm_s - v0) * toward > 0.0f
                            || (c.velocity_mm_s * toward > 0.0f && std::fabs(c.velocity_mm_s) >= 199.0f);
        if (!turned) ++late_turns;
        r->run(30'000);
    }
    r->run(2'000'000);
    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    MESSAGE("late turns ", late_turns, " of 60");
    CHECK(late_turns == 0);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    CHECK(c.anom[size_t(kinetic2::AnomalyKind::KnotRefused)] == 0);
    CHECK_FALSE(c.busy);
    CHECK(std::fabs(c.position_mm - 98.0f) <= 2.0f * valence::kMmPerStep);
}

// A C1 script streamed as Phosphor's funscript player sends it: one bundle per
// span, 250 ms ahead, PCHIP slopes as end velocities, the bundle's first segment
// superseding (RFC-087). The machine renders the author's cubics: no trim, no
// stretch, and the plan within a step of the PCHIP curve after the first span.
TEST_CASE("C1 script, a bundle per span: the author's cubics render with nothing spent") {
    auto r = rig();
    r->arb.forceHome(268.0f);
    r->arb.setWindow(92.0f, 176.0f, 268.0f);
    r->arb.setInputLimits(1000.0f, 50000.0f, 10000000.0f);
    r->run(1000);
    constexpr float kPeriodMs = 1300.0f, kKnotMs = 100.0f, kAmp = 42.0f, kMid = 134.0f;
    constexpr int kKnots = 60;
    float T[kKnots], P[kKnots], M[kKnots];
    for (int i = 0; i < kKnots; ++i) { T[i] = float(i) * kKnotMs; P[i] = kMid + kAmp * std::sin(6.2831853f * T[i] / kPeriodMs); }
    for (int i = 0; i < kKnots; ++i) {
        if (i == 0 || i == kKnots - 1) { M[i] = 0.0f; continue; }
        const float a = (P[i] - P[i - 1]) / kKnotMs, b = (P[i + 1] - P[i]) / kKnotMs;
        M[i] = a * b <= 0.0f ? 0.0f : 2.0f / (1.0f / a + 1.0f / b);   // mm per ms
    }
    auto pchip = [&](float t_ms) {
        int i = int(t_ms / kKnotMs); if (i < 0) i = 0; if (i > kKnots - 2) i = kKnots - 2;
        const float h = kKnotMs, u = (t_ms - T[i]) / h;
        const float h00 = 2*u*u*u - 3*u*u + 1, h10 = u*u*u - 2*u*u + u, h01 = -2*u*u*u + 3*u*u, h11 = u*u*u - u*u;
        return h00 * P[i] + h10 * h * M[i] + h01 * P[i + 1] + h11 * h * M[i + 1];
    };
    // Move to the first knot and rest there.
    REQUIRE(r->submit(MotionSource::Manual, P[0]));
    r->run(1'500'000);
    const uint64_t t0 = g_now_us + 300'000;
    int next = 1; float worst = 0.0f; int worst_at = 0;
    for (int ms = 0; ms < int(T[kKnots - 1]) + 300; ++ms) {
        while (next < kKnots && uint64_t(T[next - 1] * 1000.0f) <= g_now_us + 250'000 - t0) {
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = P[next];
            in.duration_us = uint32_t(kKnotMs * 1000.0f);
            in.has_end_vel = true;
            in.end_vel_mm_s = M[next] * 1000.0f;
            in.anchor_us = t0 + uint64_t(T[next - 1] * 1000.0f);
            in.supersede = true;
            REQUIRE(r->arb.accept(in, g_now_us));
            ++next;
        }
        r->run(1000);
        const float t_ms = float(int64_t(g_now_us) - int64_t(t0)) * 1e-3f;
        if (t_ms >= 2.0f * kKnotMs && t_ms <= T[kKnots - 1] - kKnotMs) {
            const float err = std::fabs(r->census().plan_mm - pchip(t_ms));
            if (err > worst) { worst = err; worst_at = int(t_ms); }
        }
    }
    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    MESSAGE("worst plan error ", worst, " mm at ", worst_at, " ms; trims ", c.anom[size_t(kinetic2::AnomalyKind::KnotTrimmed)],
            " failed ", c.failures, " refused ", c.rejected);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    // The first span from rest starts at zero acceleration where the author's
    // cubic does not (Kinetic kin-tt8): one trim there, none after it.
    CHECK(c.anom[size_t(kinetic2::AnomalyKind::KnotTrimmed)] <= 1);
    CHECK(worst <= 0.5f);
}

// ---- a bundle start microseconds off the newest knot (Kinetic kin-554) ---------
// Each 0x2101 bundle's start is resolved from the sender's stamp, so a span
// that tiles the previous one in the sender's clock lands a few microseconds
// early or late here: two clock reads in the sender and its integer rounding.

TEST_CASE("a segment stream whose starts miss the newest knot by microseconds renders the author's curve: no hold, no flush (kin-554)") {
    // The operator's ADSR play on the hub (2026-10-08): full
    // strokes 5 to 95 percent of a 100 mm window, every end velocity 0, each
    // span 125 ms ahead, one per bundle. The plan ran past 135 mm to 169 mm
    // and the backstop held the carriage at the window's edge for 350 ms. The
    // through case passes 50 percent moving at the player's knot slope, 300
    // mm/s: a hold a few microseconds after it stopped the plan dead in a tick.
    struct Span { float mm; uint32_t ms; float v; };
    const Span adsr[] = {{135, 300, 0}, {45, 633, 0}, {135, 300, 0}, {45, 634, 0}, {135, 300, 0}, {45, 600, 0},
                         {135, 633, 0}, {45, 600, 0}, {135, 300, 0}, {45, 634, 0}, {135, 300, 0}, {45, 633, 0}};
    const Span through[] = {{90, 150, 300}, {135, 150, 0}, {90, 150, -300}, {45, 150, 0}, {90, 150, 300}, {135, 150, 0},
                            {90, 150, -300}, {45, 150, 0}, {90, 150, 300}, {135, 150, 0}, {90, 150, -300}, {45, 150, 0}};
    const int64_t skews[] = {-3, 3, -30, 30, -3, 900, -900, 3, -3, 0, 7, -7};
    for (const Span* script : {adsr, through}) {
        {
            auto r = rig();
            r->arb.forceHome(268.0f);
            r->arb.setWindow(40.0f, 140.0f, 268.0f);
            r->arb.setInputLimits(1200.0f, 100000.0f, 2e7f);
            r->run(1000);
            REQUIRE(r->submit(MotionSource::Manual, 45.0f));
            r->run(2'000'000);
            r->arb.drainAnomalies();
            const MotionCensus before = r->census();
            const uint64_t t0 = g_now_us + 200'000;
            uint64_t start = t0;
            float lo = 1e9f, hi = -1e9f;
            size_t next = 0;
            const uint64_t end = t0 + 6'500'000;
            while (g_now_us < end) {
                while (next < 12 && start <= g_now_us + 125'000) {
                    MotionIntent in;
                    in.source = MotionSource::Stream;
                    in.target_mm = script[next].mm;
                    in.duration_us = script[next].ms * 1000u;
                    in.has_end_vel = true;
                    in.end_vel_mm_s = script[next].v;
                    in.anchor_us = uint64_t(int64_t(start) + skews[next]);
                    in.supersede = true;
                    REQUIRE(r->arb.accept(in, g_now_us));
                    start += in.duration_us;
                    ++next;
                }
                r->run(1000);
                const float p = r->census().plan_mm;
                lo = std::fmin(lo, p);
                hi = std::fmax(hi, p);
            }
            r->arb.drainAnomalies();
            const MotionCensus c = r->census();
            auto added = [&](kinetic2::AnomalyKind k) { return c.anom[size_t(k)] - before.anom[size_t(k)]; };
            CAPTURE(script == adsr);
            MESSAGE("plan ", lo, "..", hi, " mm; over ceiling ", added(kinetic2::AnomalyKind::PieceOverCeiling), ", refused ",
                    added(kinetic2::AnomalyKind::KnotRefused), ", backstops ", c.backstops - before.backstops);
            CHECK(hi <= 135.0f + 0.1f);
            CHECK(lo >= 45.0f - 0.1f);
            CHECK(c.backstops == before.backstops);
            CHECK(added(kinetic2::AnomalyKind::PieceOverCeiling) == 0);
            CHECK(added(kinetic2::AnomalyKind::KnotRefused) == 0);
            CHECK(c.failures == before.failures);
        }
    }
}

// ---- the planner and the steer (bd val-8rt) ----------------------------------
// The board runs planTick() and steerTick() on two tasks; evaluate() is both on
// one. These cases drive the halves apart, as a long solve or a late planner
// lays them out on the board.

namespace {

// One millisecond: the emitter renders the word it holds, the clock moves.
void elapse(Rig& r) {
    g_now_us += 1000;
    r.emitter.advance(1e-3);
}
void planOnly(Rig& r) { r.arb.planTick(g_now_us, 1e-3f); }
void steerOnly(Rig& r) { r.arb.steerTick(g_now_us, 1e-3f); }

// A homed rig moving a Stream segment toward `target` over `us`, `run_us` in.
std::unique_ptr<Rig> movingRig(float target, uint32_t us, uint64_t run_us) {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = target;
    seg.duration_us = us;
    REQUIRE(r->arb.accept(seg, g_now_us));
    r->run(run_us);
    return r;
}

// The kick's bound, one tick of the input accel: what a steer may carry with
// no feedforward in it.
constexpr double kKickMax = double(DEFAULT_ACCEL_MM_S2) * 1e-3;

}  // namespace

TEST_CASE("strip: filled once, it steers the next 5 ms as the single-threaded path does") {
    // Through a knot: the segment ends 3 ms after the strip is filled.
    const uint64_t start = g_now_us;
    double one[5] = {}, two[5] = {};
    {
        auto r = movingRig(120.0f, 30'000, 27'000);
        for (double& v : one) {
            r->run(1000);
            v = steeredMmS(r->emitter);
        }
    }
    g_now_us = start;
    {
        auto r = movingRig(120.0f, 30'000, 27'000);
        for (double& v : two) {
            elapse(*r);
            steerOnly(*r);
            v = steeredMmS(r->emitter);
        }
    }
    for (int i = 0; i < 5; ++i) {
        CAPTURE(i);
        if (i < 3) CHECK(std::fabs(one[i]) > 1.0);   // before the knot
        CHECK(std::fabs(one[i] - two[i]) <= 1e-4);
    }
}

TEST_CASE("strip: a planner later than the strip stops the steer on its tail, one stall counted, and the plan joins again") {
    auto r = movingRig(400.0f, 1'000'000, 100'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
    // The strip's whole length with the planner silent: the plan renders.
    for (size_t k = 1; k < valence::kStripLen; ++k) {
        elapse(*r);
        steerOnly(*r);
    }
    CHECK(std::fabs(steeredMmS(r->emitter)) > 100.0);
    CHECK(r->arb.plannerStalls() == 0);
    // Past its end the tail brakes: never more than one tick of the input
    // accel per tick (the old hold stepped to the kick in one).
    double was = steeredMmS(r->emitter);
    for (int k = 0; k < 3; ++k) {
        elapse(*r);
        steerOnly(*r);
        const double v = steeredMmS(r->emitter);
        CAPTURE(k);
        CHECK(std::fabs(v) > 100.0);
        CHECK(std::fabs(v - was) <= kKickMax + 1.0);
        was = v;
    }
    CHECK(r->arb.plannerStalls() == 1);
    CHECK(r->census().stalls == 0);   // the steer itself was never late
    // The planner back: the plan joins the tail through a connector, counted.
    for (int k = 0; k < 20; ++k) {
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
    }
    CHECK(std::fabs(steeredMmS(r->emitter)) > 100.0);
    CHECK(r->arb.plannerStalls() == 1);
    CHECK(r->arb.latePlans() == 1);
    CHECK(r->arb.plansRefused() == 0);
}

TEST_CASE("strip: a reset re-anchors the next steer, never a burst (frame move, e-stop, power)") {
    SUBCASE("a frame move mid-move: the steer sees the flag before the planner") {
        auto r = movingRig(300.0f, 400'000, 100'000);
        REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
        r->arb.forceHome(500.0f);
        elapse(*r);
        steerOnly(*r);
        CHECK(r->emitter.q8 == 0);
        planOnly(*r);
        elapse(*r);
        steerOnly(*r);
        CHECK(r->emitter.q8 == 0);
        planOnly(*r);
        elapse(*r);
        steerOnly(*r);
        CHECK(std::fabs(steeredMmS(r->emitter)) <= kKickMax);
        // Held where the reset found the carriage: the tick it coasted before
        // the park, and nothing after.
        const float held = r->arb.positionMm();
        r->run(100'000);
        CHECK(std::fabs(r->arb.positionMm() - held) <= 2.0f * valence::kMmPerStep);
        CHECK(r->census().plan_mm == doctest::Approx(r->census().position_mm).epsilon(0.001));
    }
    SUBCASE("an e-stop and its release, both inside one planner silence") {
        auto r = movingRig(300.0f, 400'000, 100'000);
        REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
        r->arb.estop(true);
        for (int k = 0; k < 3; ++k) {
            elapse(*r);
            steerOnly(*r);
            CHECK(r->emitter.q8 == 0);
        }
        r->arb.estop(false);
        // The planner never saw it: the strip still carries the plan, which
        // went on while the emitter was parked. That is residual, not
        // feedforward.
        elapse(*r);
        steerOnly(*r);
        CHECK(std::fabs(steeredMmS(r->emitter)) <= kKickMax + 1.0);
    }
    SUBCASE("an e-stop the planner resets for, released into PAUSE") {
        auto r = movingRig(300.0f, 400'000, 100'000);
        r->arb.estop(true);
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        r->arb.estop(false);
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        CHECK(std::fabs(steeredMmS(r->emitter)) <= kKickMax);
        CHECK(r->census().paused);
    }
    SUBCASE("motor power lost and restored") {
        auto r = movingRig(300.0f, 400'000, 100'000);
        r->arb.setMotorPowered(false);
        elapse(*r);
        steerOnly(*r);
        planOnly(*r);
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        r->arb.setMotorPowered(true);
        elapse(*r);
        steerOnly(*r);
        CHECK(r->emitter.q8 == 0);   // the planner's strip is still the empty one
        planOnly(*r);
        elapse(*r);
        steerOnly(*r);
        CHECK(std::fabs(steeredMmS(r->emitter)) <= kKickMax);
    }
}

TEST_CASE("strip: a plan published after the steer passed its reaction horizon joins through a connector, counted") {
    auto r = movingRig(200.0f, 200'000, 0);
    const uint64_t t_a = g_now_us;
    r->run(100'000);
    // A successor frees the first segment's end: past the reaction horizon the
    // curve no longer comes to rest there.
    MotionIntent next;
    next.source = MotionSource::Stream;
    next.target_mm = 300.0f;
    next.duration_us = 200'000;
    next.anchor_us = t_a + 200'000;
    REQUIRE(r->arb.accept(next, g_now_us));
    // A 60 ms solve: the steer renders the strip it holds, the old plan.
    double v_prev = 0.0;
    for (int k = 0; k < 60; ++k) {
        elapse(*r);
        steerOnly(*r);
        v_prev = steeredMmS(r->emitter);
    }
    elapse(*r);
    planOnly(*r);
    steerOnly(*r);
    const double v = steeredMmS(r->emitter);
    MESSAGE("steered ", v_prev, " then ", v, " mm/s at the new plan; late plans ", r->arb.latePlans());
    CHECK(r->arb.latePlans() == 1);
    // One tick of the input accel at most: never the gap over 1 ms.
    CHECK(std::fabs(v - v_prev) <= double(DEFAULT_ACCEL_MM_S2) * 1e-3 + 1.0);
    r->run(400'000);
    CHECK(r->census().position_mm == doctest::Approx(300.0f).epsilon(0.001));
}

// Measured on the machine 2026-10-08 (0.1.27, the solve on the tick): a
// funscript play logged STALL lines nearly every second and LEASE LAPSE lines
// through the dense parts; the lease expired behind a 2 to 28 ms solve and the
// emitter stopped mid-stroke. With the solve on the planner the steer renews
// and steers every tick, and a slow planner is never a steer stall.
TEST_CASE("strip: a planTick longer than the lease leaves the steer renewing and steering, nothing counted") {
    auto r = movingRig(400.0f, 600'000, 100'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
    MotionIntent next;
    next.source = MotionSource::Stream;
    next.target_mm = 100.0f;
    next.duration_us = 300'000;
    next.anchor_us = g_now_us + 500'000;
    REQUIRE(r->arb.accept(next, g_now_us));
    // The planner's 3 * kLeaseUs solve: the steer runs every tick meanwhile.
    const MotionCensus before = r->census();
    int parked = 0;
    for (uint32_t k = 0; k < 3 * valence::kLeaseTicks; ++k) {
        elapse(*r);
        steerOnly(*r);
        CHECK(r->emitter.live);
        if (r->emitter.q8 == 0) ++parked;
    }
    elapse(*r);
    planOnly(*r);
    steerOnly(*r);
    const MotionCensus c = r->census();
    CHECK(parked == 0);
    CHECK(r->emitter.lapse_count == 0);
    CHECK(c.lease_lapses == before.lease_lapses);
    CHECK(c.stalls == before.stalls);   // the planner was slow, the steer never late
    CHECK(r->arb.plannerStalls() == 0);   // nor did the strip run dry
    CHECK(std::fabs(steeredMmS(r->emitter)) > 100.0);
}

TEST_CASE("home: the steer never steers while the seek producer owns the emitter, and the cycle completes") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    int cycle_ticks = 0, steered_in_cycle = 0;
    for (int ms = 0; ms < 20'000; ++ms) {
        elapse(*r);
        planOnly(*r);
        const bool cycle = r->census().homing;
        const int before = r->emitter.steers;
        steerOnly(*r);
        if (cycle) {
            ++cycle_ticks;
            if (r->emitter.steers != before) ++steered_in_cycle;
        }
        if (!cycle && ms > 0) break;
    }
    MESSAGE("cycle ticks ", cycle_ticks);
    CHECK(cycle_ticks > 100);
    CHECK(steered_in_cycle == 0);
    const MotionCensus c = r->census();
    CHECK(c.homed);
    CHECK(c.home_fails == 0);
    CHECK(c.lease_lapses == 0);   // the planner renewed the seek's lease
}

// Measured on the machine 2026-10-08: the steer's cap was the input set's for
// every plan, so a 1500 mm/s jog under a 1000 mm/s input set rendered at
// 1050 mm/s, fell behind its plan, and closed the rest at the kick: 227 mm
// in 1.05 s.
TEST_CASE("jog above the input set: the steer follows the jog set's ceiling, never a crawl at the kick") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->arb.setInputLimits(1000.0f, 50000.0f, 5'000'000.0f);
    r->arb.setJogLimits(1500.0f, 20000.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 227.0f));
    double peak = 0.0;
    int arrived_ms = 0;
    for (int ms = 1; ms <= 1500 && arrived_ms == 0; ++ms) {
        r->run(1000);
        peak = std::max(peak, std::fabs(steeredMmS(r->emitter)));
        if (std::fabs(r->arb.positionMm() - 227.0f) <= 2.0f * valence::kMmPerStep && !r->census().busy) arrived_ms = ms;
    }
    // The point move's own time: 227 mm at 1500 mm/s is 151 ms of cruise, a
    // point move up to 1.875 times that (RFC-105 (k)), then the settle; the
    // input set's cap took 1,050 ms.
    MESSAGE("peak ", peak, " mm/s, arrived at ", arrived_ms, " ms");
    CHECK(peak >= 1450.0);
    CHECK(peak <= 1500.0 + kKickMax + 1.0);
    CHECK(arrived_ms > 0);
    CHECK(arrived_ms <= 350);
}

// bd val-17u: the travel window stays writable at any time (SPEC 11). Moved
// mid-stream, the pending knots are window shares and stay; the plan runs on
// from its own state in the new frame and re-targets, never a reset.
TEST_CASE("window moved mid-stream by a fifth of the rail: the plan re-targets in place, never stops, never bursts") {
    constexpr float kRail = 400.0f;
    float lo = 0.0f, hi = 320.0f;
    auto r = rig();
    r->arb.setWindow(lo, hi, kRail);
    r->arb.forceHome(kRail);
    r->run(1000);

    // A monotone sweep, share 0.1 to 0.9 in 20 segments of 100 ms, each
    // sent 120 ms before its start with the sweep's velocity as its end
    // velocity (the last one ends at rest). The hub maps shares through the
    // window in force when it sends.
    constexpr int kSegs = 20;
    constexpr int kMoveAt = 10;
    const float rate = 0.8f / (float(kSegs) * 0.1f);   // shares/s
    const uint64_t first = g_now_us + 120'000;
    const uint64_t last_knot = first + uint64_t(kSegs) * 100'000;
    auto segment = [&](int i) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = lo + (0.1f + rate * 0.1f * float(i + 1)) * (hi - lo);
        in.duration_us = 100'000;
        in.anchor_us = first + uint64_t(i) * 100'000;
        in.has_end_vel = true;
        in.end_vel_mm_s = i + 1 < kSegs ? rate * (hi - lo) : 0.0f;
        return r->arb.accept(in, g_now_us);
    };

    const double ceiling = double(DEFAULT_MAX_SPEED_MM_S) + kKickMax;
    double worst_steer = 0.0, slowest_steer = 1e9, slowest_plan = 1e9;
    float jump = 0.0f;
    MotionCensus prev = r->census();
    auto tick = [&] {
        r->run(1000);
        const MotionCensus c = r->census();
        const double steer = steeredMmS(r->emitter);
        worst_steer = std::max(worst_steer, std::fabs(steer));
        // Moving from the first start until the stream's last segment begins.
        if (g_now_us > first + 50'000 && g_now_us < last_knot - 100'000) {
            slowest_steer = std::min(slowest_steer, steer);
            slowest_plan = std::min(slowest_plan, double(c.velocity_mm_s));
        }
        const float carried = std::max(std::fabs(c.velocity_mm_s), std::fabs(prev.velocity_mm_s)) * 1e-3f;
        jump = std::max(jump, std::fabs(c.plan_mm - prev.plan_mm) - carried);
        prev = c;
    };

    for (int i = 0; i < kSegs; ++i) {
        if (i == kMoveAt) {
            const float was = r->arb.positionMm();
            lo += 0.2f * kRail;
            hi += 0.2f * kRail;
            r->arb.setWindow(lo, hi, kRail);
            MESSAGE("window moved at ", was, " mm, ", r->arb.engine().pending(), " knots pending");
            REQUIRE(r->arb.engine().pending() > 0);
        }
        REQUIRE(segment(i));
        for (int t = 0; t < 100; ++t) tick();
    }
    for (int t = 0; t < 500; ++t) tick();

    const MotionCensus c = r->census();
    const float end_mm = lo + 0.9f * (hi - lo);
    MESSAGE("steer peak ", worst_steer, " mm/s, slowest steer ", slowest_steer, " plan ", slowest_plan,
            " mm/s, plan jump beyond the velocity ", jump, " mm, end ", c.position_mm, " mm");
    CHECK(slowest_plan > 1.0);
    CHECK(slowest_steer > 1.0);
    CHECK(worst_steer <= ceiling);
    CHECK(jump <= 0.01f);
    CHECK(r->arb.plannerStalls() == 0);
    CHECK(c.emitter_faults == 0);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    CHECK_FALSE(c.busy);
    CHECK(c.position_mm >= lo);
    CHECK(c.position_mm <= hi);
    CHECK(c.position_mm == doctest::Approx(end_mm).epsilon(1e-3));
}

TEST_CASE("window moved mid-stream with the steer ahead of the planner: steered from the strip it holds, never a held tick, never a burst") {
    auto r = movingRig(400.0f, 1'000'000, 100'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
    r->arb.setWindow(100.0f, 500.0f, 500.0f);
    elapse(*r);
    steerOnly(*r);
    CHECK(r->emitter.q8 != 0);
    planOnly(*r);
    CHECK(r->arb.engine().pending() > 0);   // re-targeted, not reset
    double worst = 0.0, last = 0.0;
    for (int k = 0; k < 20; ++k) {
        elapse(*r);
        steerOnly(*r);
        planOnly(*r);
        last = steeredMmS(r->emitter);
        worst = std::max(worst, std::fabs(last));
    }
    CHECK(worst <= double(DEFAULT_MAX_SPEED_MM_S) + kKickMax);
    CHECK(last > 100.0);
    CHECK(r->arb.plannerStalls() == 0);
}

// bd val-8es: setWindow() runs on the hub task and the strip fills on the
// planner. The val-17u sweep with the window dragged 80 mm in 2 mm writes,
// each landed at a different point of the split ticks: before the planner,
// inside its solve after the frame-move block, at the strip's publish, and
// between the planner and the steer. Every published strip lies in one frame:
// no step inside it beyond the speed ceiling, and it continues the strip
// before it in mm across every re-target.
TEST_CASE("window dragged mid-stream, writes landed inside planner ticks: every published strip is in one frame") {
    constexpr float kRail = 400.0f;
    float lo = 0.0f, hi = 320.0f;   // the hub's window, which it maps shares through
    auto r = rig();
    r->arb.setWindow(lo, hi, kRail);
    r->arb.forceHome(kRail);
    r->run(1000);
    struct Disarm {
        ~Disarm() { g_post = WindowPost{}; }
    } disarm;

    constexpr int kSegs = 20;
    const float rate = 0.8f / (float(kSegs) * 0.1f);   // shares/s
    const uint64_t first = g_now_us + 120'000;
    const uint64_t last_knot = first + uint64_t(kSegs) * 100'000;
    auto segment = [&](int i) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = lo + (0.1f + rate * 0.1f * float(i + 1)) * (hi - lo);
        in.duration_us = 100'000;
        in.anchor_us = first + uint64_t(i) * 100'000;
        in.has_end_vel = true;
        in.end_vel_mm_s = i + 1 < kSegs ? rate * (hi - lo) : 0.0f;
        return r->arb.accept(in, g_now_us);
    };
    auto shift = [&] {
        lo += 2.0f;
        hi += 2.0f;
    };

    // From the sweep's middle, one move every 10 ms: a write at the top of the
    // tick, then a second one inside the solve, at the publish, or after the
    // planner, in turn.
    constexpr int kMoves = 20;
    const uint64_t drag_from = first + 1'000'000;
    int moves = 0, sent = 0;
    std::array<int, 2> inside{};
    const float step_max = float(DEFAULT_MAX_SPEED_MM_S) * 1e-3f;
    float inner = 0.0f, handoff = 0.0f;
    int strips = 0;
    double worst_steer = 0.0;
    auto prev = r->arb.publishedStrip();
    while (g_now_us < last_knot + 500'000) {
        while (sent < kSegs && g_now_us + 120'000 >= first + uint64_t(sent) * 100'000) REQUIRE(segment(sent++));
        elapse(*r);
        int site = -1;
        if (moves < kMoves && g_now_us >= drag_from && (g_now_us - drag_from) % 10'000 == 0) {
            site = moves++ % 3;
            shift();
            r->arb.setWindow(lo, hi, kRail);
        }
        if (site == 0 || site == 1) {
            shift();
            g_post = WindowPost{&r->arb, site == 0 ? WindowPost::At::clock : WindowPost::At::publish, lo, hi, kRail};
        }
        planOnly(*r);
        if (site == 0 || site == 1) {
            if (g_post.fired) ++inside[size_t(site)];
            else r->arb.setWindow(lo, hi, kRail);
            g_post = WindowPost{};
        }

        const auto s = r->arb.publishedStrip();
        if (s.n > 0) {
            ++strips;
            for (size_t i = 1; i < s.n; ++i) inner = std::max(inner, std::fabs(s.p_mm[i] - s.p_mm[i - 1]));
            if (prev.n > 0 && s.gen == prev.gen && s.t0_us >= prev.t0_us) {
                const uint64_t k = (s.t0_us - prev.t0_us) / valence::kMotionTickUs;
                if (k < prev.n) handoff = std::max(handoff, std::fabs(s.p_mm[0] - prev.p_mm[k]));
            }
        }
        prev = s;

        if (site == 2) {
            shift();
            r->arb.setWindow(lo, hi, kRail);
        }
        steerOnly(*r);
        worst_steer = std::max(worst_steer, std::fabs(steeredMmS(r->emitter)));
    }

    const MotionCensus c = r->census();
    MESSAGE(strips, " strips, step inside one ", inner, " mm (ceiling ", step_max, "), hand-off ", handoff,
            " mm, writes inside the solve ", inside[0], ", at the publish ", inside[1], ", steer peak ", worst_steer,
            " mm/s, end ", c.position_mm, " mm");
    REQUIRE(moves == kMoves);
    CHECK(lo == doctest::Approx(80.0f));
    CHECK(inside[0] > 0);
    CHECK(inside[1] > 0);
    CHECK(inner <= step_max);
    CHECK(handoff <= 0.01f);
    CHECK(worst_steer <= double(DEFAULT_MAX_SPEED_MM_S) + kKickMax);
    CHECK(r->arb.plannerStalls() == 0);
    CHECK(c.emitter_faults == 0);
    CHECK(c.rejected == 0);
    CHECK(c.failures == 0);
    CHECK_FALSE(c.busy);
    CHECK(c.position_mm == doctest::Approx(lo + 0.9f * (hi - lo)).epsilon(1e-3));
}

// bd val-4dt, val-83q: the val-17u sweep with the window dragged 80 mm at
// 400 mm/s, a 2 mm write and a second one a tick later every 10 ms, at every
// phase of the drag against the knots. Re-planned from the write, one landing
// inside a knot's horizon trimmed that knot to rest on the write's state: the
// plan ran out and back (-336 mm/s) or held a tick at the knot (128 -> 0 ->
// 90 mm/s). Never backward past kin-554's tolerance, never a held tick, never
// past a ceiling.
TEST_CASE("window dragged mid-stream at every phase against the knots: never out and back, never a held tick") {
    constexpr float kRail = 400.0f;
    constexpr int kSegs = 20;
    for (uint64_t off = 0; off < 10'000; off += 1'000) {
        float lo = 0.0f, hi = 320.0f;
        auto r = rig();
        r->arb.setWindow(lo, hi, kRail);
        r->arb.forceHome(kRail);
        r->run(1000);
        const float rate = 0.8f / (float(kSegs) * 0.1f);   // shares/s
        const uint64_t first = g_now_us + 120'000;
        const uint64_t last_knot = first + uint64_t(kSegs) * 100'000;
        auto segment = [&](int i) {
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = lo + (0.1f + rate * 0.1f * float(i + 1)) * (hi - lo);
            in.duration_us = 100'000;
            in.anchor_us = first + uint64_t(i) * 100'000;
            in.has_end_vel = true;
            in.end_vel_mm_s = i + 1 < kSegs ? rate * (hi - lo) : 0.0f;
            return r->arb.accept(in, g_now_us);
        };
        auto shift = [&] {
            lo += 2.0f;
            hi += 2.0f;
            r->arb.setWindow(lo, hi, kRail);
        };
        const uint64_t drag_from = first + 1'000'000 + off;
        int sent = 0, writes = 0, held = 0;
        float top = -1e9f, back = 0.0f, fastest = 0.0f;
        double worst_steer = 0.0;
        MotionCensus prev = r->census(), prev2 = prev;
        while (g_now_us < last_knot + 500'000) {
            while (sent < kSegs && g_now_us + 120'000 >= first + uint64_t(sent) * 100'000) REQUIRE(segment(sent++));
            elapse(*r);
            if (writes < 40 && g_now_us >= drag_from && (g_now_us - drag_from) % 10'000 <= 1'000) {
                shift();
                ++writes;
            }
            planOnly(*r);
            steerOnly(*r);
            const MotionCensus c = r->census();
            if (g_now_us >= drag_from) {
                top = std::max(top, c.plan_mm);
                back = std::max(back, top - c.plan_mm);
            }
            fastest = std::max(fastest, std::fabs(c.velocity_mm_s));
            worst_steer = std::max(worst_steer, std::fabs(steeredMmS(r->emitter)));
            if (g_now_us < last_knot - 100'000 && std::fabs(prev.velocity_mm_s) < 1.0f &&
                std::fabs(prev2.velocity_mm_s) > 10.0f && std::fabs(c.velocity_mm_s) > 10.0f)
                ++held;
            prev2 = prev;
            prev = c;
        }
        const MotionCensus c = r->census();
        CAPTURE(off);
        MESSAGE("drag at +", off / 1000, " ms: back ", back, " mm, held ", held, ", plan peak ", fastest,
                " mm/s, steer peak ", worst_steer, " mm/s");
        REQUIRE(writes == 40);
        CHECK(back <= 2e-3f * (hi - lo));   // kin-554's tolerance
        CHECK(held == 0);
        CHECK(fastest <= DEFAULT_MAX_SPEED_MM_S);
        CHECK(worst_steer <= double(DEFAULT_MAX_SPEED_MM_S) + kKickMax);
        CHECK(r->arb.plannerStalls() == 0);
        CHECK(c.emitter_faults == 0);
        CHECK(c.rejected == 0);
        CHECK(c.failures == 0);
        CHECK_FALSE(c.busy);
        CHECK(c.position_mm == doctest::Approx(lo + 0.9f * (hi - lo)).epsilon(1e-3));
    }
}

// ---- the stream's expectation (Kinetic Engine::expect, bd val-g62) -----------
// A Stream segment carries the hub's quiet window (MotionIntent::expect_us), so
// its free knot renders through toward a provisional successor; the hub's
// quiet release, a brake, an e-stop and any other intent end it.

namespace {

constexpr float    kKnotTol = 0.05f;      // mm, about ten steps
constexpr uint32_t kQuietUs = 500'000;    // registry stream_quiet_release_ms
constexpr uint32_t kSpanUs  = 100'000;
constexpr float    kStepMm  = 10.0f;      // per span
constexpr float    kChord   = kStepMm / (float(kSpanUs) * 1e-6f);   // 100 mm/s

// A homed 268 mm rail, the window 40..240, resting at 50 mm.
std::unique_ptr<Rig> streamRig() {
    auto r = rig();
    r->arb.forceHome(268.0f);
    r->arb.setWindow(40.0f, 240.0f, 268.0f);
    r->arb.setInputLimits(1000.0f, 20000.0f, 2e7f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 50.0f));
    r->run(1'500'000);
    return r;
}

// The plan's velocity through the stream's middle: from its third knot to
// its second-to-last, past the start from rest and before the end.
struct Through {
    float at_knot = 1e9f;   // the slowest at a knot's time
    float least   = 1e9f;   // the slowest anywhere
    float most    = 0.0f;
};

// `knots` free same-direction segments from 50 mm, one per bundle, each sent
// 125 ms before its start, with expect_us as given; then `tail_us` more.
// at_last() runs right after the last submit.
Through streamUp(Rig& r, int knots, uint32_t expect_us, uint64_t tail_us,
                 const std::function<void()>& at_last = nullptr) {
    Through th;
    const uint64_t t0 = g_now_us + 200'000;
    const uint64_t from = t0 + 3 * kSpanUs, to = t0 + uint64_t(knots - 1) * kSpanUs;
    auto tick = [&] {
        r.run(1000);
        if (g_now_us < from || g_now_us > to) return;
        const float v = r.census().velocity_mm_s;
        if ((g_now_us - t0) % kSpanUs == 0) th.at_knot = std::fmin(th.at_knot, v);
        th.least = std::fmin(th.least, v);
        th.most = std::fmax(th.most, v);
    };
    int next = 0;
    while (next < knots) {
        const uint64_t start = t0 + uint64_t(next) * kSpanUs;
        if (start > g_now_us + 125'000) {
            tick();
            continue;
        }
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = 50.0f + kStepMm * float(next + 1);
        in.duration_us = kSpanUs;
        in.anchor_us = start;
        in.supersede = true;
        in.expect_us = expect_us;
        REQUIRE(r.arb.accept(in, g_now_us));
        if (++next == knots && at_last) at_last();
    }
    for (uint64_t t = 0; t < tail_us; t += 1000) tick();
    return th;
}

}  // namespace

TEST_CASE("expect: free same-direction knots streamed 125 ms ahead pass at chord speed; without it the stream surges and sags") {
    constexpr int kKnots = 12;
    Through with, without;
    {
        auto r = streamRig();
        with = streamUp(*r, kKnots, kQuietUs, 1'000'000);
        r->arb.drainAnomalies();
        const MotionCensus c = r->census();
        CHECK(c.rejected == 0);
        CHECK(c.anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)] == 0);
    }
    {
        auto r = streamRig();
        without = streamUp(*r, kKnots, 0, 1'000'000);
    }
    MESSAGE("with expect: ", with.at_knot / kChord, " of the chord at the slowest knot, ", with.least / kChord, "..",
            with.most / kChord, " between; without: ", without.at_knot / kChord, ", ", without.least / kChord, "..",
            without.most / kChord);
    CHECK(with.at_knot >= 0.95f * kChord);
    CHECK(with.least >= 0.95f * kChord);
    CHECK(with.most <= 1.05f * kChord);
    CHECK(without.least < 0.95f * kChord);
}

TEST_CASE("expect: the quiet release with the last knot pending re-solves it to land at rest, never braked past") {
    constexpr int kKnots = 8;
    const float last = 50.0f + kStepMm * float(kKnots);
    auto r = streamRig();
    // A session dropping mid-stream: the hub releases the stream while its
    // last segment is still ahead.
    streamUp(*r, kKnots, kQuietUs, 1'500'000, [&] {
        CHECK(r->arb.expectUntil() == g_now_us + kQuietUs);
        r->arb.releaseRail(MotionSource::Stream);
    });
    CHECK(r->arb.expectUntil() == 0);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.busy);
    CHECK(std::fabs(c.plan_mm - last) <= kKnotTol);
    CHECK(std::fabs(c.position_mm - last) <= kKnotTol);

    // The same stream simply ending: its last knot is passed moving and the
    // engine's brake stops past it; the release comes after it played out.
    auto s = streamRig();
    streamUp(*s, kKnots, kQuietUs, 1'500'000);
    MESSAGE("a stream that ends before its release rests ", s->census().plan_mm - last, " mm past its last knot");
    s->arb.releaseRail(MotionSource::Stream);
    s->run(1000);
    CHECK(s->arb.expectUntil() == 0);
}

TEST_CASE("expect: a free knot after a span longer than the quiet window still passes moving (bd val-t1y8)") {
    // Same-direction spans, the middle one 600 ms (over the 500 ms window),
    // each sent 125 ms ahead of its start. The expectation counted from
    // arrival ends before the long span's knot; the successor arriving a lead
    // ahead of it re-solves the knot through, so senders declare no rest
    // before a long span.
    constexpr std::array<uint32_t, 5> kSpans = {100'000, 100'000, 600'000, 100'000, 100'000};
    auto r = streamRig();
    const uint64_t t0 = g_now_us + 200'000;
    uint64_t start = t0, knot_us = 0;
    float target = 50.0f, at_knot = -1.0f;
    size_t next = 0;
    while (g_now_us < t0 + 1'500'000) {
        if (next < kSpans.size() && start <= g_now_us + 125'000) {
            target += kStepMm * float(kSpans[next]) / float(kSpanUs);
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = target;
            in.duration_us = kSpans[next];
            in.anchor_us = start;
            in.supersede = true;
            in.expect_us = kQuietUs;
            REQUIRE(r->arb.accept(in, g_now_us));
            if (next == 2) knot_us = start + kSpans[next];
            start += kSpans[next++];
            continue;
        }
        r->run(1000);
        if (g_now_us == knot_us) at_knot = r->census().velocity_mm_s;
    }
    MESSAGE("at the long span's knot: ", at_knot / kChord, " of the chord");
    CHECK(at_knot >= 0.8f * kChord);
    CHECK(r->census().rejected == 0);
}

TEST_CASE("expect: PAUSE, ESTOP, a jog and a sample end it; a Stream segment without expect_us sets none") {
    auto streaming = [](Rig& r) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = 120.0f;
        in.duration_us = 400'000;
        in.expect_us = kQuietUs;
        REQUIRE(r.arb.accept(in, g_now_us));
        r.run(50'000);
        REQUIRE(r.arb.expectUntil() != 0);
    };
    {
        auto r = streamRig();
        streaming(*r);
        r->arb.pause(true);
        r->run(1000);
        CHECK(r->arb.expectUntil() == 0);
    }
    {
        auto r = streamRig();
        streaming(*r);
        r->arb.estop(true);
        r->run(1000);
        CHECK(r->arb.expectUntil() == 0);
    }
    {
        auto r = streamRig();
        streaming(*r);
        REQUIRE(r->submit(MotionSource::Manual, 60.0f));
        CHECK(r->arb.expectUntil() == 0);
    }
    {
        auto r = streamRig();
        streaming(*r);
        MotionIntent in;   // a 0x2100 sample, ahead of the segment's knot
        in.source = MotionSource::Stream;
        in.target_mm = 130.0f;
        in.anchor_us = g_now_us + 400'000;
        REQUIRE(r->arb.accept(in, g_now_us));
        CHECK(r->arb.expectUntil() == 0);
    }
    {
        auto r = streamRig();
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = 120.0f;
        in.duration_us = 400'000;
        REQUIRE(r->arb.accept(in, g_now_us));
        CHECK(r->arb.expectUntil() == 0);
    }
}

// ---- the oscillator (RFC-103, SPEC 9.7, bd val-dzf) ---------------------------

namespace {

using valence::MotionOsc;

MotionOsc oscOn(float hz, float amp, float crest = 0.0f, float trough = 0.0f) {
    MotionOsc o;
    o.enabled = true;
    o.frequency_hz = hz;
    o.amplitude = amp;
    o.dwell_crest = crest;
    o.dwell_trough = trough;
    // The fixed drives: the parameters are the fields and the dwells render
    // (SPEC 9.7). The factory drive is axis, the driven mode's sine.
    o.frequency_drive.drive = valence::osc_drives::fixed;
    o.amplitude_drive.drive = valence::osc_drives::fixed;
    return o;
}

// A homed 500 mm window, the carriage at rest at `at` mm (a Stream move at
// the input set).
std::unique_ptr<Rig> restRig(float at) {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Stream, at));
    r->run(1'000'000);
    REQUIRE(r->census().position_mm == doctest::Approx(at).epsilon(1e-3));
    return r;
}

// What the steer follows each tick: the published strip at now, its first
// entry, mm.
struct Heads {
    std::vector<float> p;
    void take(const MotionArbiter& a) {
        const auto s = a.publishedStrip();
        REQUIRE(s.n != 0);
        REQUIRE(s.t0_us == g_now_us);
        p.push_back(s.p_mm[0]);
    }
};
void runHeads(Rig& r, uint64_t us, Heads& h) {
    for (uint64_t t = 0; t < us; t += 1000) {
        r.run(1000);
        h.take(r.arb);
    }
}

// Peaks of a commanded sequence by the 1 ms grid's own differences, mm.
struct GridPeaks { double v = 0, a = 0, j = 0, lo = 1e9, hi = -1e9; };
GridPeaks gridPeaks(const std::vector<float>& p) {
    GridPeaks g;
    for (size_t i = 0; i < p.size(); ++i) {
        g.lo = std::min(g.lo, double(p[i]));
        g.hi = std::max(g.hi, double(p[i]));
        if (i > 0) g.v = std::max(g.v, std::fabs(double(p[i]) - p[i - 1]) / 1e-3);
        if (i > 1) g.a = std::max(g.a, std::fabs(double(p[i]) - 2.0 * p[i - 1] + p[i - 2]) / 1e-6);
        if (i > 2) g.j = std::max(g.j, std::fabs(double(p[i]) - 3.0 * p[i - 1] + 3.0 * p[i - 2] - p[i - 3]) / 1e-9);
    }
    return g;
}
// Float rounding of a position near 500 mm in those differences: 2, 4 and 8
// half-ulps (ulp 3.05e-5 mm).
constexpr double kUlpMm = 3.05e-5;
constexpr double kFdV = 1.0 * kUlpMm / 1e-3, kFdA = 2.0 * kUlpMm / 1e-6, kFdJ = 4.0 * kUlpMm / 1e-9;

// Ticks between rising crossings of `mid`.
std::vector<size_t> crossings(const std::vector<float>& p, float mid, size_t from) {
    std::vector<size_t> up, d;
    for (size_t i = from + 1; i < p.size(); ++i) if (p[i - 1] < mid && p[i] >= mid) up.push_back(i);
    for (size_t k = 1; k < up.size(); ++k) d.push_back(up[k] - up[k - 1]);
    return d;
}

}  // namespace

// ---- a segment stream whose starts jitter by milliseconds (bd val-7t48) -------
// Phosphor's arcade: 100 ms segments capped at 250 mm/s, each submitted 60 ms
// ahead in its own bundle, end velocity free. The sender's hub clock moves each
// bundle's stamp by up to J ms (the door's CLOCK exchange error, a stretched
// timer), so a start lands up to 2J off the newest knot. Late by more than a
// tick, the hub held at v = 0 there: 350 to 550 mm/s and a piece over the ceiling
// at every hold.

namespace {

struct ArcadeRun {
    float    peak_mm_s = 0.0f;
    float    jerk_max = 0.0f;    // the plan's, second difference on the 1 ms grid
    uint32_t over = 0;           // PieceOverCeiling added
    uint32_t holds = 0;          // submits that queued a knot besides the segment's
    float    rest_mm_s = 0.0f;   // the fastest plan speed in the long gap's middle half
    float    chord_mm_s = 0.0f;  // the fastest chord between knots as the hub resolved them
    uint64_t lag_max_us = 0;     // the catch-up's lag (bd val-6ee8): 0 on a stream that never starves
};

// gap_at: the segment index the long rest precedes (-1: none); gap_us its length.
ArcadeRun arcadeRun(int64_t jit_us, bool late_only, int gap_at = -1, uint64_t gap_us = 0) {
    static constexpr float kChord[] = {100, 200, 250, 250, 250, 250, 150, 50, -50, -150, -250, -250, -250, -250, -200, -100};
    constexpr int kSegs = 48;
    constexpr uint64_t kSegUs = 100'000, kLeadUs = 60'000;
    auto r = rig();
    r->arb.forceHome(600.0f);
    r->arb.setWindow(50.0f, 550.0f, 600.0f);
    r->arb.setInputLimits(1200.0f, 100000.0f, 2e7f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 100.0f));
    r->run(2'000'000);
    r->arb.drainAnomalies();
    const MotionCensus before = r->census();
    uint32_t seed = 12345;
    auto jitter = [&]() -> int64_t {
        if (jit_us == 0) return 0;
        seed = seed * 1103515245u + 12345u;
        const int64_t u = int64_t(seed >> 8) % (2 * jit_us + 1);
        return late_only ? u / 2 : u - jit_us;
    };
    ArcadeRun out;
    float mm = 100.0f;
    uint64_t knot_us = 0;
    uint64_t start = g_now_us + kLeadUs + 10'000;   // authored, the sender's clock
    uint64_t gap_from = 0, gap_to = 0;
    float v1 = 0.0f, v2 = 0.0f;
    int n = 0, ticks = 0;
    const uint64_t end = start + kSegs * kSegUs + gap_us + 600'000;
    while (g_now_us < end) {
        while (n < kSegs) {
            const bool gap = n == gap_at;
            // A rest the sender means is scheduled as one: its segment is sent
            // when the one before it would have been, gap_us early.
            if (start > g_now_us + kLeadUs + (gap ? gap_us : 0)) break;
            if (gap) {
                gap_from = start;
                start += gap_us;
                gap_to = start;
            }
            mm += kChord[n % 16] * 0.1f;
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = mm;
            in.duration_us = uint32_t(kSegUs);
            in.anchor_us = uint64_t(int64_t(start) + jitter());
            // The jitter moved the knot: the chord the hub is asked is between
            // the stamps it resolved, never the sender's intent.
            const uint64_t at = in.anchor_us + kSegUs;
            if (knot_us > 0 && !gap)
                out.chord_mm_s = std::fmax(out.chord_mm_s, std::fabs(kChord[n % 16]) * 0.1f / (float(at - knot_us) * 1e-6f));
            knot_us = at;
            in.supersede = true;
            in.expect_us = kQuietUs;
            const size_t was = r->arb.engine().pending();
            REQUIRE(r->arb.accept(in, g_now_us));
            if (r->arb.engine().pending() > was + 1) ++out.holds;
            start += kSegUs;
            ++n;
        }
        r->run(1000);
        const float v = r->census().velocity_mm_s;
        out.peak_mm_s = std::fmax(out.peak_mm_s, std::fabs(v));
        if (++ticks > 2) out.jerk_max = std::fmax(out.jerk_max, std::fabs(v - 2.0f * v1 + v2) * 1e6f);
        v2 = v1;
        v1 = v;
        if (gap_to > 0 && g_now_us > gap_from + gap_us / 4 && g_now_us < gap_to - gap_us / 4)
            out.rest_mm_s = std::fmax(out.rest_mm_s, std::fabs(v));
        out.lag_max_us = std::max(out.lag_max_us, r->arb.catchUpLagUs());
    }
    r->arb.drainAnomalies();
    out.over = r->census().anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)] -
               before.anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)];
    return out;
}

}  // namespace

TEST_CASE("val-7t48: an arcade stream whose starts jitter 1 to 4 ms renders as one trajectory: no hold, no piece over a ceiling") {
    const ArcadeRun tiled = arcadeRun(0, false);
    MESSAGE("tiled: peak ", tiled.peak_mm_s, " mm/s over a chord of ", tiled.chord_mm_s, ", jerk ", tiled.jerk_max,
            ", over ", tiled.over);
    REQUIRE(tiled.chord_mm_s == doctest::Approx(250.0f));
    CHECK(tiled.holds == 0);
    CHECK(tiled.over == 0);
    CHECK(tiled.lag_max_us == 0);
    for (const bool late_only : {true, false}) {
        for (const int64_t j : {1000, 2000, 3000, 4000}) {
            const ArcadeRun a = arcadeRun(j, late_only);
            CAPTURE(late_only);
            CAPTURE(j);
            MESSAGE("jitter ", j, " us, late only ", late_only, ": peak ", a.peak_mm_s, " mm/s over a chord of ",
                    a.chord_mm_s, ", jerk ", a.jerk_max, ", over ", a.over, ", holds ", a.holds);
            CHECK(a.holds == 0);
            CHECK(a.over == 0);
            CHECK(a.lag_max_us == 0);   // never starved: the stamps as they came
            // A through point's curve, over the chords the jittered stamps ask:
            // 1.06 of the chord tiled, up to 1.12 on these uneven spans. A
            // v = 0 hold made both its spans rest-to-rest, 1.5 (SPEC 9.6).
            CHECK(a.peak_mm_s <= a.chord_mm_s * 1.15f);
            // Kinetic's corner ramps read up to 0.8% over jmax on the 1 ms grid.
            CHECK(a.jerk_max <= 2e7f * 1.01f);
        }
    }
}

TEST_CASE("val-7t48: a start inside the seam after a knot at rest still waits for its start") {
    auto r = rig();
    r->arb.forceHome(400.0f);
    r->run(1000);
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = 50.0f;
    in.duration_us = 200'000;
    in.anchor_us = g_now_us + valence::kSegmentSeamUs / 2;
    REQUIRE(r->arb.accept(in, g_now_us));
    r->run(valence::kSegmentSeamUs / 2 - 2000);
    CHECK(std::fabs(r->census().velocity_mm_s) < 1e-3f);
    r->run(204'000);
    CHECK(r->census().plan_mm == doctest::Approx(50.0f).epsilon(1e-4));
}

TEST_CASE("val-7t48: a gap the sender schedules still rests, jittered or not") {
    for (const int64_t j : {0, 4000}) {
        const ArcadeRun a = arcadeRun(j, false, 4, 300'000);   // mid-cruise, the knot passed at 250 mm/s
        CAPTURE(j);
        MESSAGE("long gap, jitter ", j, " us: fastest in the rest ", a.rest_mm_s, " mm/s, holds ", a.holds,
                ", over ", a.over);
        CHECK(a.holds == 1);
        CHECK(a.rest_mm_s < 1.0f);
        CHECK(a.over == 0);
    }
}

// ---- the bounded catch-up after a starvation brake (bd val-6ee8) ---------------
// The arcade stream above, tiled, with the segments from stall_at held back
// stall_us past their send and then sent at once, as the bench's WiFi delivers
// them: the timeline runs dry, the engine brakes from its last knot, and the
// late segments arrive with their stamps already due.

namespace {

struct StarveRun {
    float    peak_mm_s = 0.0f;
    float    chord_mm_s = 0.0f;   // the fastest authored chord
    uint64_t lag_max_us = 0, lag_end_us = 0;
    uint32_t settles = 0, over = 0;
    uint64_t hash = 1469598103934665603ull;   // FNV-1a over the plan velocity's bits, every tick
};

StarveRun starvedRun(int stall_at, uint64_t stall_us) {
    static constexpr float kChord[] = {100, 200, 250, 250, 250, 250, 150, 50, -50, -150, -250, -250, -250, -250, -200, -100};
    constexpr int kSegs = 48;
    constexpr uint64_t kSegUs = 100'000, kLeadUs = 60'000;
    auto r = rig();
    r->arb.forceHome(600.0f);
    r->arb.setWindow(50.0f, 550.0f, 600.0f);
    r->arb.setInputLimits(1200.0f, 100000.0f, 2e7f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 100.0f));
    r->run(2'000'000);
    r->arb.drainAnomalies();
    const MotionCensus before = r->census();
    StarveRun out;
    float mm = 100.0f;
    uint64_t start = g_now_us + kLeadUs + 10'000;
    uint64_t release = 0;
    int n = 0;
    const uint64_t end = start + kSegs * kSegUs + 3'000'000;
    while (g_now_us < end) {
        while (n < kSegs) {
            if (start > g_now_us + kLeadUs) break;
            if (n == stall_at && release == 0) release = g_now_us + stall_us;
            if (n >= stall_at && stall_at >= 0 && g_now_us < release) break;
            mm += kChord[n % 16] * 0.1f;
            out.chord_mm_s = std::fmax(out.chord_mm_s, std::fabs(kChord[n % 16]));
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = mm;
            in.duration_us = uint32_t(kSegUs);
            in.anchor_us = start;
            in.supersede = true;
            in.expect_us = kQuietUs;
            REQUIRE(r->arb.accept(in, g_now_us));
            start += kSegUs;
            ++n;
        }
        r->run(1000);
        const float v = r->census().velocity_mm_s;
        out.peak_mm_s = std::fmax(out.peak_mm_s, std::fabs(v));
        uint32_t bits;
        std::memcpy(&bits, &v, sizeof bits);
        out.hash = (out.hash ^ bits) * 1099511628211ull;
        out.lag_max_us = std::max(out.lag_max_us, r->arb.catchUpLagUs());
    }
    out.lag_end_us = r->arb.catchUpLagUs();
    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    out.settles = c.anom[size_t(kinetic2::AnomalyKind::SettleEngaged)] - before.anom[size_t(kinetic2::AnomalyKind::SettleEngaged)];
    out.over = c.anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)] - before.anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)];
    return out;
}

}  // namespace

TEST_CASE("val-6ee8: a starved arcade stream is re-timed: no catch-up past 1.11 of its own render, the lag drains to 0") {
    const StarveRun fed = starvedRun(-1, 0);
    MESSAGE("unstarved: peak ", fed.peak_mm_s, " mm/s over a chord of ", fed.chord_mm_s, ", settles ", fed.settles,
            ", lag max ", fed.lag_max_us, " us, hash ", fed.hash);
    CHECK(fed.settles <= 1);   // the stream's own end: its last knot passed moving, braked past
    CHECK(fed.lag_max_us == 0);
    for (const int at : {4, 9, 13}) {             // mid-cruise, a corner, the reversal's cruise
        for (const uint64_t stall : {120'000ull, 200'000ull, 300'000ull}) {
            const StarveRun s = starvedRun(at, stall);
            CAPTURE(at);
            CAPTURE(stall);
            MESSAGE("stall ", stall / 1000, " ms at segment ", at, ": peak ", s.peak_mm_s, " mm/s (",
                    s.peak_mm_s / s.chord_mm_s, " of the chord, ", s.peak_mm_s / fed.peak_mm_s,
                    " of the unstarved render), settles ", s.settles, ", lag max ", s.lag_max_us / 1000, " ms, end ",
                    s.lag_end_us, " us, over ", s.over);
            CHECK(s.settles > fed.settles);
            CHECK(s.lag_max_us > 0);
            CHECK(s.lag_end_us == 0);
            CHECK(s.over == 0);
            // A drained span renders at 1 / (1 - share) of its chord, the
            // through points' curve over it as unstarved; the stretched first
            // span beside drained ones adds up to 1.3% (uneven spans).
            CHECK(s.peak_mm_s <= fed.peak_mm_s / (1.0f - valence::kCatchUpShare) * 1.02f);
        }
    }
}

TEST_CASE("oscillator: boots off; enabled at rest it swings the asked amplitude about the rest, and the strip carries it") {
    auto r = restRig(250.0f);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->census().osc_amplitude == 0.0f);
    r->arb.setOscillator(oscOn(10.0f, 5.0f));   // 5 mm peak
    Heads h;
    runHeads(*r, 1'200'000, h);
    const MotionCensus c = r->census();
    CHECK(c.osc_active);
    CHECK(c.osc_amplitude == doctest::Approx(5.0f));
    CHECK((c.plan_flags & valence::plan_flags::clamped) == 0);
    CHECK_FALSE(c.busy);   // it rides the rest; it is not a plan
    // The strip ahead holds a whole period of it.
    const auto s = r->arb.publishedStrip();
    const auto [lo, hi] = std::minmax_element(s.p_mm.begin(), s.p_mm.end());
    CHECK(*lo == doctest::Approx(245.0f).epsilon(1e-4));
    CHECK(*hi == doctest::Approx(255.0f).epsilon(1e-4));
    for (const size_t d : crossings(h.p, 250.0f, 400)) CHECK(d == doctest::Approx(100).epsilon(0.011));
    // The carriage follows it.
    float plo = 1e9f, phi = -1e9f;
    for (int k = 0; k < 200; ++k) {
        r->run(1000);
        plo = std::min(plo, r->arb.positionMm());
        phi = std::max(phi, r->arb.positionMm());
    }
    CHECK(plo < 245.5f);
    CHECK(phi > 254.5f);
    const GridPeaks g = gridPeaks(h.p);
    CHECK(g.v <= DEFAULT_MAX_SPEED_MM_S + kFdV);
    CHECK(g.a <= DEFAULT_ACCEL_MM_S2 + kFdA);
    CHECK(g.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 + kFdJ);
    CHECK(r->arb.latePlans() == 0);
    CHECK(r->census().backstops == 0);
}

// Valence RFC-112 item 6: OSC_MAX_HZ is the cap the factory set still renders
// about 2 mm of peak at.
TEST_CASE("oscillator at OSC_MAX_HZ: the cap is taken, renders inside every ceiling, a period on the steer's grid") {
    auto r = restRig(250.0f);
    r->arb.setOscillator(oscOn(OSC_MAX_HZ, 5.0f));   // 5 mm asked: the ceilings shed it
    Heads h;
    runHeads(*r, 1'200'000, h);
    const MotionCensus c = r->census();
    CHECK(c.osc_active);
    MESSAGE("amplitude at ", OSC_MAX_HZ, " Hz: ", c.osc_amplitude, " mm");
    CHECK(c.osc_amplitude > 1.0f);
    CHECK(c.osc_amplitude < 5.0f);
    const GridPeaks g = gridPeaks(h.p);
    CHECK(g.v <= DEFAULT_MAX_SPEED_MM_S + kFdV);
    CHECK(g.a <= DEFAULT_ACCEL_MM_S2 + kFdA);
    CHECK(g.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 + kFdJ);
    const auto d = crossings(h.p, 250.0f, 600);
    REQUIRE(d.size() > 10);
    for (const size_t ticks : d) CHECK(double(ticks) == doctest::Approx(1000.0 / OSC_MAX_HZ).epsilon(0.04));
    CHECK(r->census().backstops == 0);
}

TEST_CASE("oscillator under planned strokes: the strip never exceeds a ceiling or leaves the window, and sheds to nothing at full speed") {
    // The same strokes with and without it: the plan is the engine's alone.
    auto play = [](bool osc, std::vector<float>* amp) {
        auto r = restRig(250.0f);
        if (osc) r->arb.setOscillator(oscOn(10.0f, 10.0f));
        const uint64_t t0 = g_now_us + 200'000;
        uint64_t at = t0;
        float target = 50.0f;
        // Four fast strokes (300 mm in 300 ms: the input set's speed), then
        // four slow ones (100 mm in a second).
        for (int k = 0; k < 8; ++k) {
            const bool fast = k < 4;
            target = fast ? (k % 2 ? 50.0f : 350.0f) : (k % 2 ? 200.0f : 300.0f);
            const uint32_t span = fast ? 300'000 : 1'000'000;
            MotionIntent seg;
            seg.source = MotionSource::Stream;
            seg.target_mm = target;
            seg.duration_us = span;
            seg.anchor_us = at;
            REQUIRE(r->arb.accept(seg, g_now_us));
            at += span;
        }
        Heads h;
        const uint64_t ticks = at - g_now_us + 600'000;
        for (uint64_t t = 0; t < ticks; t += 1000) {
            r->run(1000);
            h.take(r->arb);
            if (amp) amp->push_back(r->census().osc_amplitude);
        }
        CHECK(r->census().backstops == 0);
        return h.p;
    };
    std::vector<float> amp;
    const GridPeaks own = gridPeaks(play(false, nullptr));
    const auto sum = play(true, &amp);
    const GridPeaks g = gridPeaks(sum);
    MESSAGE("plan v ", own.v, " a ", own.a, " j ", own.j, "; with the oscillator v ", g.v, " a ", g.a, " j ", g.j);
    CHECK(g.v <= std::max(double(DEFAULT_MAX_SPEED_MM_S), own.v) + kFdV);
    CHECK(g.a <= std::max(double(DEFAULT_ACCEL_MM_S2), own.a) + kFdA);
    CHECK(g.j <= std::max(double(DEFAULT_INPUT_MAX_JERK_MM_S3), own.j) + kFdJ);
    CHECK(g.lo >= 0.0);
    CHECK(g.hi <= 500.0);
    // Mid-way through the 300 mm strokes the plan cruises at the input set's
    // speed: less than a step of the oscillation is left. The slow ones keep
    // part of it.
    for (const size_t mid : {200 + 450, 200 + 750, 200 + 1050}) CHECK(amp[mid] < valence::kMmPerStep);
    REQUIRE(amp.size() > 200 + 5000);
    CHECK(*std::max_element(amp.begin() + 200 + 1400, amp.begin() + 200 + 5000) > 1.0f);
}

// SPEC 9.7 driven parameters on Kinetic's driven mode (bd val-o9r).
TEST_CASE("oscillator drives: an osc-drive stream sweeping frequency moves it continuously inside every ceiling, osc.enabled off; silence fades it to rest") {
    auto r = restRig(250.0f);
    MotionOsc o = oscOn(1.0f, 0.5f);
    o.enabled = false;   // the stream renders it (bd val-o9r (b))
    o.frequency_drive = {.drive = valence::osc_drives::axis, .out_max = OSC_MAX_HZ};
    o.amplitude_drive = {.drive = valence::osc_drives::axis, .out_max = 10.0f};
    r->arb.setOscillator(o);
    // A player at 50 Hz, leading by the grant's schedule latency: amplitude
    // 0.5 of 10 mm, frequency 5 .. 20 Hz over two seconds.
    Heads h;
    const uint64_t t0 = g_now_us;
    for (uint64_t t = 0; t < 2'000'000; t += 20'000) {
        const float f = (5.0f + 15.0f * float(t) / 2e6f) / OSC_MAX_HZ;
        r->arb.postOscDrive(0.5f, f, g_now_us + valence::kOscDriveLeadUs);
        for (int k = 0; k < 20; ++k) {
            r->run(1000);
            h.take(r->arb);
        }
    }
    const MotionCensus c = r->census();
    CHECK(c.osc_active);
    CHECK(c.osc_amplitude == doctest::Approx(5.0f).epsilon(0.02));
    // The period shortens as the frequency rises: early crossings 5 Hz-ish,
    // late ones near the asked 20 Hz minus the lead.
    const auto d = crossings(h.p, 250.0f, 400);
    REQUIRE(d.size() > 10);
    CHECK(d.front() > d.back());
    CHECK(double(d.back()) == doctest::Approx(1000.0 / (5.0 + 15.0 * (2e6 - valence::kOscDriveLeadUs) / 2e6)).epsilon(0.1));
    const GridPeaks g = gridPeaks(h.p);
    CHECK(g.v <= DEFAULT_MAX_SPEED_MM_S + kFdV);
    CHECK(g.a <= DEFAULT_ACCEL_MM_S2 + kFdA);
    CHECK(g.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 + kFdJ);
    CHECK(r->arb.oscDriveDropped() == 0);
    (void)t0;

    // Silence: nothing is asked past stream_quiet_release_ms, it fades to rest.
    const size_t quiet = h.p.size();
    runHeads(*r, uint64_t(valence::limits::stream_quiet_release_ms) * 1000u + valence::kOscDriveLeadUs + 400'000, h);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->census().osc_amplitude == 0.0f);
    CHECK(r->census().backstops == 0);
    const GridPeaks q = gridPeaks(std::vector<float>(h.p.begin() + long(quiet), h.p.end()));
    CHECK(q.v <= DEFAULT_MAX_SPEED_MM_S + kFdV);
    CHECK(q.a <= DEFAULT_ACCEL_MM_S2 + kFdA);
    CHECK(q.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 + kFdJ);
    const auto s = r->arb.publishedStrip();
    for (const float p : s.p_mm) CHECK(p == doctest::Approx(250.0f).epsilon(1e-6));
}

// bd val-o9r (a), ahead of the pinned SPEC 9.7: with no live stream an axis
// drive is exactly fixed, so the factory drives oscillate by hand.
TEST_CASE("oscillator drives: the factory axis drives with no stream oscillate by hand at the fields, inside every ceiling") {
    auto r = restRig(250.0f);
    MotionOsc o;   // the factory drives, both axis
    o.enabled = true;
    o.frequency_hz = 10.0f;
    o.amplitude = 5.0f;   // mm, peak
    r->arb.setOscillator(o);
    Heads h;
    runHeads(*r, 1'200'000, h);
    const MotionCensus c = r->census();
    CHECK(c.osc_active);
    CHECK(c.osc_amplitude == doctest::Approx(5.0f).epsilon(0.02));
    const auto d = crossings(h.p, 250.0f, 500);
    REQUIRE(d.size() > 4);
    for (const size_t ticks : d) CHECK(ticks == doctest::Approx(100).epsilon(0.02));
    const GridPeaks g = gridPeaks(h.p);
    CHECK(g.v <= DEFAULT_MAX_SPEED_MM_S + kFdV);
    CHECK(g.a <= DEFAULT_ACCEL_MM_S2 + kFdA);
    CHECK(g.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 + kFdJ);
    CHECK(g.lo >= 245.0 - 0.05);
    CHECK(g.hi <= 255.0 + 0.05);
    CHECK(r->arb.oscDriveDropped() == 0);
    CHECK(c.backstops == 0);
    // A hand change takes: 4 Hz.
    o.frequency_hz = 4.0f;
    r->arb.setOscillator(o);
    runHeads(*r, 1'500'000, h);
    for (const size_t ticks : crossings(h.p, 250.0f, h.p.size() - 700)) CHECK(ticks == doctest::Approx(250).epsilon(0.02));
    // Disabled, it fades to rest.
    o.enabled = false;
    r->arb.setOscillator(o);
    r->run(400'000);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->census().osc_amplitude == 0.0f);
}

// Shape statistics over the heads from `from`, about `mid`, at amplitude `amp`
// mm: the share of ticks within a tenth of the peak, and the share of moving
// ticks that rise.
struct ShapeStats { double nearPeak = 0, rising = 0; };
ShapeStats shapeStats(const std::vector<float>& p, size_t from, float mid, float amp) {
    size_t atPeak = 0, up = 0, moving = 0;
    for (size_t i = from; i < p.size(); ++i) {
        if (std::fabs(p[i] - mid) > 0.9f * amp) ++atPeak;
        if (i > from && std::fabs(p[i] - p[i - 1]) > 1e-4f) {
            ++moving;
            if (p[i] > p[i - 1]) ++up;
        }
    }
    ShapeStats s;
    s.nearPeak = double(atPeak) / double(p.size() - from);
    s.rising = moving ? double(up) / double(moving) : 0.0;
    return s;
}

// bd val-o9r, RFC-110 items 1 and 3: a stream over a hand dwelled sine
// switches the stage to the driven sine, no dwells, through rest, and quiet,
// back to the dwelled sine through rest.
TEST_CASE("oscillator drives: a stream over a hand dwelled sine fades through rest to the driven sine, and quiet back to the dwells") {
    auto r = restRig(250.0f);
    MotionOsc o;
    o.enabled = true;
    o.frequency_hz = 10.0f;
    o.amplitude = 2.0f;   // 2 mm by hand, a cycle held at each extreme
    o.dwell_crest = 1.0f;
    o.dwell_trough = 1.0f;
    o.amplitude_drive.out_max = 10.0f;
    r->arb.setOscillator(o);
    Heads h;
    runHeads(*r, 1'500'000, h);
    REQUIRE(r->census().osc_amplitude == doctest::Approx(2.0f).epsilon(0.02));
    const ShapeStats held = shapeStats(h.p, 700, 250.0f, 2.0f);
    MESSAGE("dwelled: near the peak ", held.nearPeak);
    CHECK(held.nearPeak > 0.6);   // a sine spends 0.29 there
    for (const size_t ticks : crossings(h.p, 250.0f, 700)) CHECK(ticks == doctest::Approx(300).epsilon(0.02));
    // A player at 50 Hz for 1.5 s: 5 mm at 10 Hz.
    std::vector<float> amp;
    for (uint64_t t = 0; t < 1'500'000; t += 20'000) {
        r->arb.postOscDrive(0.5f, 10.0f / OSC_MAX_HZ, g_now_us + valence::kOscDriveLeadUs);
        for (int k = 0; k < 20; ++k) {
            r->run(1000);
            h.take(r->arb);
            amp.push_back(r->census().osc_amplitude);
        }
    }
    CHECK(r->census().osc_stream_live);
    // Through rest: the dwelled sine fades out before the driven one fades in.
    CHECK(*std::min_element(amp.begin(), amp.begin() + 400) == 0.0f);
    CHECK(r->census().osc_amplitude == doctest::Approx(5.0f).epsilon(0.02));
    const ShapeStats sine = shapeStats(h.p, h.p.size() - 500, 250.0f, 5.0f);
    MESSAGE("driven: near the peak ", sine.nearPeak);
    CHECK(sine.nearPeak < 0.4);
    for (const size_t ticks : crossings(h.p, 250.0f, h.p.size() - 500)) CHECK(ticks == doctest::Approx(100).epsilon(0.02));
    // Quiet: rest, then the hand dwells again.
    amp.clear();
    const uint64_t back = uint64_t(valence::limits::stream_quiet_release_ms) * 1000u + valence::kOscDriveLeadUs + 1'200'000;
    for (uint64_t t = 0; t < back; t += 1000) {
        r->run(1000);
        h.take(r->arb);
        amp.push_back(r->census().osc_amplitude);
    }
    CHECK_FALSE(r->census().osc_stream_live);
    CHECK(*std::min_element(amp.begin(), amp.end()) == 0.0f);
    CHECK(r->census().osc_amplitude == doctest::Approx(2.0f).epsilon(0.02));
    CHECK(shapeStats(h.p, h.p.size() - 600, 250.0f, 2.0f).nearPeak > 0.6);
    for (const size_t ticks : crossings(h.p, 250.0f, h.p.size() - 600)) CHECK(ticks == doctest::Approx(300).epsilon(0.02));
    const GridPeaks g = gridPeaks(h.p);
    CHECK(g.v <= DEFAULT_MAX_SPEED_MM_S + kFdV);
    CHECK(g.a <= DEFAULT_ACCEL_MM_S2 + kFdA);
    CHECK(g.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 + kFdJ);
    CHECK(r->arb.oscDriveDropped() == 0);
    CHECK(r->census().backstops == 0);
}

// bd val-o9r (b): the stream renders it as the hand would, under the same
// latches.
TEST_CASE("oscillator drives: a live stream never lifts PAUSE or ESTOP") {
    auto r = restRig(250.0f);
    MotionOsc o;   // off, the factory drives
    o.amplitude_drive.out_max = 10.0f;
    r->arb.setOscillator(o);
    auto play = [&](uint64_t us) {
        for (uint64_t t = 0; t < us; t += 20'000) {
            r->arb.postOscDrive(0.5f, 10.0f / OSC_MAX_HZ, g_now_us + valence::kOscDriveLeadUs);
            r->run(20'000);
        }
    };
    play(800'000);
    REQUIRE(r->census().osc_active);
    r->arb.pause(true);
    r->run(1000);
    CHECK_FALSE(r->census().osc_active);
    play(400'000);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->census().osc_amplitude == 0.0f);
    r->arb.pause(false);
    play(800'000);
    CHECK(r->census().osc_active);
    r->arb.estop(true);
    r->run(1000);
    CHECK_FALSE(r->census().osc_active);
    play(400'000);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->census().osc_amplitude == 0.0f);
}

TEST_CASE("oscillator drives: speed drives the amplitude from the plan it rides; fixed takes the field again") {
    auto r = restRig(250.0f);
    MotionOsc o = oscOn(10.0f, 2.0f);
    // Faster plan, less oscillation: 0 mm/s gives 5 mm, 200 mm/s and up 0;
    // the frequency stays its field (10 Hz).
    o.amplitude_drive = {.drive = valence::osc_drives::speed, .in_min = 0.0f, .in_max = 200.0f,
                         .out_min = 5.0f, .out_max = 0.0f};
    r->arb.setOscillator(o);
    Heads h;
    runHeads(*r, 800'000, h);
    CHECK(r->census().osc_amplitude == doctest::Approx(5.0f).epsilon(0.02));
    for (const size_t d : crossings(h.p, 250.0f, 500)) CHECK(d == doctest::Approx(100).epsilon(0.02));
    CHECK(r->arb.oscDriveDropped() == 0);
    o.amplitude_drive.drive = valence::osc_drives::fixed;
    r->arb.setOscillator(o);
    runHeads(*r, 1'000'000, h);
    CHECK(r->census().osc_amplitude == doctest::Approx(2.0f).epsilon(0.02));
}

TEST_CASE("oscillator: dwells stretch its period; a trough dwell holds the sine low, a pulse") {
    {
        auto r = restRig(250.0f);
        r->arb.setOscillator(oscOn(4.0f, 5.0f, 0.3f, 0.0f));
        Heads h;
        runHeads(*r, 2'400'000, h);
        for (const size_t d : crossings(h.p, 250.0f, 600)) CHECK(d == doctest::Approx(325).epsilon(0.01));
    }
    {
        auto r = restRig(250.0f);
        r->arb.setOscillator(oscOn(5.0f, 1.0f, 0.0f, 1.0f));
        Heads h;
        runHeads(*r, 3'000'000, h);
        size_t up = 0;
        for (size_t i = 800; i < h.p.size(); ++i) if (h.p[i] > 250.0f) ++up;
        CHECK(float(up) / float(h.p.size() - 800) == doctest::Approx(0.25f).epsilon(0.04));
        for (const size_t d : crossings(h.p, 250.0f, 800)) CHECK(d == doctest::Approx(400).epsilon(0.01));
    }
}

// Valence RFC-112 item 2: a swing wider than the room narrows about the
// planned position, never shifts to fit; amplitude_effective reports it.
TEST_CASE("oscillator: the window edge narrows the swing about the rest, never moves its center, and the clamped flag says so") {
    auto r = restRig(10.0f);
    r->arb.setOscillator(oscOn(5.0f, OSC_MAX_AMPLITUDE_MM));   // 20 mm asked, 10 mm to the edge
    Heads h;
    runHeads(*r, 1'500'000, h);
    const MotionCensus c = r->census();
    CHECK(c.osc_amplitude <= 10.0f);
    CHECK(c.osc_amplitude > 8.75f);
    CHECK((c.plan_flags & valence::plan_flags::clamped) != 0);
    CHECK(gridPeaks(h.p).lo >= 0.0);
    const GridPeaks g = gridPeaks(std::vector<float>(h.p.end() - 400, h.p.end()));
    CHECK((g.lo + g.hi) / 2.0 == doctest::Approx(10.0).epsilon(0.01));
    CHECK((g.hi - g.lo) / 2.0 == doctest::Approx(c.osc_amplitude).epsilon(0.01));
    CHECK(c.backstops == 0);
}

// Valence RFC-112: the written amplitude is static. A window edge drawn
// inside the swing narrows it about the rest; the room given back plays
// the written millimeters again, never a share of either window.
TEST_CASE("oscillator: a window edge drawn into the swing narrows it about the rest, and the room given back restores the written mm") {
    auto r = restRig(250.0f);
    r->arb.setOscillator(oscOn(10.0f, 5.0f));
    r->run(600'000);
    REQUIRE(r->census().osc_amplitude == doctest::Approx(5.0f));
    r->arb.setWindow(247.0f, 450.0f, 500.0f);   // 3 mm of room below the rest
    Heads h;
    runHeads(*r, 600'000, h);
    MotionCensus c = r->census();
    CHECK(c.osc_active);
    CHECK(c.osc_amplitude == doctest::Approx(3.0f).epsilon(0.01));
    CHECK((c.plan_flags & valence::plan_flags::clamped) != 0);
    const GridPeaks g = gridPeaks(std::vector<float>(h.p.end() - 300, h.p.end()));
    CHECK(g.lo >= 247.0 - 1e-3);
    CHECK((g.lo + g.hi) / 2.0 == doctest::Approx(250.0).epsilon(1e-4));
    r->arb.setWindow(0.0f, 500.0f, 500.0f);
    runHeads(*r, 600'000, h);
    c = r->census();
    CHECK(c.osc_amplitude == doctest::Approx(5.0f));
    CHECK((c.plan_flags & valence::plan_flags::clamped) == 0);
    const GridPeaks back = gridPeaks(std::vector<float>(h.p.end() - 300, h.p.end()));
    CHECK(back.lo == doctest::Approx(245.0).epsilon(2e-4));
    CHECK(back.hi == doctest::Approx(255.0).epsilon(2e-4));
}

TEST_CASE("oscillator: PAUSE fades it out through the strip's connector; resume restarts it at the trough; ESTOP and disable stop it") {
    auto r = restRig(250.0f);
    r->arb.setOscillator(oscOn(8.0f, 5.0f));
    r->run(700'000);
    REQUIRE(r->census().osc_active);
    r->arb.pause(true);
    r->run(1000);
    MotionCensus c = r->census();
    CHECK_FALSE(c.osc_active);
    CHECK(c.osc_amplitude == 0.0f);
    // The strip carries the fade, inside every ceiling, and ends at the rest.
    auto s = r->arb.publishedStrip();
    CHECK(s.p_mm.back() == doctest::Approx(250.0f).epsilon(1e-6));
    const GridPeaks fade = gridPeaks(std::vector<float>(s.p_mm.begin(), s.p_mm.end()));
    CHECK(fade.a <= DEFAULT_ACCEL_MM_S2 * 1.02 + kFdA);
    CHECK(fade.j <= DEFAULT_INPUT_MAX_JERK_MM_S3 * 1.02 + kFdJ);
    CHECK(r->arb.latePlans() == 0);   // the cut is not a late plan
    r->run(300'000);
    CHECK(r->arb.positionMm() == doctest::Approx(250.0f).epsilon(2e-4));
    // Resume: from the trough, down first.
    r->arb.pause(false);
    Heads h;
    runHeads(*r, 50'000, h);
    size_t first = 0;
    while (first < h.p.size() && h.p[first] == h.p[0]) ++first;
    REQUIRE(first < h.p.size());
    CHECK(h.p[first] < 250.0f);
    r->run(700'000);
    CHECK(r->census().osc_active);
    // ESTOP stops it with the plan; the release lands in PAUSE, still off.
    r->arb.estop(true);
    r->run(1000);
    CHECK_FALSE(r->census().osc_active);
    r->arb.estop(false);
    r->arb.forceHome(500.0f);
    r->run(100'000);
    CHECK_FALSE(r->census().osc_active);
    // Disabled, it fades out within one fade.
    r->arb.pause(false);
    REQUIRE(r->submit(MotionSource::Stream, 250.0f));
    r->run(1'000'000);
    REQUIRE(r->census().osc_active);
    MotionOsc off = oscOn(8.0f, 5.0f);
    off.enabled = false;
    r->arb.setOscillator(off);
    r->run(160'000);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->census().osc_amplitude == 0.0f);
}

// Valence RFC-112: the amplitude is a length. A window a fifth the size, the
// rest with room to spare, plays the same 5 mm every tick through the write;
// as a share it would have shrunk to 1 mm.
TEST_CASE("oscillator: a window write while it rides the rest neither stops, steps nor resizes it") {
    auto r = restRig(250.0f);
    r->arb.setOscillator(oscOn(10.0f, 5.0f));
    Heads h;
    runHeads(*r, 600'000, h);
    r->arb.setWindow(200.0f, 300.0f, 500.0f);
    std::vector<float> amp;
    for (uint64_t t = 0; t < 600'000; t += 1000) {
        r->run(1000);
        h.take(r->arb);
        amp.push_back(r->census().osc_amplitude);
    }
    CHECK(r->census().osc_active);
    CHECK(r->arb.latePlans() == 0);
    const auto [alo, ahi] = std::minmax_element(amp.begin(), amp.end());
    CHECK(*alo == doctest::Approx(5.0f));
    CHECK(*ahi == doctest::Approx(5.0f));
    const GridPeaks g = gridPeaks(std::vector<float>(h.p.begin() + 600, h.p.end()));
    CHECK(g.lo == doctest::Approx(245.0).epsilon(2e-4));
    CHECK(g.hi == doctest::Approx(255.0).epsilon(2e-4));
    // The step at the write is the oscillation's own, never more: one tick of
    // its peak speed (2 pi f A).
    double step = 0.0;
    for (size_t i = 590; i < 620; ++i) step = std::max(step, std::fabs(double(h.p[i]) - h.p[i - 1]));
    CHECK(step <= 2.0 * 3.1416 * 10.0 * 5.0 * 1e-3 * 1.05);
    CHECK(r->census().backstops == 0);
}

// Valence RFC-112 item 3: V8 is a norm on the stream and the card's out
// bounds make it millimeters, so 0.5 of the factory 20 mm plays 10 mm on
// every window, through a window write while it streams.
TEST_CASE("oscillator drives: V8 maps through the card's mm, the same swing before and after a window write") {
    auto r = restRig(250.0f);
    MotionOsc o;   // the factory card: both drives axis, V8 onto 0 .. 20 mm, V9 onto 0 .. OSC_MAX_HZ
    REQUIRE(o.amplitude_drive.out_min == 0.0f);
    REQUIRE(o.amplitude_drive.out_max == 20.0f);
    r->arb.setOscillator(o);
    Heads h;
    std::vector<float> amp;
    auto play = [&](uint64_t us) {
        for (uint64_t t = 0; t < us; t += 20'000) {
            r->arb.postOscDrive(0.5f, 5.0f / OSC_MAX_HZ, g_now_us + valence::kOscDriveLeadUs);   // V8 50, 5 Hz
            for (int k = 0; k < 20; ++k) {
                r->run(1000);
                h.take(r->arb);
                amp.push_back(r->census().osc_amplitude);
            }
        }
    };
    play(1'000'000);
    REQUIRE(r->census().osc_stream_live);
    CHECK(r->census().osc_amplitude == doctest::Approx(10.0f).epsilon(0.01));
    GridPeaks g = gridPeaks(std::vector<float>(h.p.end() - 400, h.p.end()));
    CHECK(g.lo == doctest::Approx(240.0).epsilon(1e-3));
    CHECK(g.hi == doctest::Approx(260.0).epsilon(1e-3));
    r->arb.setWindow(200.0f, 300.0f, 500.0f);
    amp.clear();
    play(1'000'000);
    const auto [alo, ahi] = std::minmax_element(amp.begin(), amp.end());
    CHECK(*alo == doctest::Approx(10.0f).epsilon(0.01));
    CHECK(*ahi == doctest::Approx(10.0f).epsilon(0.01));
    g = gridPeaks(std::vector<float>(h.p.end() - 400, h.p.end()));
    CHECK(g.lo == doctest::Approx(240.0).epsilon(1e-3));
    CHECK(g.hi == doctest::Approx(260.0).epsilon(1e-3));
    CHECK(r->arb.oscDriveDropped() == 0);
    CHECK(r->census().backstops == 0);
}

// bd val-hnq: a half-stroke timed shorter than the input ceilings render kept
// its deadline and was trimmed toward its start. In a 5 mm window that was
// every other stroke, one per tick, with the carriage all but still; under a
// ceiling override the generator must time to the override, not the config.
TEST_CASE("generators in a narrow window: every half-stroke renders whole at the stroke rate, nothing trimmed (val-hnq)") {
    struct Case {
        const char* name;
        bool adv;
        float hi;            // the window is 100..hi mm
        float vmax_ovr;      // normalized overrides, 0 = the mm set
        float amax_ovr;
        int min_plans;       // over 2 s
        int max_plans;
    };
    const Case cases[] = {
        {"classic, 5 mm", false, 105.0f, 0.0f, 0.0f, 50, 200},
        {"advanced, 5 mm", true, 105.0f, 0.0f, 0.0f, 50, 200},
        {"classic, 20 mm under a 40 mm/s, 1000 mm/s^2 override", false, 120.0f, 2.0f, 50.0f, 4, 60},
    };
    auto classic = std::make_unique<ClassicGenerator>();
    auto advanced = std::make_unique<AdvancedGenerator>();
    for (const Case& k : cases) {
        const std::string name = k.name;
        CAPTURE(name);
        auto r = rig();
        r->arb.forceHome(500.0f);
        r->arb.setWindow(100.0f, k.hi, 500.0f);
        valence::MotionTuning tu = valence::motionDefaultTuning();
        tu.vmax_ovr = k.vmax_ovr;
        tu.amax_ovr = k.amax_ovr;
        r->arb.applyTuning(tu);
        r->run(1000);
        PatternSettings s;
        s.frame = {100.0f, k.hi, DEFAULT_MAX_SPEED_MM_S, DEFAULT_ACCEL_MM_S2};
        if (k.adv) {
            // 0.75 mm strokes at full master speed.
            s.adv_running = true;
            s.ap.master.set(100);
            s.ap.setBase(advpat::DEPTH_MAX, 15);
            s.ap.setBase(advpat::DEPTH_MIN, 0);
        } else {
            // The soak's probe: Teasing Pounding to 15 % depth at 73 % speed.
            s.running = true;
            s.setPattern(1);
            s.speed = 73.0f;
            s.depth = 15.0f;
            s.stroke = 71.0f;
        }
        const float stroke_mm = 0.15f * (k.hi - 100.0f);
        PatternEngine& gen = k.adv ? static_cast<PatternEngine&>(*advanced) : *classic;
        REQUIRE(r->arb.acquireRail(k.adv ? MotionSource::Advanced : MotionSource::Pattern));
        gen.apply(s);
        for (int i = 0; i < 2000; ++i) generatorPass(*r, gen, nullptr);   // into the window
        r->arb.drainAnomalies();
        const MotionCensus c0 = r->census();
        float lo = 1e9f, hi = -1e9f;
        for (int i = 0; i < 2000; ++i) {
            generatorPass(*r, gen, nullptr);
            r->arb.drainAnomalies();
            lo = std::min(lo, r->census().position_mm);
            hi = std::max(hi, r->census().position_mm);
        }
        const MotionCensus c = r->census();
        CHECK(c.anomalies == c0.anomalies);
        // The stroke rate, never the tick's: 2 s at 200 plans a second was the bug.
        CHECK(int(c.plans - c0.plans) >= k.min_plans);
        CHECK(int(c.plans - c0.plans) <= k.max_plans);
        // The whole stroke, both ends.
        CHECK(lo <= 100.05f);
        CHECK(hi >= 100.0f + stroke_mm - 0.05f);
        gen.apply(PatternSettings{});
    }
}

// bd val-ku3: an anomaly leaves the engine once, counted for 0x1111 and handed
// on for 0x4100 with its target in the client frame, mm (RFC-122): a window
// off the rail's ends proves it is never window units.
TEST_CASE("popAnomaly: each anomaly is counted as it leaves, its target in the flipped client's frame") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->arb.setWindow(50.0f, 450.0f, 500.0f);
    r->run(1000);
    r->arb.setFlipped(true);
    r->run(1000);
    REQUIRE(r->arb.acquireRail(MotionSource::Pattern));
    // 100 mm in 5 ms: no ceiling renders it, so the knot is trimmed.
    REQUIRE(r->arb.accept(MotionIntent{MotionSource::Pattern, 100.0f, 5000}, g_now_us));
    r->run(20'000);
    const uint32_t before = r->census().anomalies;
    MotionAnomaly a;
    REQUIRE(r->arb.popAnomaly(a));
    CHECK(a.kind == uint8_t(kinetic2::AnomalyKind::KnotTrimmed));
    CHECK(a.target == doctest::Approx(100.0f));   // client mm: 400 mm in the engine's physical frame
    CHECK(r->census().anomalies == before + 1);
    CHECK(r->census().anom[a.kind] >= 1);
    r->arb.drainAnomalies();
    CHECK_FALSE(r->arb.popAnomaly(a));
}

// ---- the brake tail and the handover (bd val-cy1g, val-xfy2) ------------------
// What the drive receives is the steered velocity, one word per tick: its
// change per tick is the acceleration the LP core renders and the change of
// that the jerk. Every case below holds both to the set the plan renders
// under, through the event that used to step it.

namespace {

struct SteerKin {
    std::vector<double> v;
    void take(const TestEmitter& e) { v.push_back(steeredMmS(e)); }
    double vMax() const {
        double m = 0.0;
        for (const double x : v) m = std::max(m, std::fabs(x));
        return m;
    }
    double aMax() const {
        double m = 0.0;
        for (size_t i = 1; i < v.size(); ++i) m = std::max(m, std::fabs(v[i] - v[i - 1]) / 1e-3);
        return m;
    }
    double jMax() const {
        double m = 0.0;
        for (size_t i = 2; i < v.size(); ++i) m = std::max(m, std::fabs(v[i] - 2.0 * v[i - 1] + v[i - 2]) / 1e-6);
        return m;
    }
};

// The ceilings with the float rounding of a strip position near 500 mm in
// the tick's differences (TestEmitter's steering word adds less).
void checkKin(const SteerKin& k, double vmax, double amax, double jmax) {
    MESSAGE("peaks: ", k.vMax(), " mm/s, ", k.aMax(), " mm/s^2, ", k.jMax(), " mm/s^3 over ", k.v.size(), " ticks");
    CHECK(k.vMax() <= vmax * 1.01 + 1.0);
    CHECK(k.aMax() <= amax * 1.05 + 100.0);
    CHECK(k.jMax() <= jmax * 1.05 + 2e5);
}

constexpr double kInV = DEFAULT_MAX_SPEED_MM_S;
constexpr double kInA = DEFAULT_ACCEL_MM_S2;
constexpr double kInJ = DEFAULT_INPUT_MAX_JERK_MM_S3;

}  // namespace

TEST_CASE("brake tail: a planner silent past the strip's end mid-stroke stops inside every ceiling, and the next plan joins without a burst") {
    auto r = movingRig(400.0f, 1'000'000, 300'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 200.0);
    SteerKin stop;
    stop.take(r->emitter);
    for (int k = 0; k < 400; ++k) {
        elapse(*r);
        steerOnly(*r);
        stop.take(r->emitter);
    }
    CHECK(r->arb.plannerStalls() == 1);
    CHECK(stop.v.back() == 0.0);
    checkKin(stop, kInV, kInA, kInJ);
    const float rest = r->arb.positionMm();
    MESSAGE("stopped at ", rest, " mm");
    CHECK(rest >= 0.0f);
    CHECK(rest <= 500.0f);
    // The planner back: whatever it publishes joins from the rest.
    SteerKin back;
    back.v = {0.0, 0.0};
    for (int k = 0; k < 1500; ++k) {
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        back.take(r->emitter);
    }
    checkKin(back, kInV, kInA, kInJ);
    // The plan ran on 400 ms while the carriage stopped: no connector catches
    // it inside the set, so it is refused and the machine rests where the
    // tail put it, the engine with it.
    const MotionCensus c = r->census();
    CHECK_FALSE(c.busy);
    CHECK(c.plan_mm == doctest::Approx(c.position_mm).epsilon(1e-4));
    CHECK(c.position_mm == doctest::Approx(rest).epsilon(1e-4));
    CHECK(c.planner_stalls == 1);
    CHECK(c.plans_refused == 1);
    CHECK(c.late_plans == 0);
    // The next intent plans from that rest.
    REQUIRE(r->submit(MotionSource::Stream, 300.0f));
    SteerKin next;
    next.v = {0.0, 0.0};
    for (int k = 0; k < 1500; ++k) {
        r->run(1000);
        next.take(r->emitter);
    }
    checkKin(next, kInV, kInA, kInJ);
    CHECK(r->census().position_mm == doctest::Approx(300.0f).epsilon(1e-4));
}

TEST_CASE("handover: a plan landing after the steer passed its reaction horizon joins inside every ceiling, counted") {
    auto r = movingRig(100.0f, 400'000, 0);
    const uint64_t t_a = g_now_us;
    r->run(200'000);
    MotionIntent next;
    next.source = MotionSource::Stream;
    next.target_mm = 200.0f;
    next.duration_us = 400'000;
    next.anchor_us = t_a + 400'000;
    REQUIRE(r->arb.accept(next, g_now_us));
    SteerKin k;
    k.take(r->emitter);
    // A 60 ms solve: the steer renders the strip it holds.
    for (int i = 0; i < 60; ++i) {
        elapse(*r);
        steerOnly(*r);
        k.take(r->emitter);
    }
    for (int i = 0; i < 1000; ++i) {
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        k.take(r->emitter);
    }
    checkKin(k, kInV, kInA, kInJ);
    CHECK(r->arb.latePlans() == 1);
    CHECK(r->arb.plansRefused() == 0);
    CHECK(r->census().position_mm == doctest::Approx(200.0f).epsilon(1e-4));
}

TEST_CASE("handover: a late reversal no connector joins inside the set is refused: the trajectory in flight stops, counted, and intents wait for its rest") {
    // A soft input accel: turning 800 mm/s around takes longer than the
    // strip while the new plan runs on, so nothing joins it.
    constexpr double kSoftA = 5000.0;
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->arb.setInputLimits(1000.0f, float(kSoftA), 2e7f);
    r->run(1000);
    MotionIntent up;
    up.source = MotionSource::Stream;
    up.target_mm = 450.0f;
    up.duration_us = 800'000;
    REQUIRE(r->arb.accept(up, g_now_us));
    r->run(400'000);
    REQUIRE(steeredMmS(r->emitter) > 500.0);
    // A bundle turning the stroke around at once, then a 60 ms solve.
    MotionIntent back;
    back.source = MotionSource::Stream;
    back.target_mm = 50.0f;
    back.duration_us = 400'000;
    back.anchor_us = g_now_us;
    back.supersede = true;
    REQUIRE(r->arb.accept(back, g_now_us));
    SteerKin k;
    k.take(r->emitter);
    for (int i = 0; i < 60; ++i) {
        elapse(*r);
        steerOnly(*r);
        k.take(r->emitter);
    }
    elapse(*r);
    planOnly(*r);
    steerOnly(*r);
    k.take(r->emitter);
    CHECK(r->arb.plansRefused() == 1);
    CHECK(r->arb.latePlans() == 0);
    CHECK(r->census().busy);
    // Nothing joins the stop while it runs.
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));
    for (int i = 0; i < 500; ++i) {
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        k.take(r->emitter);
    }
    checkKin(k, 1000.0, kSoftA, 2e7);
    CHECK(k.v.back() == 0.0);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.busy);
    CHECK(c.plan_mm == doctest::Approx(c.position_mm).epsilon(1e-4));
    CHECK(c.position_mm <= 500.0f);
    REQUIRE(r->submit(MotionSource::Stream, 100.0f));
    r->run(2'000'000);
    CHECK(r->census().position_mm == doctest::Approx(100.0f).epsilon(1e-4));
}

TEST_CASE("handover: a window write mid-stream is never a held tick; the steer follows the plan inside every ceiling") {
    auto r = movingRig(400.0f, 1'000'000, 100'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
    SteerKin k;
    k.take(r->emitter);
    r->arb.setWindow(100.0f, 500.0f, 500.0f);
    elapse(*r);
    steerOnly(*r);   // the steer before the planner takes the write
    k.take(r->emitter);
    CHECK(r->emitter.q8 != 0);
    for (int i = 0; i < 200; ++i) {
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        k.take(r->emitter);
    }
    checkKin(k, kInV, kInA, kInJ);
    CHECK(r->arb.engine().pending() > 0);   // re-targeted, not reset
    CHECK(r->arb.latePlans() == 0);
    CHECK(r->arb.plansRefused() == 0);
}

TEST_CASE("handover: PAUSE cuts the oscillation through a jerk-limited fade in the strip, never a gap") {
    auto r = restRig(250.0f);
    r->arb.setOscillator(oscOn(8.0f, 5.0f));
    r->run(700'000);
    REQUIRE(r->census().osc_active);
    // Pause at the swing's fastest: rising through the rest.
    float prev = r->arb.publishedStrip().p_mm[0];
    for (int i = 0; i < 200; ++i) {
        r->run(1000);
        const float p = r->arb.publishedStrip().p_mm[0];
        if (prev < 250.0f && p >= 250.0f) break;
        prev = p;
    }
    SteerKin k;
    k.take(r->emitter);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 150.0);
    r->arb.pause(true);
    for (int i = 0; i < 300; ++i) {
        r->run(1000);
        k.take(r->emitter);
    }
    checkKin(k, kInV, kInA, kInJ);
    CHECK_FALSE(r->census().osc_active);
    CHECK(r->arb.latePlans() == 0);   // a fade, never a late plan
    CHECK(r->arb.plansRefused() == 0);
    CHECK(r->arb.positionMm() == doctest::Approx(250.0f).epsilon(2e-4));
}

TEST_CASE("handover: after a lease lapse the steer resumes from the carriage's rest inside every ceiling, never at the plan's velocity") {
    // The target short of the window's edge: the wall bound's own last
    // ticks into an edge are the backstop's, not this case's.
    constexpr float kTarget = kIncWinHi - 10.0f;
    auto r = incidentRig();
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = kTarget;
    seg.duration_us = 200'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    r->run(50'000);
    REQUIRE(std::fabs(steeredMmS(r->emitter)) > 100.0);
    lateTick(*r, 283'000);
    REQUIRE(r->census().lease_lapses == 1);
    // The core stopped itself (the last line, kept): from that rest on.
    SteerKin k;
    k.v = {0.0, 0.0};
    k.take(r->emitter);
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        k.take(r->emitter);
    }
    checkKin(k, kIncVmax, kIncAmax, 10'000'000.0);
    CHECK(r->arb.latePlans() >= 1);   // joined from the rest
    CHECK(r->arb.plansRefused() == 0);
    CHECK(r->arb.positionMm() == doctest::Approx(kTarget).epsilon(1e-4));
}

using valence::fenceCount;   // the arbiter's own translation unit is included above
using valence::kMmPerStep;

TEST_CASE("non-finite: a fence count is total, and a window too wide to divide is refused") {
    constexpr float inf = std::numeric_limits<float>::infinity();
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    // 2^22 steps is the farthest a fence sits; the walks inside end within a step of it.
    constexpr int32_t kFar = 4194304 + 2;
    for (const bool up : {false, true}) {
        for (const float mm : {inf, -inf, nan, 1e30f, -1e30f, 3e9f, -3e9f}) {
            const int32_t c = fenceCount(mm, up);
            CHECK(std::abs(c) <= kFar);
        }
        CHECK(fenceCount(inf, up) > 0);
        CHECK(fenceCount(-inf, up) < 0);
        CHECK(fenceCount(nan, up) == 0);
    }
    // In range it is the least (up) or greatest (down) count reading at or past mm.
    for (const float mm : {0.0f, 0.7f, 100.0f, 499.99f, -12.3f}) {
        const int32_t u = fenceCount(mm, true), d = fenceCount(mm, false);
        CHECK(float(u) * kMmPerStep >= mm);
        CHECK(float(u - 1) * kMmPerStep < mm);
        CHECK(float(d) * kMmPerStep <= mm);
        CHECK(float(d + 1) * kMmPerStep > mm);
    }
    // The public way in: a window of finite, absurd edges reaches the steer's
    // fence and must neither hang the tick nor leave the fence open.
    auto r = rig();
    r->arb.setWindow(0.0f, 1e30f, 1e30f);
    r->run(20'000);
    CHECK(r->emitter.fence_hi < INT32_MAX);
    CHECK(r->emitter.fence_hi > r->emitter.fence_lo);
    // A span float cannot hold would zero every ceiling: refused, the window stays.
    auto w = rig();
    const float lo0 = w->arb.winMin(), hi0 = w->arb.winMax();
    w->arb.setWindow(-3e38f, 3e38f, 100.0f);
    w->run(5'000);
    CHECK(w->arb.winMin() == lo0);
    CHECK(w->arb.winMax() == hi0);
}

TEST_CASE("non-finite: a zero, NaN or infinite ceiling never leaves a stop without an end") {
    constexpr float inf = std::numeric_limits<float>::infinity();
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    struct Bad { float v, a, j; };
    // The refused-plan case's late reversal, the set going bad under it: the
    // stop it certifies must end, steer finite words, and release the intents.
    for (const Bad b : {Bad{1000, 5000, 0}, Bad{1000, 5000, nan}, Bad{1000, 5000, inf}, Bad{1000, 0, 2e7f}, Bad{1000, nan, 2e7f},
                        Bad{0, 5000, 2e7f}, Bad{nan, nan, nan}, Bad{inf, inf, inf}, Bad{-1, -1, -1}}) {
        CAPTURE(b.v);
        CAPTURE(b.a);
        CAPTURE(b.j);
        auto r = rig();
        r->arb.forceHome(500.0f);
        r->arb.setInputLimits(1000.0f, 5000.0f, 2e7f);
        r->run(1000);
        MotionIntent up;
        up.source = MotionSource::Stream;
        up.target_mm = 450.0f;
        up.duration_us = 800'000;
        REQUIRE(r->arb.accept(up, g_now_us));
        r->run(400'000);
        r->arb.setInputLimits(b.v, b.a, b.j);
        MotionIntent back;
        back.source = MotionSource::Stream;
        back.target_mm = 50.0f;
        back.duration_us = 400'000;
        back.anchor_us = g_now_us;
        back.supersede = true;
        (void)r->arb.accept(back, g_now_us);
        for (int i = 0; i < 60; ++i) {
            elapse(*r);
            steerOnly(*r);
        }
        for (int i = 0; i < 3000; ++i) {
            elapse(*r);
            planOnly(*r);
            steerOnly(*r);
        }
        CHECK(r->emitter.nonfinite_steers == 0);
        // The set repaired, the machine still takes intents: no stop outlives its motion.
        r->arb.setInputLimits(1000.0f, 5000.0f, 2e7f);
        r->run(5'000'000);
        CHECK_FALSE(r->census().busy);
        REQUIRE(r->submit(MotionSource::Stream, 100.0f));
        r->run(3'000'000);
        CHECK(r->census().position_mm == doctest::Approx(100.0f).epsilon(1e-4));
        CHECK(r->emitter.nonfinite_steers == 0);
    }
}

TEST_CASE("non-finite: a jog set or a tuning override that is zero, NaN or infinite plans on the factory ceiling") {
    constexpr float inf = std::numeric_limits<float>::infinity();
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    for (const float bad : {0.0f, nan, inf}) {
        CAPTURE(bad);
        auto r = rig();
        r->arb.forceHome(500.0f);
        r->arb.setJogLimits(bad, bad);
        r->run(1000);
        REQUIRE(r->submit(MotionSource::Manual, 50.0f));
        r->run(moveUs(1'500'000));
        CHECK(r->emitter.nonfinite_steers == 0);
        CHECK(r->census().position_mm == doctest::Approx(50.0f).epsilon(1e-4));
    }
    for (const float bad : {nan, inf}) {
        CAPTURE(bad);
        auto r = rig();
        r->arb.forceHome(500.0f);
        valence::MotionTuning t = valence::motionDefaultTuning();
        t.jmax_ovr = t.vmax_ovr = t.amax_ovr = bad;
        r->arb.applyTuning(t);
        r->run(1000);
        REQUIRE(r->submit(MotionSource::Stream, 400.0f));
        r->run(moveUs(1'500'000));
        CHECK(r->emitter.nonfinite_steers == 0);
        CHECK(r->census().position_mm == doctest::Approx(400.0f).epsilon(1e-4));
    }
}

// ---- the wall (bd val-vj1j) ---------------------------------------------------
// A plan that leaves the backstop's frame stops at its edge on a jerk-limited
// stop in the strip, braked harder than the set only when the set cannot
// stop in the room; the steer's clamp is the last line. No source moves the
// carriage past the edge: the plan, a brake, a late plan, a jog, the
// oscillator, the residual.

TEST_CASE("wall: a move that lands exactly on the window's edge steers no jerk step in its last ticks") {
    for (const bool lapse : {false, true}) {
        CAPTURE(lapse);
        auto r = incidentRig();
        MotionIntent seg;
        seg.source = MotionSource::Stream;
        seg.target_mm = kIncWinHi;
        seg.duration_us = 200'000;
        REQUIRE(r->arb.accept(seg, g_now_us));
        SteerKin k;
        k.v = {0.0, 0.0};
        if (lapse) {
            r->run(50'000);
            lateTick(*r, 283'000);
            REQUIRE(r->census().lease_lapses == 1);
            k.take(r->emitter);
        }
        float worst = 0.0f;
        for (int i = 0; i < 1500; ++i) {
            r->run(1000);
            k.take(r->emitter);
            worst = std::max(worst, r->arb.positionMm());
        }
        checkKin(k, kIncVmax, kIncAmax, 10'000'000.0);
        const MotionCensus c = r->census();
        CHECK(worst <= kIncWinHi + valence::kMmPerStep);
        CHECK(c.position_mm == doctest::Approx(kIncWinHi).epsilon(1e-4));
        CHECK(c.backstops == 0);
        CHECK(c.wall_clamps == 0);
        CHECK(c.hard_stops == 0);
    }
}

TEST_CASE("wall: a jog to the window's edge lands on it inside the jog set, no clamp") {
    auto r = incidentRig();
    r->arb.setJogLimits(500.0f, kIncAmax);
    REQUIRE(r->submit(MotionSource::Manual, kIncWinHi));
    SteerKin k;
    k.v = {0.0, 0.0};
    float worst = 0.0f;
    for (int i = 0; i < 2000; ++i) {
        r->run(1000);
        k.take(r->emitter);
        worst = std::max(worst, r->arb.positionMm());
    }
    // The arrival's last ticks within the count's resolution: a carriage a
    // fraction of a step ahead of the plan meets the edge a tick early, so
    // the jerk holds to the set plus two steps over a tick cubed.
    MESSAGE("peaks: ", k.vMax(), " mm/s, ", k.aMax(), " mm/s^2, ", k.jMax(), " mm/s^3");
    CHECK(k.vMax() <= 500.0 * 1.01 + 1.0);
    CHECK(k.aMax() <= double(kIncAmax) * 1.05 + 100.0);
    CHECK(k.jMax() <= 10'000'000.0 * 1.05 + 2e5 + 2.0 * double(valence::kMmPerStep) / 1e-9);
    const MotionCensus c = r->census();
    CHECK(worst <= kIncWinHi + valence::kMmPerStep);
    CHECK(c.position_mm == doctest::Approx(kIncWinHi).epsilon(1e-4));
    CHECK(c.backstops == 0);
    CHECK(c.wall_clamps == 0);
}

TEST_CASE("wall: a knot past the window (kin-pfbw) renders to the edge, never past it (kin-traw): no backstop, and the next plan joins") {
    auto r = incidentRig();
    // No trim: the render's own trims are off, so only the planner's window
    // hold keeps the piece inside (kin-traw).
    valence::MotionTuning tu = valence::motionDefaultTuning();
    tu.trim_max = 0.0f;
    r->arb.applyTuning(tu);
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = kIncWinHi - 10.0f;
    seg.duration_us = 100'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    // A knot 21 mm past the window that accept() never clamped: the engine
    // holds it to the edge.
    kinetic2::Knot past;
    past.t_us = g_now_us + 300'000;
    past.p = 1.25f;
    REQUIRE(r->arb.engine().submit(past, g_now_us));
    const auto planMm = [&] { return kIncWinLo + r->arb.planState(g_now_us).p * (kIncWinHi - kIncWinLo); };
    SteerKin k;
    k.v = {0.0, 0.0};
    float worst = 0.0f, plan_peak = 0.0f;
    bool flagged = false;
    for (int i = 0; i < 1500; ++i) {
        r->run(1000);
        k.take(r->emitter);
        worst = std::max(worst, r->arb.positionMm());
        plan_peak = std::max(plan_peak, planMm());
        if (r->census().plan_flags & valence::plan_flags::clamped) flagged = true;
    }
    MESSAGE("plan peak ", plan_peak, " mm, carriage peak ", worst, " mm");
    CHECK(plan_peak <= kIncWinHi + valence::kMmPerStep);   // the plan never leaves the window
    checkKin(k, kIncVmax, kIncAmax, 10'000'000.0);
    MotionCensus c = r->census();
    CHECK(worst <= kIncWinHi + valence::kMmPerStep);
    CHECK(c.position_mm == doctest::Approx(kIncWinHi).epsilon(1e-4));
    CHECK(!flagged);
    CHECK(c.backstops == 0);
    CHECK(c.wall_clamps == 0);
    CHECK(c.hard_stops == 0);
    // The plan comes back in: it joins from the rest at the edge, no burst.
    REQUIRE(r->submit(MotionSource::Stream, 130.0f));
    SteerKin back;
    back.v = {0.0, 0.0};
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        back.take(r->emitter);
        worst = std::max(worst, r->arb.positionMm());
    }
    checkKin(back, kIncVmax, kIncAmax, 10'000'000.0);
    c = r->census();
    CHECK(worst <= kIncWinHi + valence::kMmPerStep);
    CHECK(c.position_mm == doctest::Approx(130.0f).epsilon(1e-4));
    CHECK(c.wall_clamps == 0);
}

TEST_CASE("wall: a late plan into the window's edge joins and lands on it, never past, no clamp") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->arb.setWindow(0.0f, 200.0f, 500.0f);
    r->run(1000);
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = 150.0f;
    seg.duration_us = 300'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    const uint64_t t_a = g_now_us;
    r->run(150'000);
    MotionIntent next;
    next.source = MotionSource::Stream;
    next.target_mm = 200.0f;
    next.duration_us = 200'000;
    next.anchor_us = t_a + 300'000;
    REQUIRE(r->arb.accept(next, g_now_us));
    SteerKin k;
    k.take(r->emitter);
    float worst = 0.0f;
    // A 60 ms solve: the steer renders the strip it holds.
    for (int i = 0; i < 60; ++i) {
        elapse(*r);
        steerOnly(*r);
        k.take(r->emitter);
    }
    for (int i = 0; i < 1500; ++i) {
        elapse(*r);
        planOnly(*r);
        steerOnly(*r);
        k.take(r->emitter);
        worst = std::max(worst, r->arb.positionMm());
    }
    checkKin(k, kInV, kInA, kInJ);
    const MotionCensus c = r->census();
    CHECK(c.late_plans == 1);
    CHECK(worst <= 200.0f + valence::kMmPerStep);
    CHECK(c.position_mm == doctest::Approx(200.0f).epsilon(1e-4));
    CHECK(c.wall_clamps == 0);
}

TEST_CASE("wall: an oscillation whose trough touches the window's edge steers inside every ceiling, never past it") {
    auto r = restRig(3.0f);
    r->arb.setOscillator(oscOn(10.0f, 5.0f));   // narrowed to the 3 mm of room
    SteerKin k;
    k.v = {0.0, 0.0};
    float worst = 1e9f;
    for (int i = 0; i < 1500; ++i) {
        r->run(1000);
        k.take(r->emitter);
        worst = std::min(worst, r->arb.positionMm());
    }
    const MotionCensus c = r->census();
    CHECK(c.osc_amplitude > 2.5f);
    checkKin(k, kInV, kInA, kInJ);
    CHECK(worst >= -valence::kMmPerStep);
    CHECK(c.wall_clamps == 0);
}

TEST_CASE("wall: a window edge drawn closer than any stop holds by the last line, counted, never past it") {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->arb.setInputLimits(1000.0f, 2000.0f, 10'000'000.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Stream, 100.0f));
    r->run(2'000'000);
    MotionIntent seg;
    seg.source = MotionSource::Stream;
    seg.target_mm = 450.0f;
    seg.duration_us = 1'000'000;
    REQUIRE(r->arb.accept(seg, g_now_us));
    for (int i = 0; i < 2000 && steeredMmS(r->emitter) < 400.0; ++i) r->run(1000);
    REQUIRE(steeredMmS(r->emitter) >= 400.0);
    // 1 mm of room at 400 mm/s: sixteen times the set's 2 m/s^2 needs 2.5 mm.
    const float edge = r->arb.positionMm() + 1.0f;
    r->arb.setWindow(0.0f, edge, 500.0f);
    float worst = 0.0f;
    for (int i = 0; i < 2000; ++i) {
        r->run(1000);
        worst = std::max(worst, r->arb.positionMm());
    }
    const MotionCensus c = r->census();
    MESSAGE("edge ", edge, " mm, carriage peak ", worst, " mm, clamps ", c.wall_clamps, ", hard stops ", c.hard_stops,
            ", fence hits ", r->emitter.fence_hits);
    CHECK(worst <= edge + valence::kMmPerStep);
    CHECK(c.wall_clamps == 1);
    CHECK(c.hard_stops >= 1);
    CHECK(c.backstops >= 1);
}

// ---- window edits (bd val-5ozv.2, operator ruling 2026-10-25) ----------------
// A window edit that leaves the carriage outside glides it in at the jog set,
// jerk-limited, through the handover's connector; a window that still holds
// it re-plans in place; a jog keeps its target in mm, held in the window; a
// cycle, an ESTOP and a power loss hold the edit until they end.

namespace {

constexpr double kJogV = DEFAULT_JOG_MAX_SPEED_MM_S;
constexpr double kJogA = DEFAULT_JOG_ACCEL_MM_S2;
constexpr double kJerk = DEFAULT_INPUT_MAX_JERK_MM_S3;
constexpr float  kTwoSteps = 2.0f * valence::kMmPerStep;

// The commanded trajectory, one strip entry a tick (the planner publishes it
// at now), and the carriage. A reset that re-anchors the steer at the
// carriage (a new generation) is no motion: its sub-step jump is never
// steered, so no difference spans one.
struct Track {
    std::vector<double> p, pos;
    std::vector<uint32_t> gen;
    void take(Rig& r) {
        const auto s = r.arb.publishedStrip();
        const double held = p.empty() ? double(r.arb.positionMm()) : p.back();
        p.push_back(s.n > 0 ? double(s.p_mm[0]) : held);
        pos.push_back(double(r.arb.positionMm()));
        gen.push_back(s.gen);
    }
    void run(Rig& r, uint64_t us) {
        for (uint64_t t = 0; t < us; t += 1000) {
            r.run(1000);
            take(r);
        }
    }
    double v(size_t i) const { return (p[i] - p[i - 1]) / 1e-3; }
    double a(size_t i) const { return (p[i] - 2.0 * p[i - 1] + p[i - 2]) / 1e-6; }
    double j(size_t i) const { return (p[i] - 3.0 * p[i - 1] + 3.0 * p[i - 2] - p[i - 3]) / 1e-9; }
    // Every tick from `from` inside the set, with the float rounding of a
    // strip position near 500 mm in the differences.
    bool within(size_t from, double vmax, double amax, double jmax) const {
        double pv = 0.0, pa = 0.0, pj = 0.0;
        for (size_t i = std::max<size_t>(from, 3); i < p.size(); ++i) {
            if (gen[i] != gen[i - 3]) continue;
            pv = std::max(pv, std::fabs(v(i)));
            pa = std::max(pa, std::fabs(a(i)));
            pj = std::max(pj, std::fabs(j(i)));
        }
        MESSAGE("from tick ", from, ": ", pv, " mm/s, ", pa, " mm/s^2, ", pj, " mm/s^3");
        return pv <= vmax * 1.01 + 1.0 && pa <= amax * 1.05 + 100.0 && pj <= jmax * 1.05 + 2e5;
    }
    // The first tick the carriage is inside [lo, hi]; npos when never.
    size_t entered(double lo, double hi) const {
        for (size_t i = 0; i < pos.size(); ++i)
            if (pos[i] >= lo - kTwoSteps && pos[i] <= hi + kTwoSteps) return i;
        return std::string::npos;
    }
    // Inside it from that tick on, the carriage and the plan alike.
    bool staysIn(double lo, double hi) const {
        const size_t e = entered(lo, hi);
        if (e == std::string::npos) return false;
        for (size_t i = e; i < pos.size(); ++i)
            if (pos[i] < lo - kTwoSteps || pos[i] > hi + kTwoSteps) return false;
        for (size_t i = e; i < p.size(); ++i)
            if (p[i] < lo - kTwoSteps || p[i] > hi + kTwoSteps) return false;
        return true;
    }
};

// Homed at 0 on a 500 mm rail, the carriage at rest on `at` after a jog.
std::unique_ptr<Rig> parkedRig(float at) {
    auto r = rig();
    r->arb.forceHome(500.0f);
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, at));
    r->run(moveUs(uint64_t(at / DEFAULT_JOG_MAX_SPEED_MM_S * 1e6f) + 500'000));
    REQUIRE(std::fabs(r->arb.positionMm() - at) <= kTwoSteps);
    REQUIRE_FALSE(r->census().busy);
    return r;
}

// A 0x2101 segment from now.
bool segment(Rig& r, float to_mm, uint32_t us) {
    MotionIntent in;
    in.source = MotionSource::Stream;
    in.target_mm = to_mm;
    in.duration_us = us;
    in.anchor_us = g_now_us;
    return r.arb.accept(in, g_now_us);
}

}  // namespace

TEST_CASE("window edit: a shrink past the carriage at rest glides it in at the jog set, jerk-limited, never back out") {
    auto r = parkedRig(300.0f);
    const MotionCensus before = r->census();
    r->arb.setWindow(0.0f, 200.0f, 500.0f, valence::WindowPost::edit);
    Track t;
    t.take(*r);
    SteerKin k;
    bool refused = false;
    for (int i = 0; i < 3000; ++i) {
        r->run(1000);
        t.take(*r);
        k.take(r->emitter);
        if (i == 500) refused = !r->submit(MotionSource::Stream, 100.0f);
    }
    const MotionCensus c = r->census();
    MESSAGE("glides ", c.glides, ", longest ", c.glide_max_mm, " mm, rest ", c.position_mm, " mm");
    CHECK(refused);   // every intent waits for the glide's end
    CHECK(c.glides == before.glides + 1);
    CHECK(c.glide_max_mm == doctest::Approx(100.0f).epsilon(0.001));
    CHECK(c.window_edits == before.window_edits + 1);
    CHECK(std::fabs(c.position_mm - 200.0f) <= kTwoSteps);
    CHECK_FALSE(c.busy);
    CHECK(t.within(0, kJogV, kJogA, kJerk));
    checkKin(k, kJogV, kJogA, kJerk);
    CHECK(t.staysIn(0.0, 200.0));
    // 100 mm at 50 mm/s and its two ramps: the glide is the jog's own move.
    const size_t in_at = t.entered(0.0, 200.0);
    CHECK(in_at >= 2000);
    CHECK(in_at <= 2400);
    CHECK(c.late_plans == before.late_plans);
    CHECK(c.plans_refused == before.plans_refused);
    CHECK(c.backstops == before.backstops);
    CHECK(c.wall_clamps == before.wall_clamps);
    CHECK(r->emitter.fence_hits == 0);
}

TEST_CASE("window edit: a shrink past the carriage mid-stroke at speed slows it at the input set, glides back at the jog set, and the stream after it is the normal handover") {
    auto r = parkedRig(100.0f);
    const MotionCensus before = r->census();
    REQUIRE(segment(*r, 450.0f, 1'000'000));
    for (int i = 0; i < 2000 && r->arb.positionMm() < 300.0f; ++i) r->run(1000);
    REQUIRE(r->census().velocity_mm_s > 300.0f);
    r->arb.setWindow(0.0f, 250.0f, 500.0f, valence::WindowPost::edit);
    Track t;
    t.take(*r);
    t.run(*r, 3'000'000);
    MotionCensus c = r->census();
    MESSAGE("glides ", c.glides, ", longest ", c.glide_max_mm, " mm, rest ", c.position_mm, " mm, peak ",
            *std::max_element(t.pos.begin(), t.pos.end()), " mm");
    CHECK(c.glides == before.glides + 1);
    CHECK(std::fabs(c.position_mm - 250.0f) <= kTwoSteps);
    // One trajectory: no velocity step anywhere, the input set's accel and
    // jerk while it slows, the jog set's from the tick its speed is in it.
    CHECK(t.within(0, kInV, kInA, kJerk));
    size_t slow = t.p.size();
    for (size_t i = 3; i < t.p.size(); ++i)
        if (std::fabs(t.v(i)) <= kJogV && std::fabs(t.a(i)) <= kJogA * 1.05 + 100.0) {
            slow = i;
            break;
        }
    REQUIRE(slow < 100);
    CHECK(t.within(slow, kJogV, kJogA, kJerk));
    CHECK(*std::max_element(t.pos.begin(), t.pos.end()) < 330.0);   // stopped well inside the rail
    CHECK(t.staysIn(0.0, 250.0));
    CHECK(c.late_plans == before.late_plans);
    CHECK(c.plans_refused == before.plans_refused);
    CHECK(c.wall_clamps == before.wall_clamps);
    CHECK(c.hard_stops == before.hard_stops);
    // The stream after the glide: its segment plans from the glide's rest and
    // lands on its knot at its time, no connector, nothing refused.
    REQUIRE(segment(*r, 150.0f, 400'000));
    const uint64_t due = g_now_us + 400'000;
    Track s;
    s.take(*r);
    while (g_now_us < due) {
        r->run(1000);
        s.take(*r);
    }
    c = r->census();
    CHECK(c.position_mm == doctest::Approx(150.0f).epsilon(1e-3));
    CHECK(s.within(0, kInV, kInA, kJerk));
    CHECK(c.late_plans == before.late_plans);
    CHECK(c.plans_refused == before.plans_refused);
}

TEST_CASE("window edit during a jog: past the carriage it glides to the jog's target held in the window; inside, the jog keeps its mm") {
    {
        auto r = parkedRig(100.0f);
        REQUIRE(r->submit(MotionSource::Manual, 300.0f));
        for (int i = 0; i < 6000 && r->arb.positionMm() < 200.0f; ++i) r->run(1000);
        REQUIRE(r->census().velocity_mm_s > 40.0f);
        r->arb.setWindow(0.0f, 180.0f, 500.0f, valence::WindowPost::edit);
        Track t;
        t.take(*r);
        t.run(*r, 2'000'000);
        const MotionCensus c = r->census();
        CHECK(c.glides == 1);
        CHECK(std::fabs(c.position_mm - 180.0f) <= kTwoSteps);
        CHECK(t.within(0, kJogV, kJogA, kJerk));
        CHECK(t.staysIn(0.0, 180.0));
    }
    {
        // Re-targeted as a window share the jog would land at 0.6 of the new
        // window, 150 mm: a jog that lands short is a wrong answer.
        auto r = parkedRig(100.0f);
        REQUIRE(r->submit(MotionSource::Manual, 300.0f));
        for (int i = 0; i < 6000 && r->arb.positionMm() < 150.0f; ++i) r->run(1000);
        r->arb.setWindow(0.0f, 250.0f, 500.0f, valence::WindowPost::edit);
        Track t;
        t.take(*r);
        t.run(*r, 4'000'000);
        const MotionCensus c = r->census();
        CHECK(c.glides == 0);
        CHECK(c.window_edits == 1);
        CHECK(std::fabs(c.position_mm - 250.0f) <= kTwoSteps);
        CHECK(t.within(0, kJogV, kJogA, kJerk));
        CHECK(t.staysIn(0.0, 250.0));
    }
}

TEST_CASE("window edit while paused: the carriage glides in under PAUSE, which holds, and the RETURN goes back to the held position") {
    auto r = parkedRig(300.0f);
    r->arb.pause(true);
    r->run(1000);
    r->arb.setWindow(0.0f, 200.0f, 500.0f, valence::WindowPost::edit);
    Track t;
    t.take(*r);
    t.run(*r, 3'000'000);
    MotionCensus c = r->census();
    CHECK(c.paused);
    CHECK(c.glides == 1);
    CHECK(std::fabs(c.position_mm - 200.0f) <= kTwoSteps);
    CHECK(t.within(0, kJogV, kJogA, kJerk));
    CHECK(t.staysIn(0.0, 200.0));
    CHECK_FALSE(r->submit(MotionSource::Stream, 100.0f));   // PAUSE still suspends every source
    // Override lifts the window (SPEC 11.1): the jog reaches past it, a
    // window edit moves nothing, and the paused position it holds is the
    // RETURN's target.
    r->arb.override();
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 320.0f));
    r->run(moveUs(3'000'000));
    REQUIRE(std::fabs(r->arb.positionMm() - 320.0f) <= kTwoSteps);
    const int32_t held = r->emitter.n;
    r->arb.setWindow(0.0f, 150.0f, 500.0f, valence::WindowPost::edit);
    r->run(500'000);
    CHECK(r->emitter.n == held);
    CHECK(r->census().glides == 1);
    REQUIRE(r->arb.returnToPause() == valence::ReturnStart::queued);
    r->run(moveUs(4'000'000));
    c = r->census();
    CHECK_FALSE(c.override_mode);
    CHECK(c.paused);
    CHECK(std::fabs(c.position_mm - 150.0f) <= kTwoSteps);
}

TEST_CASE("window edit during a RETURN: the paused position is held in the new window and the return re-plans to it") {
    auto r = parkedRig(250.0f);
    r->arb.pause(true);
    r->run(1000);
    r->arb.override();
    r->run(1000);
    REQUIRE(r->submit(MotionSource::Manual, 400.0f));
    r->run(moveUs(4'000'000));
    REQUIRE(r->arb.returnToPause() == valence::ReturnStart::queued);
    for (int i = 0; i < 6000 && r->arb.positionMm() > 330.0f; ++i) r->run(1000);
    REQUIRE(r->census().returning);
    r->arb.setWindow(0.0f, 200.0f, 500.0f, valence::WindowPost::edit);
    Track t;
    t.take(*r);
    t.run(*r, 5'000'000);
    const MotionCensus c = r->census();
    CHECK_FALSE(c.returning);
    CHECK_FALSE(c.override_mode);
    CHECK(c.paused);
    CHECK(c.glides == 0);
    CHECK(std::fabs(c.position_mm - 200.0f) <= kTwoSteps);
    CHECK(t.within(0, kJogV, kJogA, kJerk));
}

TEST_CASE("window edit during a home cycle: held to its end, then the carriage glides in from the rail's far end") {
    auto r = rig();
    FakeSense s{r->emitter, -30.0f, 170.0f};
    isr(*r, s);
    r->arb.setHomeSense(s);
    REQUIRE(r->arb.home() == HomeStart::started);
    r->run(1'000'000);
    REQUIRE(r->census().homing);
    r->arb.setWindow(0.0f, 100.0f, DEFAULT_MAX_RAIL_MM, valence::WindowPost::edit);
    r->run(1000);
    CHECK(r->census().homing);
    CHECK(r->census().window_held == 1);
    CHECK(r->arb.winMax() == doctest::Approx(DEFAULT_MAX_RAIL_MM));   // not taken while it runs
    for (int i = 0; i < 30'000 && r->census().homing; ++i) r->run(1000);
    MotionCensus c = r->census();
    REQUIRE(c.homed);
    CHECK(c.homes == 1);
    CHECK(std::fabs(c.position_mm - c.home_rail_mm) <= 2.0f * kMmPerStep);   // the cycle ends on the far end
    CHECK(r->arb.rail() == doctest::Approx(c.home_rail_mm));                  // the post kept the measured rail
    Track t;
    t.take(*r);
    t.run(*r, 4'000'000);
    c = r->census();
    CHECK(c.window_edits == 1);
    CHECK(c.glides == 1);
    CHECK(std::fabs(c.position_mm - 100.0f) <= kTwoSteps);
    CHECK(t.within(0, kJogV, kJogA, kJerk));
    CHECK(t.staysIn(0.0, 100.0));
}

TEST_CASE("window edit during ESTOP: held, nothing moves; on the release it glides in, or with the machine unhomed stays put") {
    for (const bool cuts : {false, true}) {
        CAPTURE(cuts);
        auto r = parkedRig(300.0f);
        r->arb.setEstopCutsPower(cuts);
        r->arb.estop(true);
        r->run(1000);
        const int32_t held = r->emitter.n;
        r->arb.setWindow(0.0f, 200.0f, 500.0f, valence::WindowPost::edit);
        r->run(500'000);
        CHECK(r->emitter.n == held);
        CHECK(r->census().window_held == 1);
        CHECK(r->census().window_edits == 0);
        r->arb.estop(false);
        Track t;
        t.take(*r);
        t.run(*r, 3'000'000);
        const MotionCensus c = r->census();
        CHECK(c.paused);
        CHECK(c.window_edits == 1);
        CHECK(c.homed == !cuts);
        CHECK(c.glides == (cuts ? 0u : 1u));
        CHECK(std::fabs(c.position_mm - (cuts ? 300.0f : 200.0f)) <= kTwoSteps);
        CHECK(t.within(0, kJogV, kJogA, kJerk));
    }
}

TEST_CASE("window edit: a window that still holds the carriage moves nothing, a grown one neither, and nothing glides unhomed") {
    auto r = parkedRig(150.0f);
    const int32_t held = r->emitter.n;
    r->arb.setWindow(100.0f, 200.0f, 500.0f, valence::WindowPost::edit);
    r->run(500'000);
    r->arb.setWindow(0.0f, 500.0f, 500.0f, valence::WindowPost::edit);
    r->run(500'000);
    const MotionCensus c = r->census();
    CHECK(r->emitter.n == held);
    CHECK(c.window_edits == 2);
    CHECK(c.glides == 0);
    // Unhomed by a power loss away from 0: the position is not the machine's.
    auto u = rig();
    u->arb.forceHome(500.0f);
    u->run(1000);
    REQUIRE(u->submit(MotionSource::Manual, 60.0f));
    u->run(moveUs(2'000'000));
    u->arb.setMotorPowered(false);
    u->run(1000);
    u->arb.setMotorPowered(true);
    u->run(100'000);
    REQUIRE_FALSE(u->census().homed);
    const int32_t at = u->emitter.n;
    u->arb.setWindow(0.0f, 30.0f, 500.0f, valence::WindowPost::edit);
    u->run(2'000'000);
    CHECK(u->emitter.n == at);
    CHECK(u->census().glides == 0);
}

TEST_CASE("window edit follow-up (bd val-vj1j): a PAUSE brake planned past the edge rests on it, and the plan rests there too") {
    auto r = incidentRig();
    r->arb.setInputLimits(kIncVmax, 20.0f, 10'000'000.0f);
    REQUIRE(r->submit(MotionSource::Manual, kIncWinHi));
    for (int i = 0; i < 5000 && r->arb.positionMm() < 145.0f; ++i) r->run(1000);
    r->arb.pause(true);
    float worst = 0.0f;
    for (int i = 0; i < 8000; ++i) {
        r->run(1000);
        worst = std::max(worst, r->arb.positionMm());
    }
    const MotionCensus c = r->census();
    const float plan = kIncWinLo + r->arb.planState(g_now_us).p * (kIncWinHi - kIncWinLo);
    MESSAGE("carriage ", c.position_mm, " mm, plan ", plan, " mm, glides ", c.glides, ", longest ", c.glide_max_mm, " mm");
    CHECK(worst <= kIncWinHi + kStepTol);
    CHECK(c.position_mm == doctest::Approx(kIncWinHi).epsilon(0.0001));
    CHECK(std::fabs(plan - kIncWinHi) <= kStepTol);   // the engine no longer rests past the window
    CHECK(c.glides == 1);
    CHECK(c.glide_max_mm <= kStepTol);
    CHECK(c.paused);
    // Resumed, the next intent plans from the edge.
    r->arb.pause(false);
    REQUIRE(r->submit(MotionSource::Manual, 120.0f));
    r->run(moveUs(2'000'000));
    CHECK(std::fabs(r->arb.positionMm() - 120.0f) <= kStepTol);
}

// ---- window adoption (operator ruling 2026-10-25: motion is only ever commanded)
// The stored window adopted at boot, after homing or after a config restore
// never moves the carriage: one it leaves outside waits there, and the first
// commanded motion brings it in: a jog at the jog set, a segment stream by a
// glide at the jog set (bd val-xvq0, operator ruling 2026-10-26; this case
// ratified entry at the input set before).

TEST_CASE("window adoption: a stored window that excludes the home position moves nothing until a command; a stream start enters it at the jog set") {
    for (const bool planner_first : {true, false}) {
        CAPTURE(planner_first);
        // The bench's boot: homed at 0, then the stored window [55, 255]. The
        // planner may take the force_home before the window post, or both at once.
        auto r = rig();
        r->arb.forceHome(500.0f);
        if (planner_first) r->run(1000);
        r->arb.setWindow(55.0f, 255.0f, 500.0f);
        const int32_t held = r->emitter.n;
        r->run(3'000'000);
        MotionCensus c = r->census();
        CHECK(r->emitter.n == held);
        CHECK(c.glides == 0);
        CHECK(c.window_edits == (planner_first ? 1u : 0u));
        CHECK(std::fabs(c.position_mm) <= kTwoSteps);
        CHECK_FALSE(c.busy);
        // The first command: a stream segment, glided to at the jog set (the
        // StreamEnter cell), and in from then on.
        REQUIRE(segment(*r, 150.0f, 1'000'000));
        Track t;
        t.take(*r);
        SteerKin k;
        for (int i = 0; i < 5000; ++i) {
            r->run(1000);
            t.take(*r);
            k.take(r->emitter);
        }
        c = r->census();
        CHECK(c.glides == 1);
        CHECK(std::fabs(c.position_mm - 150.0f) <= kTwoSteps);
        CHECK(t.within(0, kJogV, kJogA, kJerk));
        checkKin(k, kJogV, kJogA, kJerk);
        CHECK(t.staysIn(55.0, 255.0));
        CHECK(*std::min_element(t.pos.begin(), t.pos.end()) >= -kTwoSteps);   // never away from the window
        CHECK(c.plans_refused == 0);
        CHECK(c.hard_stops == 0);
        CHECK(r->emitter.fence_hits == 0);
    }
}

TEST_CASE("window adoption: the jog from outside the adopted window comes in at the jog set; after homing the adopted window moves nothing") {
    {
        auto r = rig();
        r->arb.forceHome(500.0f);
        r->run(1000);
        r->arb.setWindow(55.0f, 255.0f, 500.0f);
        r->run(500'000);
        REQUIRE(r->submit(MotionSource::Manual, 100.0f));
        Track t;
        t.take(*r);
        t.run(*r, 4'000'000);
        const MotionCensus c = r->census();
        CHECK(c.glides == 0);
        CHECK(std::fabs(c.position_mm - 100.0f) <= kTwoSteps);
        CHECK(t.within(0, kJogV, kJogA, kJerk));
        CHECK(t.staysIn(55.0, 255.0));
    }
    {
        // A cycle ends on the rail's far end; the hub adopts the stored window
        // with the measured rail, the carriage past it.
        auto r = rig();
        FakeSense s{r->emitter, -30.0f, 170.0f};
        isr(*r, s);
        r->arb.setHomeSense(s);
        REQUIRE(r->arb.home() == HomeStart::started);
        for (int i = 0; i < 30'000 && !r->census().homed; ++i) r->run(1000);
        r->run(1000);
        MotionCensus c = r->census();
        REQUIRE(c.homed);
        const int32_t held = r->emitter.n;
        r->arb.setWindow(20.0f, 100.0f, c.home_rail_mm);
        r->run(3'000'000);
        c = r->census();
        CHECK(r->emitter.n == held);
        CHECK(c.glides == 0);
        CHECK(c.window_edits == 1);
        // A live edit right after it, the carriage still outside the window it
        // replaces: already outside before the edit, so it waits too.
        r->arb.setWindow(20.0f, 90.0f, c.home_rail_mm, valence::WindowPost::edit);
        r->run(2'000'000);
        CHECK(r->emitter.n == held);
        CHECK(r->census().glides == 0);
    }
}

// ---- a stream started outside the window (bd val-xvq0) --------------------------
// The bench's boot: homed at 0 under the stored window 55..268.7, the bench's
// sets (input 1200 mm/s, 1e5 mm/s^2, 2e7 mm/s^3; jog 200 mm/s, 400 mm/s^2), then
// Phosphor's arcade drive: 100 ms segments 60 ms ahead, its seed held in the
// window, chords to 106.8 mm/s (half the window a second). The first knot was
// rendered from rest at the input set on the author's clock: 1168 to 1195 mm/s.

namespace {

struct EntryRun {
    float    entry_peak_mm_s = 0.0f;   // until the carriage is inside the window
    float    peak_mm_s = 0.0f;         // from then on
    float    chord_mm_s = 0.0f;
    uint64_t lag_max_us = 0, lag_end_us = 0;
    uint32_t glides = 0, over = 0;
    bool     stays_in = false;
};

EntryRun entryRun(bool from_inside) {
    static constexpr float kChord[] = {100, 200, 250, 250, 250, 250, 150, 50, -50, -150, -250, -250, -250, -250, -200, -100};
    constexpr float kScale = 106.8f / 250.0f;
    constexpr int kSegs = 112;
    constexpr uint64_t kSegUs = 100'000, kLeadUs = 60'000;
    auto r = rig();
    r->arb.setInputLimits(1200.0f, 100000.0f, 2e7f);
    r->arb.setJogLimits(200.0f, 400.0f);
    r->arb.forceHome(300.0f);
    r->run(1000);
    r->arb.setWindow(55.0f, 268.7f, 300.0f);
    r->run(500'000);
    if (from_inside) {
        REQUIRE(r->submit(MotionSource::Manual, 55.0f));
        r->run(3'000'000);
    }
    r->arb.drainAnomalies();
    const MotionCensus before = r->census();
    EntryRun out;
    Track t;
    t.take(*r);
    float mm = 55.0f;
    uint64_t start = g_now_us + kLeadUs + 10'000;
    int n = 0;
    bool in_window = false;
    const uint64_t end = start + kSegs * kSegUs + 1'000'000;
    while (g_now_us < end) {
        while (n < kSegs && start <= g_now_us + kLeadUs) {
            mm += kChord[n % 16] * kScale * 0.1f;
            out.chord_mm_s = std::fmax(out.chord_mm_s, std::fabs(kChord[n % 16]) * kScale);
            MotionIntent in;
            in.source = MotionSource::Stream;
            in.target_mm = mm;
            in.duration_us = uint32_t(kSegUs);
            in.anchor_us = start;
            in.supersede = true;
            in.expect_us = kQuietUs;
            REQUIRE(r->arb.accept(in, g_now_us));
            start += kSegUs;
            ++n;
        }
        r->run(1000);
        t.take(*r);
        // The strip's speed: a glide is the connector, which the plan's own
        // velocity never shows.
        const size_t i = t.p.size() - 1;
        const float v = i > 0 && t.gen[i] == t.gen[i - 1] ? float(std::fabs(t.v(i))) : 0.0f;
        in_window = in_window || r->arb.positionMm() >= 55.0f - kTwoSteps;
        if (in_window) out.peak_mm_s = std::fmax(out.peak_mm_s, v);
        else out.entry_peak_mm_s = std::fmax(out.entry_peak_mm_s, v);
        out.lag_max_us = std::max(out.lag_max_us, r->arb.catchUpLagUs());
    }
    out.lag_end_us = r->arb.catchUpLagUs();
    r->arb.drainAnomalies();
    const MotionCensus c = r->census();
    out.glides = c.glides - before.glides;
    out.over = c.anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)] - before.anom[size_t(kinetic2::AnomalyKind::PieceOverCeiling)];
    out.stays_in = t.staysIn(55.0, 268.7);
    return out;
}

}  // namespace

TEST_CASE("val-xvq0: an arcade stream started outside the window enters at the jog set, then runs at most 1.11 of its own render, back on its stamps") {
    const EntryRun inside = entryRun(true);
    const EntryRun e = entryRun(false);
    for (const EntryRun* x : {&inside, &e})
        MESSAGE(std::string(x == &inside ? "from inside" : "from outside"), ": entry peak ", x->entry_peak_mm_s, " mm/s, peak ",
                x->peak_mm_s, " mm/s over a chord of ", x->chord_mm_s, ", lag max ", x->lag_max_us / 1000, " ms, end ",
                x->lag_end_us, " us, glides ", x->glides, ", over ", x->over);
    CHECK(inside.glides == 0);
    CHECK(inside.lag_max_us == 0);
    CHECK(e.glides == 1);
    CHECK(e.entry_peak_mm_s <= 200.0f * 1.01f);
    CHECK(e.peak_mm_s <= 200.0f * 1.01f);
    CHECK(e.peak_mm_s <= inside.peak_mm_s / (1.0f - valence::kCatchUpShare) * 1.02f);
    CHECK(e.lag_max_us > 0);
    CHECK(e.lag_end_us == 0);
    CHECK(e.over == 0);
    CHECK(e.stays_in);
}

// ---- refills off the grid (the board's solve time) ----------------------------
// The board's planner reads its clock after the solve, so a refill lands off
// the 1 ms grid of the strip in flight. Read between its entries that strip is
// the steer's chord, off the plan by up to a dt^2 / 8: a plan continuous with
// the trajectory in flight must still join it unchanged, never as a late plan,
// never refused (operator ruling 2026-10-24: never exclude motion).

namespace {

// One board tick: the planner at the tick with its clock reads solve_us late,
// then the steer on its own 1 ms timer, after any solve here.
void boardTick(Rig& r, uint64_t solve_us) {
    const uint64_t t = g_now_us + 1000;
    g_now_us = t;
    g_solve_us = solve_us;
    planOnly(r);
    g_solve_us = 0;
    g_now_us = t + 999;
    r.emitter.advance(1e-3);
    steerOnly(r);
    g_now_us = t;
}

}  // namespace

TEST_CASE("handover: a refill landing off the strip's grid joins a continuous plan, never a late plan, never refused") {
    // A fast stroke, then the next segment's refill at each tick of its first
    // half and at each sub-tick solve time.
    int refused = 0, late = 0;
    for (const uint32_t dur_ms : {30u, 45u, 60u, 90u}) {
        for (int d = 0; d < 12; ++d) {
            for (uint64_t solve = 50; solve < 1000; solve += 100) {
                auto r = rig();
                r->arb.forceHome(250.0f);
                r->run(1000);
                for (int i = 0; i < 5; ++i) boardTick(*r, 0);
                MotionIntent a;
                a.source = MotionSource::Stream;
                a.target_mm = 40.0f;
                a.duration_us = dur_ms * 1000u;
                a.anchor_us = g_now_us + 20'000;
                REQUIRE(r->arb.accept(a, g_now_us));
                for (int i = 0; i < 19 + d; ++i) boardTick(*r, 0);
                MotionIntent b;
                b.source = MotionSource::Stream;
                b.target_mm = 10.0f;
                b.duration_us = 200'000;
                b.anchor_us = a.anchor_us + a.duration_us;
                REQUIRE(r->arb.accept(b, g_now_us));
                boardTick(*r, solve);
                for (int i = 0; i < 400; ++i) boardTick(*r, 0);
                refused += int(r->arb.plansRefused());
                late += int(r->arb.latePlans());
            }
        }
    }
    MESSAGE("late plans ", late, ", refused ", refused, " over 480 strokes");
    CHECK(late == 0);
    CHECK(refused == 0);
}

TEST_CASE("handover: a 60 Hz sample stream with every solve landing off the grid steers inside every ceiling") {
    auto r = rig();
    r->arb.forceHome(250.0f);
    r->run(1000);
    uint32_t lcg = 777;
    auto rnd = [&] { return (lcg = lcg * 1664525u + 1013904223u) >> 8; };
    SteerKin k;
    const uint64_t t_start = g_now_us;
    for (int i = 0; i < 1500; ++i) {
        MotionIntent in;
        in.source = MotionSource::Stream;
        in.target_mm = 60.0f + 40.0f * std::sin(6.2831853f * 2.5f * float(g_now_us - t_start) * 1e-6f);
        (void)r->arb.accept(in, g_now_us);
        for (int t = 0; t < (i % 3 == 2 ? 16 : 17); ++t) {
            boardTick(*r, 50 + rnd() % 900);
            k.take(r->emitter);
        }
    }
    MESSAGE("late plans ", r->arb.latePlans(), ", refused ", r->arb.plansRefused());
    checkKin(k, kInV, kInA, kInJ);
    CHECK(r->arb.latePlans() == 0);
    CHECK(r->arb.plansRefused() == 0);
}

// ---- a generator's stroke from rest (the board's solve time) --------------------
// The board solves a stroke after it is due and the steer renders on meanwhile.
// A stroke planned from the instant it was due has left without the carriage by
// then: on the fast half of an asymmetric pattern by more than any connector
// closes inside the set.

namespace {

struct StrokeRun {
    uint32_t late = 0, refused = 0;
    float lo = 1e9f, hi = -1e9f;
};

// Teasing Pounding on a 263.9 mm rail, each stroke's solve taking solve_ms.
StrokeRun teasingRun(uint32_t solve_ms, float sensation) {
    auto r = rig();
    r->arb.forceHome(263.9f);
    r->run(1000);
    auto gen = std::make_unique<ClassicGenerator>();
    PatternSettings s;
    s.frame = {0.0f, 263.9f, DEFAULT_MAX_SPEED_MM_S, DEFAULT_ACCEL_MM_S2};
    s.running = true;
    s.setPattern(1);
    s.speed = 20.0f;
    s.depth = 47.0f;
    s.stroke = 17.0f;
    s.sensation = sensation;
    gen->apply(s);
    StrokeRun out;
    uint32_t solving = 0;
    for (int i = 0; i < 12'000; ++i) {
        g_now_us += 1000;
        const MotionCensus c = r->census();
        PatternInputs in;
        in.homed = c.homed;
        in.position_mm = c.position_mm;
        in.velocity_mm_s = c.velocity_mm_s;
        in.vmax_mm_s = c.input_vmax_mm_s;
        in.amax_mm_s2 = c.input_amax_mm_s2;
        in.jmax_mm_s3 = c.input_jmax_mm_s3;
        if (solving > 0) {
            --solving;
        } else {
            const auto it = gen->tick(g_now_us, in);
            const bool landed = it && r->arb.accept(*it, g_now_us);
            if (landed) solving = solve_ms;
            g_solve_us = landed ? uint64_t(solve_ms) * 1000u : 0;
            g_solve_charged = landed;
            planOnly(*r);
            g_solve_us = 0;
            g_solve_charged = false;
        }
        r->emitter.advance(1e-3);
        steerOnly(*r);
        if (i > 3000) {
            out.lo = std::min(out.lo, r->census().position_mm);
            out.hi = std::max(out.hi, r->census().position_mm);
        }
    }
    out.late = r->arb.latePlans();
    out.refused = r->arb.plansRefused();
    return out;
}

}  // namespace

TEST_CASE("generator: a stroke from rest waits out its own solve, never a late plan, never refused") {
    for (const float sensation : {0.0f, 50.0f, 100.0f}) {
        for (const uint32_t solve_ms : {0u, 1u, 2u, 3u, 4u, 6u, 8u, 10u}) {
            CAPTURE(sensation);
            CAPTURE(solve_ms);
            const StrokeRun o = teasingRun(solve_ms, sensation);
            CHECK(o.late == 0);
            CHECK(o.refused == 0);
            CHECK(o.lo == doctest::Approx(0.30 * 263.9).epsilon(0.001));
            CHECK(o.hi == doctest::Approx(0.47 * 263.9).epsilon(0.001));
        }
    }
}
