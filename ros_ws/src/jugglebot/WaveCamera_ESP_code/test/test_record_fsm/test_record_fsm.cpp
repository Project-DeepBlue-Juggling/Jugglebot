// Recording state machine (src/record_fsm.h), wave_camera_can_adapter.md s5.2-s5.4, s5.6.
// All time is synthetic: edges, ticks and the clip line carry their own
// stamps exactly as the ISR / UART stamping would deliver them. The camera is
// modelled in GPI:EDGE mode (its boot default): it toggles recording at the
// first 30 Hz tick after each RISING edge of GPI2, prints "Created new clip."
// clip_after_tick after that tick when the toggle starts a clip, and prints
// nothing when it stops one.

#include <unity.h>

#include <algorithm>

#include "record_fsm.h"

using namespace wave;

namespace {

constexpr int64_t MS = 1000;
constexpr int64_t TICK = TICK_NOMINAL_PERIOD_US;
constexpr int64_t NEVER = INT64_MAX;

// gpi2_drive's edge-mode toggle: a pulse goes low no sooner than
// GPI2_EDGE_MIN_HIGH_MS after the previous release, stays low
// GPI2_EDGE_LOW_MS, then releases.
struct FakeIo : RecordIo {
    const int64_t* now = nullptr;
    bool    allow_pulse = true;
    int     pulses = 0;   // accepted pulse requests
    int     cancels = 0;  // pulses dropped before reaching the pad
    bool    pending = false;
    int64_t due = 0;
    bool    low = false;  // commanded level
    int64_t low_at = -1;
    int64_t high_since = -1000000 * MS;

    bool pulse() override {
        if (!allow_pulse || pending || low) return false;
        ++pulses;
        pending = true;
        due = std::max(*now, high_since + static_cast<int64_t>(GPI2_EDGE_MIN_HIGH_MS) * MS);
        step();
        return true;
    }
    bool cancel_pulse() override {
        if (!pending) return false;
        pending = false;
        ++cancels;
        return true;
    }
    void step() {
        if (pending && *now >= due) {
            pending = false;
            low = true;
            low_at = *now;
        } else if (low && *now >= low_at + static_cast<int64_t>(GPI2_EDGE_LOW_MS) * MS) {
            low = false;
            high_since = *now;
        }
    }
};

struct Bench {
    int64_t   now = 0;
    FakeIo    io;
    RecordFsm fsm{io};

    // Camera ticks every TICK from t=0 while camera_on.
    int64_t next_tick = 0;
    bool    camera_on = true;
    // Pad: follows the command after edge_lag unless stuck.
    bool    pad_stuck = false;
    int64_t edge_lag = 20;
    bool    cmd_seen_low = false;
    int64_t edge_t[4] = {};
    bool    edge_low[4] = {};
    int     n_edges = 0;
    int64_t rises[16] = {};
    int     n_rises = 0;
    // Camera in EDGE mode.
    bool    cam_rec = false;
    int64_t toggle_after = -1;  // a rising edge not yet sampled
    bool    clip_enabled = true;
    int     clip_drop = 0;      // drop the next N clip lines
    int64_t clip_after_tick = 15500;
    int64_t pending_clip_at = -1;
    int     clips = 0;          // clips the camera created

    Bench() { io.now = &now; }

    // The camera's own REC button: toggles at the next tick, like a rising edge.
    void press_button() { toggle_after = now; }

    void sync_cmd() {
        if (io.low == cmd_seen_low) return;
        cmd_seen_low = io.low;
        if (pad_stuck || n_edges == 4) return;
        edge_t[n_edges] = now + edge_lag;
        edge_low[n_edges] = io.low;
        ++n_edges;
    }

    void deliver_edge() {
        const int64_t t = edge_t[0];
        const bool    low = edge_low[0];
        for (int i = 1; i < n_edges; ++i) {
            edge_t[i - 1] = edge_t[i];
            edge_low[i - 1] = edge_low[i];
        }
        --n_edges;
        fsm.on_gpi2_edge(low ? 0 : 1, t);
        if (!low) {
            if (n_rises < 16) rises[n_rises++] = t;
            toggle_after = t;
        }
    }

    void deliver_tick() {
        const int64_t t = next_tick;
        next_tick += TICK;
        fsm.on_tick(t);
        if (toggle_after >= 0 && t > toggle_after) {
            toggle_after = -1;
            cam_rec = !cam_rec;
            if (cam_rec) {
                ++clips;
                if (clip_drop > 0) --clip_drop;
                else if (clip_enabled) pending_clip_at = t + clip_after_tick;
            }
        }
    }

    // Advance in 1 ms steps, delivering ticks / edges / clip lines in time order.
    void run_until(int64_t t_end, bool intents = false, uint8_t desired = 0, uint8_t seq = 0,
                   int64_t intent_period = 200 * MS) {
        int64_t next_intent = now;
        while (now < t_end) {
            sync_cmd();  // a pulse driven inside on_intent / poll at the previous step
            now += MS;
            io.step();
            sync_cmd();
            for (;;) {
                const int64_t te = n_edges ? edge_t[0] : NEVER;
                const int64_t tt = camera_on ? next_tick : NEVER;
                const int64_t tc = pending_clip_at >= 0 ? pending_clip_at : NEVER;
                const int64_t t = std::min(te, std::min(tt, tc));
                if (t > now) break;
                if (t == te) deliver_edge();
                else if (t == tt) deliver_tick();
                else {
                    fsm.on_clip_line(tc);
                    pending_clip_at = -1;
                }
            }
            if (!camera_on) next_tick = now + TICK;
            if (intents && now >= next_intent) {
                fsm.on_intent(desired, seq, 0, 1000, now);
                next_intent += intent_period;
            }
            fsm.poll(now);
        }
    }
    void intent(uint8_t desired, uint8_t seq, uint8_t flags = 0, uint32_t session = 1000) {
        fsm.on_intent(desired, seq, flags, session, now);
    }
    bool event(FsmEvent& e) { return fsm.take_event(e); }
};

int64_t first_tick_after(int64_t t) { return ((t / TICK) + 1) * TICK; }

void expect_event(Bench& b, EventKind k, Reason r, uint8_t seq) {
    FsmEvent e{};
    TEST_ASSERT_TRUE_MESSAGE(b.event(e), "expected an event");
    TEST_ASSERT_EQUAL_STRING(kind_name(k), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(r), reason_name(e.reason));
    TEST_ASSERT_EQUAL_UINT8(seq, e.cmd_seq);
}

void expect_no_event(Bench& b) {
    FsmEvent e{};
    TEST_ASSERT_FALSE_MESSAGE(b.event(e), "unexpected event");
}

void expect_state(Bench& b, State s) {
    TEST_ASSERT_EQUAL_STRING(state_name(s), state_name(b.fsm.state()));
}

}  // namespace

void setUp() {}
void tearDown() {}

static void test_boot_to_idle() {
    Bench b;
    expect_state(b, State::Boot);
    b.run_until(5 * MS);
    expect_state(b, State::Idle);
}

static void test_happy_path_start_and_stop() {
    Bench b;
    // 990 ms: the tick at 1000.020 ms falls between the pulse's falling
    // (990.020 ms) and rising (1010.020 ms) edges, so a falling-edge stamp
    // would land one tick early and fail below.
    b.run_until(990 * MS);
    TEST_ASSERT_TRUE(b.fsm.camera_on(b.now));
    b.intent(1, 7);
    expect_state(b, State::Starting);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    const int64_t t_cmd = b.now;
    b.run_until(t_cmd + 300 * MS, true, 1, 7);
    expect_state(b, State::Recording);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Start), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::None), reason_name(e.reason));
    TEST_ASSERT_TRUE(e.tick_stamped);
    TEST_ASSERT_EQUAL_UINT8(7, e.cmd_seq);
    TEST_ASSERT_EQUAL_UINT8(1, e.recording_seq);
    // Start stamp = the first tick after the RISING edge (the camera ignores
    // the falling one): low at t_cmd, released GPI2_EDGE_LOW_MS later.
    const int64_t rise = t_cmd + GPI2_EDGE_LOW_MS * MS + 20;
    TEST_ASSERT_EQUAL_INT64(rise, b.rises[0]);
    TEST_ASSERT_TRUE(first_tick_after(t_cmd + 20) < first_tick_after(rise));
    TEST_ASSERT_EQUAL_INT64(first_tick_after(rise), e.t_local_us);
    TEST_ASSERT_EQUAL_INT64(15500, b.fsm.last_tick_to_clip_us());
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.recordings_session());
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.start_pulses());
    TEST_ASSERT_TRUE(b.cam_rec);
    TEST_ASSERT_FALSE(b.io.low);  // a pulse, not a hold
    TEST_ASSERT_EQUAL_INT64(b.now - first_tick_after(rise), b.fsm.elapsed_us(b.now));

    // Keepalives: no new events, no pulses.
    b.run_until(b.now + 2000 * MS, true, 1, 7);
    expect_no_event(b);
    TEST_ASSERT_EQUAL(1, b.io.pulses);

    // Stop: one more pulse, stamped at the first tick after its rising edge.
    b.intent(0, 8);
    expect_state(b, State::Stopping);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    const int64_t t_stop_cmd = b.now;
    // The STOP is held for the clip window after its tick (a restart would show there).
    b.run_until(t_stop_cmd + 150 * MS, true, 0, 8);
    expect_state(b, State::Stopping);
    expect_no_event(b);
    b.run_until(t_stop_cmd + 300 * MS, true, 0, 8);
    expect_state(b, State::Idle);
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Stop), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::None), reason_name(e.reason));
    TEST_ASSERT_TRUE(e.tick_stamped);
    TEST_ASSERT_EQUAL_UINT8(8, e.cmd_seq);
    const int64_t stop_rise = t_stop_cmd + GPI2_EDGE_LOW_MS * MS + 20;
    TEST_ASSERT_EQUAL_INT64(stop_rise, b.rises[1]);
    TEST_ASSERT_EQUAL_INT64(first_tick_after(stop_rise), e.t_local_us);
    TEST_ASSERT_FALSE(b.cam_rec);
    TEST_ASSERT_EQUAL(1, b.clips);
    TEST_ASSERT_EQUAL_INT64(0, b.fsm.elapsed_us(b.now));
    TEST_ASSERT_EQUAL_UINT8(8, b.fsm.acted_seq());
    TEST_ASSERT_EQUAL_UINT32(0, b.fsm.stray_clips());
    expect_no_event(b);
}

// The 2026-12-01 Sitting failure, the other way round: four takes in EDGE
// mode give four clips of the right span, with every START verified.
static void test_edge_start_stop_cycles() {
    Bench b;
    b.run_until(1000 * MS);
    for (uint8_t i = 0; i < 4; ++i) {
        const uint8_t s_on = static_cast<uint8_t>(2 * i + 1), s_off = static_cast<uint8_t>(2 * i + 2);
        b.intent(1, s_on);
        b.run_until(b.now + 400 * MS, true, 1, s_on);
        FsmEvent e{};
        TEST_ASSERT_TRUE(b.event(e));
        TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Start), kind_name(e.kind));
        TEST_ASSERT_EQUAL_STRING(reason_name(Reason::None), reason_name(e.reason));
        TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[2 * i]), e.t_local_us);
        TEST_ASSERT_TRUE(b.cam_rec);
        b.run_until(b.now + 1000 * MS, true, 1, s_on);
        b.intent(0, s_off);
        b.run_until(b.now + 700 * MS, true, 0, s_off);
        TEST_ASSERT_TRUE(b.event(e));
        TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Stop), kind_name(e.kind));
        TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[2 * i + 1]), e.t_local_us);
        TEST_ASSERT_FALSE(b.cam_rec);
        expect_no_event(b);
    }
    TEST_ASSERT_EQUAL(8, b.io.pulses);
    TEST_ASSERT_EQUAL(4, b.clips);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
    TEST_ASSERT_EQUAL_UINT32(0, b.fsm.start_retries());
}

// The camera is already recording (button press, adapter reboot, an earlier
// unverifiable stop that missed): the first pulse stops it, so no clip line;
// one recovery pulse restarts it and the START is stamped on that pulse.
static void test_missed_toggle_recovered_by_one_more_pulse() {
    Bench b;
    b.cam_rec = true;
    b.run_until(1000 * MS);
    b.intent(1, 3);
    b.run_until(b.now + 900 * MS, true, 1, 3);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Start), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::None), reason_name(e.reason));
    TEST_ASSERT_EQUAL_UINT8(3, e.cmd_seq);
    TEST_ASSERT_TRUE(e.tick_stamped);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    TEST_ASSERT_EQUAL_UINT8(2, b.fsm.start_pulses());
    TEST_ASSERT_EQUAL_UINT32(1, b.fsm.start_retries());
    TEST_ASSERT_EQUAL(2, b.n_rises);
    TEST_ASSERT_TRUE(b.rises[1] - b.rises[0] >= static_cast<int64_t>(GPI2_EDGE_MIN_HIGH_MS) * MS);
    TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[1]), e.t_local_us);
    TEST_ASSERT_TRUE(b.cam_rec);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
    expect_state(b, State::Recording);
    expect_no_event(b);
}

// No clip line ever (UART path deaf): exactly START_MAX_PULSES pulses, then
// START CLIP_MISSING with the camera recording (two silent pulses leave it as
// it was; the third starts it). No more pulses after that.
static void test_clip_missing_after_bounded_pulses_leaves_camera_recording() {
    Bench b;
    b.clip_enabled = false;
    b.run_until(500 * MS);
    b.intent(1, 3);
    b.run_until(b.now + 1600 * MS, true, 1, 3);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Start), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::ClipMissing), reason_name(e.reason));
    TEST_ASSERT_TRUE(e.tick_stamped);
    TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[START_MAX_PULSES - 1]), e.t_local_us);
    expect_state(b, State::Recording);
    TEST_ASSERT_EQUAL(START_MAX_PULSES, b.io.pulses);
    TEST_ASSERT_TRUE(b.cam_rec);
    TEST_ASSERT_EQUAL_UINT8(F_CLIP_MISSING, b.fsm.faults());
    // No loop: keepalives for seconds bring no further pulse.
    b.run_until(b.now + 2000 * MS, true, 1, 3);
    TEST_ASSERT_EQUAL(START_MAX_PULSES, b.io.pulses);
    expect_no_event(b);
}

// One lost line (the first start's): pulse 2 stops the camera silently,
// pulse 3 restarts it and its line arrives, so START is clean.
static void test_one_lost_line_recovers_on_the_last_pulse() {
    Bench b;
    b.clip_drop = 1;
    b.run_until(500 * MS);
    b.intent(1, 3);
    b.run_until(b.now + 1600 * MS, true, 1, 3);
    expect_event(b, EventKind::Start, Reason::None, 3);
    TEST_ASSERT_EQUAL(3, b.io.pulses);
    TEST_ASSERT_TRUE(b.cam_rec);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
}

static void test_intent_timeout_auto_stop_pulses() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 9);
    b.run_until(b.now + 400 * MS, true, 1, 9);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));  // START
    // The last intent arrives at t_last; nothing after it.
    b.intent(1, 9);
    const int64_t t_last = b.now;
    b.run_until(t_last + 2999 * MS);
    expect_state(b, State::Recording);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    b.run_until(t_last + 3000 * MS);
    TEST_ASSERT_EQUAL(2, b.io.pulses);  // the stop pulse, at exactly 3.000 s
    expect_state(b, State::Stopping);
    b.run_until(b.now + 300 * MS);
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::AutoStop), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::IntentTimeout), reason_name(e.reason));
    TEST_ASSERT_TRUE(e.tick_stamped);
    TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[1]), e.t_local_us);
    TEST_ASSERT_EQUAL_UINT8(9, e.cmd_seq);  // last seen
    TEST_ASSERT_EQUAL_UINT8(F_INTENT_TIMEOUT, b.fsm.faults());
    expect_state(b, State::Idle);
    TEST_ASSERT_FALSE(b.cam_rec);
}

// Camera power lost mid-take: no pulse (the camera comes back idle in EDGE);
// the same desired=1 stream does not restart it.
static void test_tick_lost_mid_recording_does_not_pulse() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 4);
    b.run_until(b.now + 400 * MS, true, 1, 4);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));  // START
    b.camera_on = false;
    b.cam_rec = false;
    const int64_t t_off = b.now;
    b.run_until(t_off + 500 * MS, true, 1, 4);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::AutoStop), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::TickLost), reason_name(e.reason));
    TEST_ASSERT_FALSE(e.tick_stamped);
    TEST_ASSERT_TRUE(e.t_local_us > t_off && e.t_local_us <= t_off + (TICK_LOST_MS + 2) * MS);
    TEST_ASSERT_TRUE(b.fsm.faults() & F_TICK_LOST_MID_REC);
    expect_state(b, State::Idle);
    b.camera_on = true;
    b.run_until(b.now + 500 * MS, true, 1, 4);
    expect_state(b, State::Idle);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    expect_no_event(b);
}

static void test_console_owns_refusal() {
    Bench b;
    b.run_until(500 * MS);
    TEST_ASSERT_TRUE(b.fsm.set_console_owns(true));
    b.intent(1, 1);
    expect_event(b, EventKind::Refused, Reason::ConsoleOwns, 1);
    TEST_ASSERT_EQUAL(0, b.io.pulses);
    b.intent(0, 2);
    expect_event(b, EventKind::Refused, Reason::ConsoleOwns, 2);
    TEST_ASSERT_TRUE(b.fsm.set_console_owns(false));
    // Taking ownership is refused outside IDLE.
    b.intent(1, 3);
    expect_state(b, State::Starting);
    TEST_ASSERT_FALSE(b.fsm.set_console_owns(true));
    TEST_ASSERT_FALSE(b.fsm.console_owns());
}

static void test_no_change_refusals_and_seq_echo() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(0, 20);  // stop while idle
    expect_event(b, EventKind::Refused, Reason::NoChange, 20);
    TEST_ASSERT_EQUAL_UINT8(20, b.fsm.acted_seq());
    TEST_ASSERT_EQUAL(0, b.io.pulses);  // a stop while idle must never pulse (it would start the camera)
    b.intent(0, 20);  // keepalive
    expect_no_event(b);
    b.intent(1, 21);
    b.run_until(b.now + 300 * MS, true, 1, 21);
    expect_event(b, EventKind::Start, Reason::None, 21);
    b.intent(1, 22);  // start while recording
    expect_event(b, EventKind::Refused, Reason::NoChange, 22);
    expect_state(b, State::Recording);
    TEST_ASSERT_EQUAL_UINT8(22, b.fsm.acted_seq());
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    b.intent(1, 22);
    expect_no_event(b);
}

static void test_camera_off_refusal() {
    Bench b;
    b.camera_on = false;
    b.run_until(500 * MS);
    b.intent(1, 1);
    expect_event(b, EventKind::Refused, Reason::CameraOff, 1);
    TEST_ASSERT_EQUAL(0, b.io.pulses);
}

static void test_pulse_refused_is_gpi2_fault() {
    Bench b;
    b.run_until(500 * MS);
    b.io.allow_pulse = false;
    b.intent(1, 1);
    expect_event(b, EventKind::Refused, Reason::Gpi2Fault, 1);
    expect_state(b, State::Idle);
    TEST_ASSERT_EQUAL_UINT8(F_GPI2_REFUSED, b.fsm.faults());
    b.intent(0, 2, CMD_FLAG_CLEAR_FAULTS);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
}

static void test_pad_not_following_times_out() {
    Bench b;
    b.pad_stuck = true;  // no GPI2 edge ever reaches the ISR
    b.run_until(500 * MS);
    b.intent(1, 1);
    const int64_t t0 = b.now;
    b.run_until(t0 + START_EDGE_TIMEOUT_MS * MS + 5 * MS, true, 1, 1);
    expect_event(b, EventKind::Refused, Reason::Gpi2Fault, 1);
    expect_state(b, State::Idle);
    TEST_ASSERT_EQUAL_UINT8(F_GPI2_REFUSED, b.fsm.faults());
    TEST_ASSERT_EQUAL(1, b.io.pulses);
}

static void test_start_stamped_from_edge_without_tick() {
    // Ticks stop right after the start request (camera_on was true at the
    // request): stamp the rising edge, TICK_STAMPED clear, and no recovery
    // pulse into a camera that was not ticking.
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    const int64_t t0 = b.now;
    b.camera_on = false;
    b.run_until(t0 + 600 * MS, true, 1, 1);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Start), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::ClipMissing), reason_name(e.reason));
    TEST_ASSERT_FALSE(e.tick_stamped);
    TEST_ASSERT_EQUAL_INT64(t0 + GPI2_EDGE_LOW_MS * MS + 20, e.t_local_us);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    expect_event(b, EventKind::AutoStop, Reason::TickLost, 1);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
}

static void test_stop_during_starting_completes_then_stops() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.run_until(b.now + 2 * MS);
    b.intent(0, 2);  // node gave up (e.g. its own timeout)
    b.run_until(b.now + 800 * MS, true, 0, 2);
    expect_event(b, EventKind::Start, Reason::None, 1);
    expect_event(b, EventKind::Stop, Reason::None, 2);
    expect_state(b, State::Idle);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    TEST_ASSERT_TRUE(b.rises[1] - b.rises[0] >= static_cast<int64_t>(GPI2_EDGE_MIN_HIGH_MS) * MS);
    TEST_ASSERT_FALSE(b.cam_rec);
}

static void test_session_change_resets_recordings() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.run_until(b.now + 300 * MS, true, 1, 1);
    b.intent(0, 2);
    b.run_until(b.now + 700 * MS, true, 0, 2);
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.recordings_session());
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.recording_seq());
    b.fsm.on_intent(0, 2, 0, 2000, b.now);  // new ROS launch
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.recordings_session());
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.recording_seq());  // since boot, not reset
}

static void test_clip_cross_check_moves_to_neighbour_tick() {
    // The clip line appears 48.8 ms after the first tick following the
    // rising edge, outside the 10-25 ms window: the cross-check moves the
    // start to the next recorded tick, 15.5 ms before the line.
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.clip_after_tick = 15500 + TICK;  // 48.8 ms after the first tick
    b.run_until(b.now + 400 * MS, true, 1, 1);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::None), reason_name(e.reason));
    TEST_ASSERT_EQUAL_INT64(15500, b.fsm.last_tick_to_clip_us());
    TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[0]) + TICK, e.t_local_us);
}

static void test_tick_detector_and_tracker() {
    TickDetector d;
    TEST_ASSERT_TRUE(d.is_tick(0));
    TEST_ASSERT_FALSE(d.is_tick(8));  // trailing edge of the 8 us pulse
    TEST_ASSERT_TRUE(d.is_tick(33334));
    TEST_ASSERT_FALSE(d.is_tick(33343));
    TickTracker t;
    for (int i = 0; i < 40; ++i) t.on_tick(i * 33334LL + (i % 2));
    TEST_ASSERT_UINT32_WITHIN(1000, 33334000u, t.period_ns());
    TEST_ASSERT_EQUAL_UINT32(2, t.jitter_pp_us());
    t.on_tick(39 * 33334LL + 3 * 33334LL);  // two missed
    TEST_ASSERT_EQUAL_UINT32(2, t.missed_total());
}

// Review fix 1: the new-seq stop frame is lost; repeats that carry the old
// seq byte with desired=0 still stop the recording.
static void test_lost_stop_frame_repaired_by_same_seq_repeats() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 7);
    b.run_until(b.now + 400 * MS, true, 1, 7);
    expect_event(b, EventKind::Start, Reason::None, 7);
    b.intent(0, 7);
    expect_state(b, State::Stopping);
    b.run_until(b.now + 500 * MS, true, 0, 7);
    expect_event(b, EventKind::Stop, Reason::None, 7);
    expect_state(b, State::Idle);
    TEST_ASSERT_FALSE(b.cam_rec);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    expect_no_event(b);
}

// Review fix 2: a second start seq while STARTING is acked NO_CHANGE; the
// original keeps its START.
static void test_new_seq_during_starting_is_no_change() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.run_until(b.now + 2 * MS, true, 1, 1);
    b.intent(1, 2);
    expect_event(b, EventKind::Refused, Reason::NoChange, 2);
    b.run_until(b.now + 400 * MS, true, 1, 2);
    expect_event(b, EventKind::Start, Reason::None, 1);
    TEST_ASSERT_EQUAL(1, b.io.pulses);
    expect_no_event(b);
}

static void test_new_seq_during_stopping_is_no_change() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.run_until(b.now + 400 * MS, true, 1, 1);
    expect_event(b, EventKind::Start, Reason::None, 1);
    b.intent(0, 2);
    expect_state(b, State::Stopping);
    b.intent(0, 3);
    expect_event(b, EventKind::Refused, Reason::NoChange, 3);
    b.run_until(b.now + 500 * MS, true, 0, 3);
    expect_event(b, EventKind::Stop, Reason::None, 2);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    expect_no_event(b);
}

static void test_stop_after_intent_timeout_is_prompt_no_change() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 9);
    b.run_until(b.now + 400 * MS, true, 1, 9);
    expect_event(b, EventKind::Start, Reason::None, 9);
    b.intent(1, 9);
    while (b.fsm.state() == State::Recording) b.run_until(b.now + MS);  // AUTO_STOP fires
    expect_state(b, State::Stopping);
    b.intent(0, 10);  // the node's stop arrives while the auto-stop is in flight
    expect_event(b, EventKind::Refused, Reason::NoChange, 10);
    b.run_until(b.now + 300 * MS, true, 0, 10);
    expect_event(b, EventKind::AutoStop, Reason::IntentTimeout, 9);
    b.intent(0, 11);  // and once IDLE
    expect_event(b, EventKind::Refused, Reason::NoChange, 11);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    TEST_ASSERT_FALSE(b.cam_rec);
}

static void test_session_change_mid_recording() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 5);
    b.run_until(b.now + 400 * MS, true, 1, 5);
    expect_event(b, EventKind::Start, Reason::None, 5);
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.recordings_session());
    // ROS relaunch: same seq byte, desired=1, new session -> treated as a new seq.
    b.intent(1, 5, 0, 2000);
    expect_event(b, EventKind::Refused, Reason::NoChange, 5);
    expect_state(b, State::Recording);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.recordings_session());
    TEST_ASSERT_EQUAL_UINT8(1, b.fsm.recording_seq());
    TEST_ASSERT_EQUAL_UINT32(2000, b.fsm.session_id());
}

static void test_start_requested_while_stopping_runs_after_the_stop() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 4);
    b.run_until(b.now + 400 * MS, true, 1, 4);
    expect_event(b, EventKind::Start, Reason::None, 4);
    b.intent(0, 5);
    expect_state(b, State::Stopping);
    b.intent(1, 6);  // start again before the stop pulse has landed
    b.run_until(b.now + 1200 * MS, true, 1, 6);
    expect_event(b, EventKind::Stop, Reason::None, 5);
    expect_event(b, EventKind::Start, Reason::None, 6);
    TEST_ASSERT_EQUAL(3, b.io.pulses);
    TEST_ASSERT_TRUE(b.rises[2] - b.rises[1] >= static_cast<int64_t>(GPI2_EDGE_MIN_HIGH_MS) * MS);
    TEST_ASSERT_TRUE(b.cam_rec);
    expect_no_event(b);
}

static void test_fault_entry_and_exit() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.run_until(b.now + 400 * MS, true, 1, 1);
    expect_event(b, EventKind::Start, Reason::None, 1);
    b.io.allow_pulse = false;
    b.intent(0, 2);
    expect_event(b, EventKind::Stop, Reason::Gpi2Fault, 2);
    expect_state(b, State::Fault);
    TEST_ASSERT_TRUE(b.fsm.faults() & F_GPI2_REFUSED);
    b.intent(1, 3);
    expect_event(b, EventKind::Refused, Reason::Gpi2Fault, 3);
    b.intent(1, 3);
    expect_no_event(b);
    TEST_ASSERT_FALSE(b.fsm.set_console_owns(true));
    // Exit 1: CLEAR_FAULTS.
    b.intent(0, 4, CMD_FLAG_CLEAR_FAULTS);
    expect_state(b, State::Idle);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
    expect_event(b, EventKind::Refused, Reason::NoChange, 4);
    // Exit 2: the console's `rec assume idle`, after a stop-pulse timeout.
    b.io.allow_pulse = true;
    b.cam_rec = false;  // the operator stopped the camera by hand
    b.run_until(b.now + 600 * MS);
    b.intent(1, 5);
    b.run_until(b.now + 400 * MS, true, 1, 5);
    expect_event(b, EventKind::Start, Reason::None, 5);
    b.pad_stuck = true;
    b.intent(0, 6);
    b.run_until(b.now + STOP_EDGE_TIMEOUT_MS * MS + 5 * MS, true, 0, 6);
    expect_event(b, EventKind::Stop, Reason::Gpi2Fault, 6);
    expect_state(b, State::Fault);
    TEST_ASSERT_TRUE(b.fsm.clear_fault_state());
    expect_state(b, State::Idle);
    TEST_ASSERT_FALSE(b.fsm.clear_fault_state());
}

static void test_intent_timeout_while_starting_cancels_a_pending_pulse() {
    // The intent that starts the take is already 3 s old at the first poll
    // (stamped by the RX task long before loop() handled it), and the pulse
    // is still waiting out its min-high spacing: it is dropped, the camera
    // is never touched.
    Bench b;
    b.run_until(500 * MS);
    b.io.high_since = b.now;  // a pulse just ended
    b.fsm.on_intent(1, 5, 0, 1000, b.now - 3000 * MS);
    expect_state(b, State::Starting);
    TEST_ASSERT_TRUE(b.io.pending);
    b.fsm.poll(b.now);
    expect_event(b, EventKind::AutoStop, Reason::IntentTimeout, 5);
    expect_state(b, State::Idle);
    TEST_ASSERT_EQUAL_UINT8(F_INTENT_TIMEOUT, b.fsm.faults());
    TEST_ASSERT_EQUAL(1, b.io.cancels);
    TEST_ASSERT_FALSE(b.io.pending);
    b.run_until(b.now + 1000 * MS);
    TEST_ASSERT_EQUAL(0, b.n_rises);
    TEST_ASSERT_FALSE(b.cam_rec);
}

// A clip line that does not follow a start pulse of ours (button press, or a
// camera set to LVL by hand) is counted and never acted on.
static void test_stray_clip_line_is_counted_not_acted_on() {
    Bench b;
    b.run_until(500 * MS);
    TEST_ASSERT_FALSE(b.fsm.on_clip_line(b.now));
    TEST_ASSERT_EQUAL_UINT32(1, b.fsm.stray_clips());
    expect_state(b, State::Idle);
    expect_no_event(b);
    TEST_ASSERT_TRUE(b.fsm.uart_seen());
    b.intent(1, 1);
    b.run_until(b.now + 400 * MS, true, 1, 1);
    expect_event(b, EventKind::Start, Reason::None, 1);
    TEST_ASSERT_FALSE(b.fsm.on_clip_line(b.now));  // a second line mid-take
    TEST_ASSERT_EQUAL_UINT32(2, b.fsm.stray_clips());
    expect_state(b, State::Recording);
    expect_no_event(b);
}

// The operator ends the take with the camera's REC button (silent), then the
// node's stop pulse restarts the camera: its clip line inside the stop's clip
// window triggers one corrective pulse (min-high spaced), and STOP keeps the
// first stop pulse's stamp.
static void test_button_stopped_take_corrected_by_one_more_pulse() {
    Bench b;
    b.run_until(500 * MS);
    b.intent(1, 1);
    b.run_until(b.now + 400 * MS, true, 1, 1);
    expect_event(b, EventKind::Start, Reason::None, 1);
    b.press_button();
    b.run_until(b.now + 1000 * MS, true, 1, 1);
    TEST_ASSERT_FALSE(b.cam_rec);
    expect_no_event(b);
    b.intent(0, 2);
    b.run_until(b.now + 1200 * MS, true, 0, 2);
    FsmEvent e{};
    TEST_ASSERT_TRUE(b.event(e));
    TEST_ASSERT_EQUAL_STRING(kind_name(EventKind::Stop), kind_name(e.kind));
    TEST_ASSERT_EQUAL_STRING(reason_name(Reason::None), reason_name(e.reason));
    TEST_ASSERT_EQUAL_UINT8(2, e.cmd_seq);
    TEST_ASSERT_TRUE(e.tick_stamped);
    TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[1]), e.t_local_us);
    TEST_ASSERT_EQUAL(3, b.io.pulses);
    TEST_ASSERT_EQUAL(3, b.n_rises);
    TEST_ASSERT_TRUE(b.rises[2] - b.rises[1] >= static_cast<int64_t>(GPI2_EDGE_MIN_HIGH_MS) * MS);
    TEST_ASSERT_FALSE(b.cam_rec);
    TEST_ASSERT_EQUAL(2, b.clips);  // the take, and the stray clip between the two stop pulses
    TEST_ASSERT_EQUAL_UINT32(1, b.fsm.stop_corrections());
    TEST_ASSERT_EQUAL_UINT32(0, b.fsm.stray_clips());
    expect_state(b, State::Idle);
    expect_no_event(b);
    // No loop: nothing more happens.
    b.run_until(b.now + 2000 * MS, true, 0, 2);
    TEST_ASSERT_EQUAL(3, b.io.pulses);
}

// The operator starts the camera with its REC button while IDLE: the line is
// noted, not adopted. The next CAN start's first pulse stops it (silent), the
// missed-toggle recovery restarts it, and START is verified on that pulse.
static void test_button_start_while_idle_recovered_by_next_can_start() {
    Bench b;
    b.run_until(500 * MS);
    b.press_button();
    b.run_until(b.now + 1000 * MS);
    TEST_ASSERT_TRUE(b.cam_rec);
    TEST_ASSERT_TRUE(b.fsm.button_start_seen());
    TEST_ASSERT_EQUAL_UINT32(1, b.fsm.stray_clips());
    expect_no_event(b);
    TEST_ASSERT_EQUAL(0, b.io.pulses);
    b.intent(1, 1);
    TEST_ASSERT_FALSE(b.fsm.button_start_seen());
    b.run_until(b.now + 900 * MS, true, 1, 1);
    expect_event(b, EventKind::Start, Reason::None, 1);
    TEST_ASSERT_EQUAL(2, b.io.pulses);
    TEST_ASSERT_EQUAL_INT64(first_tick_after(b.rises[1]), b.fsm.start_us());
    TEST_ASSERT_TRUE(b.cam_rec);
    TEST_ASSERT_EQUAL_UINT8(0, b.fsm.faults());
    expect_no_event(b);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_boot_to_idle);
    RUN_TEST(test_happy_path_start_and_stop);
    RUN_TEST(test_edge_start_stop_cycles);
    RUN_TEST(test_missed_toggle_recovered_by_one_more_pulse);
    RUN_TEST(test_clip_missing_after_bounded_pulses_leaves_camera_recording);
    RUN_TEST(test_one_lost_line_recovers_on_the_last_pulse);
    RUN_TEST(test_intent_timeout_auto_stop_pulses);
    RUN_TEST(test_tick_lost_mid_recording_does_not_pulse);
    RUN_TEST(test_console_owns_refusal);
    RUN_TEST(test_no_change_refusals_and_seq_echo);
    RUN_TEST(test_camera_off_refusal);
    RUN_TEST(test_pulse_refused_is_gpi2_fault);
    RUN_TEST(test_pad_not_following_times_out);
    RUN_TEST(test_start_stamped_from_edge_without_tick);
    RUN_TEST(test_stop_during_starting_completes_then_stops);
    RUN_TEST(test_session_change_resets_recordings);
    RUN_TEST(test_clip_cross_check_moves_to_neighbour_tick);
    RUN_TEST(test_tick_detector_and_tracker);
    RUN_TEST(test_lost_stop_frame_repaired_by_same_seq_repeats);
    RUN_TEST(test_new_seq_during_starting_is_no_change);
    RUN_TEST(test_new_seq_during_stopping_is_no_change);
    RUN_TEST(test_stop_after_intent_timeout_is_prompt_no_change);
    RUN_TEST(test_session_change_mid_recording);
    RUN_TEST(test_start_requested_while_stopping_runs_after_the_stop);
    RUN_TEST(test_fault_entry_and_exit);
    RUN_TEST(test_intent_timeout_while_starting_cancels_a_pending_pulse);
    RUN_TEST(test_stray_clip_line_is_counted_not_acted_on);
    RUN_TEST(test_button_stopped_take_corrected_by_one_more_pulse);
    RUN_TEST(test_button_start_while_idle_recovered_by_next_can_start);
    return UNITY_END();
}
