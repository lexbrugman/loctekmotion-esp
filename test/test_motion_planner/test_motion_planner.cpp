// Host-side unit tests for DeskMotionPlanner. Run with: pio test -e native
#include <unity.h>

#include <cstdint>
#include <functional>
#include <vector>

#include "DeskMotionPlanner.h"

namespace {

// Fixed settings for every test, independent of cfg:: so the numbers stay easy
// to reason about and don't drift if the production constants change.
constexpr DeskMotionPlanner::Settings kSettings = [] {
  DeskMotionPlanner::Settings s;
  s.wake_settle = 200;
  s.command_interval = 100;
  s.move_timeout = 1000;
  s.height_stale_timeout = 300;
  s.first_report_timeout = 600;
  s.motion_window = 300;
  s.target_timeout = 500;
  s.wake_retry_interval = 150;
  s.target_deadband = 0.5f;
  s.coarse_target_deadband = 1.0f;
  s.seek_settle_delay = 200;
  s.stable_duration = 0;  // 0 = stable on the first tick with a height
  s.correction_tap_max = 300;
  s.terminal_speed_drive_min = 2000;
  s.fine_height_limit = 100.0f;
  s.speed_window = 600;
  s.speed_min_span = 250;
  s.speed_max_age = 400;
  return s;
}();

// Friendly model numbers: fallback coast = 4²/(2·2) = 4.0 cm; a measured
// 3 cm/s gives 9/(2·2) = 2.25 cm; a 1 cm error taps for √(1/25)s = 200 ms.
// Learning rates default to 0 so tests are deterministic unless a test
// switches a specific rate on.
constexpr MotionModel::Tunables kTunables = [] {
  MotionModel::Tunables s;
  s.seed_terminal_speed = 4.0f;
  s.seed_decel = 2.0f;
  s.seed_tap_gain = 25.0f;
  s.speed_learning_rate = 0.0f;
  s.decel_learning_rate = 0.0f;
  s.tap_learning_rate = 0.0f;
  s.min_terminal_speed = 0.5f;
  s.max_terminal_speed = 10.0f;
  s.min_decel = 0.2f;
  s.max_decel = 20.0f;
  s.min_tap_gain = 5.0f;
  s.max_tap_gain = 100.0f;
  return s;
}();

constexpr MotionModel::Tunables withRates(MotionModel::Tunables t, float speed_rate,
                                          float decel_rate, float tap_rate) {
  t.speed_learning_rate = speed_rate;
  t.decel_learning_rate = decel_rate;
  t.tap_learning_rate = tap_rate;
  return t;
}

// Seek tests drive for longer than kSettings's 1 s safety timeout allows.
constexpr DeskMotionPlanner::Settings withSeekTimeout(DeskMotionPlanner::Settings t) {
  t.move_timeout = 20000;
  return t;
}
constexpr DeskMotionPlanner::Settings kSeekSettings = withSeekTimeout(kSettings);

// kSeekSettings variant: non-zero stable_duration to test stability detection.
constexpr DeskMotionPlanner::Settings withStabilityDetection(DeskMotionPlanner::Settings t) {
  t.seek_settle_delay = 600;  // generous timeout; stability should fire first
  t.stable_duration = 100;
  return t;
}
constexpr DeskMotionPlanner::Settings kStabilitySettings =
    withStabilityDetection(kSeekSettings);

constexpr float kMin = 60.0f;
constexpr float kMax = 120.0f;

// "Fresh" height age for tests that aren't exercising staleness — well under
// kSettings.height_stale_timeout.
constexpr uint32_t kFresh = 0;

// Records every frame the planner asks to send, identified by its data
// pointer — each desk_cmd:: frame wraps a distinct constexpr byte array, so
// pointer identity is enough to tell them apart.
struct Recorder {
  std::vector<const uint8_t*> sent;
  void operator()(const desk_cmd::Frame& f) { sent.push_back(f.data); }
};

bool sentFrame(const Recorder& r, size_t i, const desk_cmd::Frame& expected) {
  return i < r.sent.size() && r.sent[i] == expected.data;
}

size_t countFrames(const Recorder& r, const desk_cmd::Frame& expected) {
  size_t n = 0;
  for (auto* p : r.sent) {
    if (p == expected.data) ++n;
  }
  return n;
}

// Start a drive with a long way to go, so tests of the drive itself (cadence,
// limits, safety nets) don't run into the seek's own stop decision.
void driveUp(DeskMotionPlanner& p, uint32_t now) {
  p.moveToHeight(/*target_cm=*/110.0f, now, /*has_height=*/true, /*height=*/80.0f);
}
void driveDown(DeskMotionPlanner& p, uint32_t now) {
  p.moveToHeight(/*target_cm=*/65.0f, now, /*has_height=*/true, /*height=*/95.0f);
}

}  // namespace

void test_drive_wakes_then_sends_frames_at_cadence() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  driveUp(p, 1000);
  TEST_ASSERT_EQUAL(1, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, 0, desk_cmd::Wake));
  TEST_ASSERT_TRUE(p.moving());

  p.tick(1100, false, 0.0f, kFresh);  // still settling — no movement frame yet
  TEST_ASSERT_EQUAL(1, rec.sent.size());

  p.tick(1200, false, 0.0f, kFresh);  // settled — first Up frame goes out
  TEST_ASSERT_EQUAL(2, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, 1, desk_cmd::Up));

  p.tick(1250, false, 0.0f, kFresh);  // too soon for the next cadence tick
  TEST_ASSERT_EQUAL(2, rec.sent.size());

  p.tick(1300, false, 0.0f, kFresh);  // next cadence tick
  TEST_ASSERT_EQUAL(3, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, 2, desk_cmd::Up));
}

void test_stop_halts_a_drive() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  driveDown(p, 1000);
  p.tick(1200, false, 0.0f, kFresh);
  TEST_ASSERT_TRUE(p.moving());

  p.stop();
  TEST_ASSERT_FALSE(p.moving());

  const size_t before = rec.sent.size();
  p.tick(1300, false, 0.0f, kFresh);
  TEST_ASSERT_EQUAL(before, rec.sent.size());  // no further frames once stopped
}

void test_drive_stops_at_travel_limits() {
  // A reading at/beyond a travel limit aborts the move outright (no settling,
  // no correction taps) rather than being treated as a seek arrival.
  Recorder up_rec;
  DeskMotionPlanner up(kMin, kMax, kSettings, kTunables, std::ref(up_rec));
  driveUp(up, 1000);
  up.tick(1200, /*has_height=*/true, kMax, kFresh);  // at the top of travel
  TEST_ASSERT_FALSE(up.moving());
  TEST_ASSERT_FALSE(up.seeking());

  Recorder down_rec;
  DeskMotionPlanner down(kMin, kMax, kSettings, kTunables, std::ref(down_rec));
  driveDown(down, 1000);
  down.tick(1200, /*has_height=*/true, kMin, kFresh);  // at the bottom
  TEST_ASSERT_FALSE(down.moving());
  TEST_ASSERT_FALSE(down.seeking());
}

void test_runaway_movement_stops_after_travel_timeout() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  driveUp(p, 1000);
  p.tick(1000 + kSettings.move_timeout + 1, /*has_height=*/false, 0.0f, kFresh);
  TEST_ASSERT_FALSE(p.moving());  // the safety net cut the move short
}

void test_drive_survives_a_stale_report_at_wakeup() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  // The display was asleep when the move was requested: the only height
  // report on record is long since stale (older than height_stale_timeout),
  // simply because nothing has streamed since. That must not be mistaken for
  // a mid-move stall — the desk needs a moment to wake and resume streaming.
  driveUp(p, 1000);
  p.tick(1200, /*has_height=*/true, /*height=*/80.0f,
         /*height_age=*/kSettings.height_stale_timeout + 50);
  TEST_ASSERT_TRUE(p.moving());
  TEST_ASSERT_EQUAL(2, rec.sent.size());  // wake, then the first Up frame
  TEST_ASSERT_TRUE(sentFrame(rec, 1, desk_cmd::Up));

  // Once a fresh report confirms the stream is live, staleness is tracked
  // exactly as before — see test_drive_aborts_when_height_reports_go_stale.
  p.tick(1300, /*has_height=*/true, /*height=*/80.5f, /*height_age=*/0);
  TEST_ASSERT_TRUE(p.moving());
}

void test_drive_aborts_when_height_reports_go_stale() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  driveUp(p, 1000);
  p.tick(1200, /*has_height=*/true, /*height=*/80.0f, /*height_age=*/0);
  TEST_ASSERT_TRUE(p.moving());  // under way, reports still fresh

  // Reports stop arriving: height is frozen and its age keeps growing. The
  // limit checks would go blind on a frozen value, so the planner should bail
  // out via the staleness net long before move_timeout (1000 ms) elapses.
  p.tick(1300, /*has_height=*/true, /*height=*/80.0f,
         /*height_age=*/kSettings.height_stale_timeout + 50);
  TEST_ASSERT_FALSE(p.moving());
}

void test_drive_aborts_when_no_fresh_report_ever_arrives() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  // The only report on record is stale and nothing new ever streams (dead RX
  // line, or a locked desk showing "LOC"): the staleness check never arms,
  // so the first-report deadline has to end the drive — long before
  // move_timeout (1000 ms).
  const uint32_t stale = kSettings.height_stale_timeout + 50;
  driveUp(p, 1000);
  p.tick(1000 + kSettings.first_report_timeout, /*has_height=*/true, 80.0f, stale);
  TEST_ASSERT_TRUE(p.moving());  // still within the deadline

  p.tick(1000 + kSettings.first_report_timeout + 1, /*has_height=*/true, 80.0f, stale);
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_FALSE(p.seeking());  // the whole seek is abandoned, not settled

  DeskMotionPlanner::SeekReport report;
  TEST_ASSERT_FALSE(p.takeSeekReport(report));  // an abort, so no report
}

void test_first_fresh_report_lifts_the_first_report_deadline() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  driveUp(p, 1000);
  p.tick(1300, /*has_height=*/true, 80.0f, /*height_age=*/0);  // stream is live

  // Fresh reports keep arriving past the deadline: the drive carries on.
  p.tick(1000 + kSeekSettings.first_report_timeout + 100, /*has_height=*/true, 80.5f,
         /*height_age=*/0);
  TEST_ASSERT_TRUE(p.moving());
}

void test_move_to_height_seeks_toward_target_and_stops_on_arrival() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.moveToHeight(/*target_cm=*/99.0f, /*now=*/1000, /*has_height=*/true,
                 /*height=*/80.0f);
  TEST_ASSERT_TRUE(p.moving());  // target is above current height -> seeking up

  p.tick(1200, /*has_height=*/true, /*height=*/99.0f, kFresh);  // reached the target
  TEST_ASSERT_FALSE(p.moving());
}

void test_pursuing_target_covers_the_deferred_phase() {
  // pursuingTarget() must be true from the moment a target command lands so the
  // height slider holds its setpoint immediately — including the deferred wake
  // window that precedes the live seek, which seeking() alone does not cover.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  TEST_ASSERT_FALSE(p.pursuingTarget());  // idle

  p.moveToHeight(99.0f, 1000, /*has_height=*/false, 0.0f);  // no height -> deferred
  TEST_ASSERT_TRUE(p.pursuingTarget());   // held from command receipt...
  TEST_ASSERT_FALSE(p.seeking());         // ...before the seek itself goes live

  p.tick(1100, /*has_height=*/true, /*height=*/80.0f, kFresh);  // report -> seeking
  TEST_ASSERT_TRUE(p.pursuingTarget());
  TEST_ASSERT_TRUE(p.seeking());
}

void test_pursuing_target_clears_on_stop() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, /*has_height=*/true, /*height=*/80.0f);
  TEST_ASSERT_TRUE(p.pursuingTarget());
  p.stop();
  TEST_ASSERT_FALSE(p.pursuingTarget());  // an interrupting command releases the hold
}

void test_target_reports_the_clamped_target() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.moveToHeight(kMax + 50.0f, 1000, /*has_height=*/true, 80.0f);
  TEST_ASSERT_TRUE(p.pursuingTarget());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, kMax, p.target());

  // Also while still waiting for a first height report.
  Recorder rec2;
  DeskMotionPlanner q(kMin, kMax, kSettings, kTunables, std::ref(rec2));
  q.moveToHeight(kMin - 10.0f, 1000, /*has_height=*/false, 0.0f);
  TEST_ASSERT_TRUE(q.pursuingTarget());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, kMin, q.target());
}

void test_move_to_height_within_deadband_does_not_move() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, /*has_height=*/true, /*height=*/98.8f);  // within 0.5 cm
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_FALSE(p.pursuingTarget());  // so the slider echoes the live height
  TEST_ASSERT_TRUE(rec.sent.empty());  // already there — nothing sent at all
}

void test_move_to_height_defers_until_a_height_is_known() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, /*has_height=*/false, 0.0f);
  TEST_ASSERT_FALSE(p.moving());                        // nothing to seek from yet
  TEST_ASSERT_TRUE(sentFrame(rec, 0, desk_cmd::Wake));  // woke to elicit a report

  p.tick(1100, /*has_height=*/true, /*height=*/80.0f, kFresh);  // a report arrives
  TEST_ASSERT_TRUE(p.moving());                         // deferred target now resumed
}

void test_move_to_height_rewakes_periodically_while_awaiting_report() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, /*has_height=*/false, 0.0f);
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Wake));  // initial wake

  p.tick(1100, false, 0.0f, kFresh);  // under the 150 ms retry cadence — not yet
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Wake));

  p.tick(1160, false, 0.0f, kFresh);  // 160 ms since the first wake — nudge it again
  TEST_ASSERT_EQUAL(2, countFrames(rec, desk_cmd::Wake));

  p.tick(1300, false, 0.0f, kFresh);  // only 140 ms since the last nudge — not yet
  TEST_ASSERT_EQUAL(2, countFrames(rec, desk_cmd::Wake));

  p.tick(1320, false, 0.0f, kFresh);  // 160 ms since the last nudge — retry again
  TEST_ASSERT_EQUAL(3, countFrames(rec, desk_cmd::Wake));

  // Still well inside target_timeout (500 ms) — a late report still resumes.
  p.tick(1400, /*has_height=*/true, /*height=*/80.0f, kFresh);
  TEST_ASSERT_TRUE(p.moving());
}

void test_move_to_height_gives_up_if_no_height_report_arrives() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, false, 0.0f);
  p.tick(1000 + kSettings.target_timeout + 1, false, 0.0f, kFresh);
  TEST_ASSERT_FALSE(p.moving());  // gave up waiting

  // A late height report doesn't resurrect the abandoned target.
  p.tick(1000 + kSettings.target_timeout + 100, true, 80.0f, kFresh);
  TEST_ASSERT_FALSE(p.moving());
}

void test_one_shot_command_wakes_then_sends_after_settle() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.issue(desk_cmd::Preset1, 1000);
  TEST_ASSERT_TRUE(sentFrame(rec, 0, desk_cmd::Wake));

  p.tick(1100, false, 0.0f, kFresh);  // still settling
  TEST_ASSERT_EQUAL(1, rec.sent.size());

  p.tick(1200, false, 0.0f, kFresh);  // settled — the command itself goes out
  TEST_ASSERT_EQUAL(2, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, 1, desk_cmd::Preset1));
}

void test_one_shot_command_cancels_an_in_progress_move() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  driveUp(p, 1000);
  p.tick(1200, false, 0.0f, kFresh);
  TEST_ASSERT_TRUE(p.moving());

  p.issue(desk_cmd::Sit, 1300);
  TEST_ASSERT_FALSE(p.moving());  // presets move the desk autonomously
}

void test_halt_cancels_the_desks_own_travel() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  // A preset is under way: the desk moves on its own, the planner is idle.
  p.issue(desk_cmd::Preset1, 1000);
  p.tick(1200, true, 80.0f, kFresh);
  p.tick(1300, true, 80.3f, kFresh);
  TEST_ASSERT_FALSE(p.busy());

  // stop() sends nothing; halt() wakes the desk...
  const size_t before = rec.sent.size();
  p.stop();
  TEST_ASSERT_EQUAL(before, rec.sent.size());
  p.halt(1400);
  TEST_ASSERT_EQUAL(before + 1, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, before, desk_cmd::Wake));
  TEST_ASSERT_TRUE(p.busy());

  // ...and sends the cancel key once the wake has settled, the desk still
  // travelling.
  p.tick(1500, true, 80.6f, kFresh);
  TEST_ASSERT_EQUAL(before + 1, rec.sent.size());  // still settling
  p.tick(1400 + kSettings.wake_settle, true, 80.9f, kFresh);
  TEST_ASSERT_EQUAL(before + 2, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, before + 1, desk_cmd::Cancel));
  TEST_ASSERT_FALSE(p.busy());
}

void test_halt_skips_the_cancel_if_travel_ended_while_settling() {
  // The desk stops by itself during the wake settle: by then the cancel key
  // would start a preset move, so it must not go out.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.tick(1000, true, 80.0f, kFresh);
  p.tick(1300, true, 80.3f, kFresh);  // last movement

  p.halt(1450);  // still within motion_window: wake, cancel pending
  TEST_ASSERT_EQUAL(1, rec.sent.size());
  p.tick(1450 + kSettings.wake_settle, true, 80.3f, kFresh);  // no change since 1300
  TEST_ASSERT_EQUAL(1, rec.sent.size());
  TEST_ASSERT_EQUAL(0, countFrames(rec, desk_cmd::Cancel));
}

void test_a_new_command_drops_a_pending_cancel() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.tick(1000, true, 80.0f, kFresh);
  p.tick(1100, true, 80.3f, kFresh);
  p.halt(1150);

  // A preset pressed during the settle replaces the cancel (it cancels the
  // travel itself)...
  p.issue(desk_cmd::Preset2, 1200);
  p.tick(1150 + kSettings.wake_settle, true, 80.6f, kFresh);
  TEST_ASSERT_EQUAL(0, countFrames(rec, desk_cmd::Cancel));

  // ...and a plain stop() drops it too.
  Recorder rec2;
  DeskMotionPlanner q(kMin, kMax, kSettings, kTunables, std::ref(rec2));
  q.tick(1000, true, 80.0f, kFresh);
  q.tick(1100, true, 80.3f, kFresh);
  q.halt(1150);
  q.stop();
  q.tick(1150 + kSettings.wake_settle, true, 80.6f, kFresh);
  TEST_ASSERT_EQUAL(0, countFrames(rec2, desk_cmd::Cancel));
}

void test_a_second_stop_during_the_same_travel_sends_no_second_cancel() {
  // STOP pressed twice: the first cancel stops the travel, and the desk is
  // still decelerating when the second STOP arrives. A second cancel would
  // reach an idle box and start a move to that preset.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.tick(1000, true, 80.0f, kFresh);
  p.tick(1100, true, 80.3f, kFresh);  // travel under way
  p.halt(1150);
  p.tick(1150 + kSettings.wake_settle, true, 80.5f, kFresh);  // cancel goes out
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Cancel));

  p.tick(1400, true, 80.6f, kFresh);  // coming to rest
  const size_t before = rec.sent.size();
  p.halt(1450);
  TEST_ASSERT_EQUAL(before, rec.sent.size());  // not even a wake
  p.tick(1450 + kSettings.wake_settle, true, 80.7f, kFresh);
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Cancel));
}

void test_a_new_travel_can_be_cancelled_again() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.tick(1000, true, 80.0f, kFresh);
  p.tick(1100, true, 80.3f, kFresh);
  p.halt(1150);
  p.tick(1150 + kSettings.wake_settle, true, 80.5f, kFresh);
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Cancel));

  // The desk comes to rest, then a new travel starts (a handset preset).
  const uint32_t again = 1350 + kSettings.motion_window + 1000;
  p.tick(again, true, 82.0f, kFresh);
  p.tick(again + 100, true, 82.3f, kFresh);
  p.halt(again + 150);
  p.tick(again + 150 + kSettings.wake_settle, true, 82.6f, kFresh);
  TEST_ASSERT_EQUAL(2, countFrames(rec, desk_cmd::Cancel));
}

void test_a_key_sent_before_the_millis_rollover_does_not_block_a_later_cancel() {
  // A preset pressed from HA shortly before millis() wraps must not count as
  // "sent during this travel" for travel that starts after the wrap.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  const uint32_t before_wrap = 0xffff0000u;
  p.tick(before_wrap, true, 80.0f, kFresh);
  p.issue(desk_cmd::Preset2, before_wrap);
  p.tick(before_wrap + kSettings.wake_settle, true, 80.0f, kFresh);  // key goes out
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Preset2));

  // After the wrap, a handset preset sets the desk travelling.
  p.tick(100000, true, 81.0f, kFresh);
  p.tick(100100, true, 81.3f, kFresh);
  p.halt(100150);
  p.tick(100150 + kSettings.wake_settle, true, 81.9f, kFresh);
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Cancel));
}

void test_stop_after_a_preset_cancelled_the_travel_sends_no_cancel() {
  // A preset pressed from HA during travel cancels it too (that's how the
  // box behaves); a STOP right after must not add a key of its own.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.tick(1000, true, 80.0f, kFresh);
  p.tick(1100, true, 80.3f, kFresh);  // travel under way
  p.issue(desk_cmd::Preset2, 1150);
  p.tick(1150 + kSettings.wake_settle, true, 80.5f, kFresh);  // preset key out
  TEST_ASSERT_EQUAL(1, countFrames(rec, desk_cmd::Preset2));

  p.halt(1400);
  p.tick(1400 + kSettings.wake_settle, true, 80.7f, kFresh);
  TEST_ASSERT_EQUAL(0, countFrames(rec, desk_cmd::Cancel));
}

void test_a_slider_command_replaces_a_queued_preset() {
  // Preset pressed, then a slider move before the preset has gone out; with
  // no height known yet the slider move waits — the preset must not fire.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.issue(desk_cmd::Preset2, 1000);
  p.moveToHeight(90.0f, 1050, /*has_height=*/false, 0.0f);
  p.tick(1000 + kSettings.wake_settle, /*has_height=*/false, 0.0f, kFresh);
  TEST_ASSERT_EQUAL(0, countFrames(rec, desk_cmd::Preset2));
  TEST_ASSERT_TRUE(p.pursuingTarget());
}

void test_halt_leaves_an_idle_desk_alone() {
  // On an idle desk the cancel key would start a preset move, so it must not
  // be sent: neither long after the last movement...
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.tick(1000, true, 80.0f, kFresh);
  p.tick(1100, true, 80.3f, kFresh);
  p.halt(1100 + kSettings.motion_window + 1);
  TEST_ASSERT_EQUAL(0, rec.sent.size());

  // ...nor right after the first report after boot, which isn't movement.
  Recorder boot_rec;
  DeskMotionPlanner boot(kMin, kMax, kSettings, kTunables, std::ref(boot_rec));
  boot.tick(1000, true, 80.0f, kFresh);
  boot.halt(1010);
  TEST_ASSERT_EQUAL(0, boot_rec.sent.size());
}

void test_halt_of_our_own_drive_only_stops_sending() {
  // The desk moves because we drive it: stopping our frames halts it, and a
  // cancel key would start a preset move as it coasts.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  driveUp(p, 1000);
  p.tick(1200, true, 80.0f, kFresh);
  p.tick(1300, true, 80.3f, kFresh);

  const size_t before = rec.sent.size();
  p.halt(1350);
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_FALSE(p.busy());
  TEST_ASSERT_EQUAL(before, rec.sent.size());
  p.tick(1450, true, 80.5f, kFresh);  // coasting: still nothing sent
  TEST_ASSERT_EQUAL(before, rec.sent.size());
}

void test_a_held_command_replaces_a_seek() {
  // Child lock pressed mid-seek: the hold takes over, the seek is gone (it
  // no longer counts as pursuing a target) and no drive frames go out.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));
  driveUp(p, 1000);
  p.tick(1200, true, 80.0f, kFresh);
  TEST_ASSERT_TRUE(p.pursuingTarget());

  p.holdCommand(desk_cmd::ChildLock, 1300, /*duration=*/500);
  TEST_ASSERT_FALSE(p.pursuingTarget());
  TEST_ASSERT_FALSE(p.moving());
  const size_t ups = countFrames(rec, desk_cmd::Up);
  p.tick(1500, true, 80.0f, kFresh);
  p.tick(1600, true, 80.0f, kFresh);
  TEST_ASSERT_EQUAL(ups, countFrames(rec, desk_cmd::Up));
  TEST_ASSERT_TRUE(countFrames(rec, desk_cmd::ChildLock) > 0);
}

void test_a_held_command_replaces_a_seek_awaiting_its_height() {
  // A seek still waiting for a first height report must not start once the
  // report arrives if a held command has replaced it in the meantime.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  p.moveToHeight(90.0f, 1000, /*has_height=*/false, 0.0f);
  p.holdCommand(desk_cmd::ChildLock, 1100, /*duration=*/500);
  TEST_ASSERT_FALSE(p.pursuingTarget());

  p.tick(1300, /*has_height=*/true, 80.0f, kFresh);
  TEST_ASSERT_FALSE(p.seeking());
  TEST_ASSERT_EQUAL(0, countFrames(rec, desk_cmd::Up));
}

void test_busy_covers_every_kind_of_pending_work() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));
  TEST_ASSERT_FALSE(p.busy());

  p.issue(desk_cmd::Preset1, 1000);  // one-shot awaiting its wake settle
  TEST_ASSERT_TRUE(p.busy());
  p.tick(1200, false, 0.0f, kFresh);  // fired
  TEST_ASSERT_FALSE(p.busy());

  p.moveToHeight(90.0f, 2000, /*has_height=*/false, 0.0f);  // deferred seek
  TEST_ASSERT_TRUE(p.busy());
  p.stop();
  TEST_ASSERT_FALSE(p.busy());

  driveUp(p, 3000);  // active seek
  TEST_ASSERT_TRUE(p.busy());
  p.stop();

  p.holdCommand(desk_cmd::ChildLock, 4000, /*duration=*/500);  // held command
  TEST_ASSERT_TRUE(p.busy());
  p.tick(4500, false, 0.0f, kFresh);  // hold elapsed
  TEST_ASSERT_FALSE(p.busy());
}

void test_stop_cancels_a_pending_one_shot() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  p.issue(desk_cmd::Preset1, 1000);
  p.stop();  // STOP arrives within the wake-settle window

  p.tick(1300, false, 0.0f, kFresh);  // past fire_at — must stay silent
  TEST_ASSERT_EQUAL(0, countFrames(rec, desk_cmd::Preset1));
}

void test_held_command_repeats_at_cadence_then_stops() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSettings, kTunables, std::ref(rec));

  // Mirrors holding a handset button: wake, settle, then resend the frame at
  // the movement cadence for the requested duration before releasing.
  p.holdCommand(desk_cmd::ChildLock, 1000, /*duration=*/320);
  TEST_ASSERT_TRUE(sentFrame(rec, 0, desk_cmd::Wake));
  TEST_ASSERT_FALSE(p.moving());  // a held command isn't "moving" the desk

  p.tick(1100, false, 0.0f, kFresh);  // still settling
  TEST_ASSERT_EQUAL(1, rec.sent.size());

  p.tick(1200, false, 0.0f, kFresh);  // settled — first hold frame goes out
  TEST_ASSERT_EQUAL(2, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, 1, desk_cmd::ChildLock));

  p.tick(1300, false, 0.0f, kFresh);  // next cadence tick — repeats
  TEST_ASSERT_EQUAL(3, rec.sent.size());
  TEST_ASSERT_TRUE(sentFrame(rec, 2, desk_cmd::ChildLock));

  p.tick(1400, false, 0.0f, kFresh);  // hold_duration elapsed — releases
  TEST_ASSERT_EQUAL(3, rec.sent.size());
  TEST_ASSERT_EQUAL(2, countFrames(rec, desk_cmd::ChildLock));
}

// ---------------------------------------------------------------------------
// Physics-based seek tests. Model numbers (see kTunables): fallback coast at
// terminal speed 4 cm/s with decel 2 cm/s² = 4.0 cm; a measured 3 cm/s gives
// 2.25 cm; a 1 cm error taps √(1/25) s = 200 ms (gain 25).
// ---------------------------------------------------------------------------

void test_seek_stops_early_by_fallback_coast_without_speed_estimate() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, true, 90.0f);

  // Two samples 100 ms apart are under the estimator's 250 ms min span, so
  // the coast prediction falls back to terminal speed: 4 cm.
  p.tick(1200, true, 90.0f, kFresh);  // 90 + 4 = 94 < 99 -> keep driving
  TEST_ASSERT_TRUE(p.moving());

  p.tick(1300, true, 95.1f, kFresh);  // 95.1 + 4 >= 99 -> stop and settle
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_TRUE(p.seeking());

  // Settles within the deadband (|98.8 - 99| <= 0.5) — seek complete.
  p.tick(1500, true, 98.8f, kFresh);
  TEST_ASSERT_FALSE(p.seeking());
}

void test_seek_uses_measured_speed_to_shrink_the_coast_prediction() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  // Heights rise 0.3 cm per 100 ms tick = a measured 3 cm/s, predicting a
  // 2.25 cm coast — tighter than the 4 cm terminal-speed fallback.
  p.moveToHeight(99.0f, 1000, true, 94.0f);
  uint32_t t = 1100;
  float h = 94.3f;
  // The fallback would stop at 95+ (95 + 4 >= 99); with the measured speed
  // the drive must continue until 96.75 (h + 2.25 >= 99).
  while (t <= 1900) {
    p.tick(t, true, h, kFresh);
    TEST_ASSERT_TRUE(p.moving());  // still short of the measured-coast stop
    t += 100;
    h += 0.3f;
  }

  p.tick(2000, true, 97.0f, kFresh);  // 97.0 + 2.25 >= 99 -> stop
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_TRUE(p.seeking());  // settling now
}

void test_seek_sizes_correction_taps_quadratically() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, true, 90.0f);
  p.tick(1300, true, 95.1f, kFresh);  // fallback stop (95.1 + 4 >= 99)

  // Settle reads 97.0: error 2.0 cm -> tap = √(2/25) s = 282 ms (not the
  // 400 ms a linear 200 ms/cm rule would give).
  p.tick(1500, true, 97.0f, kFresh);
  TEST_ASSERT_TRUE(p.moving());  // correction tap drive running
  TEST_ASSERT_TRUE(p.seeking());

  p.tick(1700, true, 97.5f, kFresh);  // 1700 < 1500+282 -> tap still driving
  TEST_ASSERT_TRUE(p.moving());

  p.tick(1800, true, 97.9f, kFresh);  // past 1782 -> tap over, settling again
  TEST_ASSERT_FALSE(p.moving());

  p.tick(2000, true, 98.7f, kFresh);  // |98.7 - 99| <= 0.5 -> done
  TEST_ASSERT_FALSE(p.seeking());
}

void test_seek_learns_decel_from_the_observed_coast() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings,
                      withRates(kTunables, 0.0f, /*decel_rate=*/1.0f, 0.0f),
                      std::ref(rec));

  // Same drive profile as the measured-speed test: stops at 97.0 doing 3 cm/s.
  p.moveToHeight(99.0f, 1000, true, 94.0f);
  uint32_t t = 1100;
  float h = 94.3f;
  while (t <= 1900) {
    p.tick(t, true, h, kFresh);
    t += 100;
    h += 0.3f;
  }
  p.tick(2000, true, 97.0f, kFresh);
  TEST_ASSERT_FALSE(p.moving());

  // Observed coast 97.0 -> 98.5 = 1.5 cm at 3 cm/s: decel = 9/(2·1.5) = 3.0.
  // With a learning rate of 1.0 the new value replaces the 2.0 seed outright.
  p.tick(2200, true, 98.5f, kFresh);
  TEST_ASSERT_FALSE(p.seeking());  // 0.5 error is within the deadband
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, p.learnedState().decel_up);
  // The 1 s drive is under terminal_speed_drive_min — terminal speed untouched.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, p.learnedState().terminal_speed_up);
}

void test_seek_learns_terminal_speed_after_a_long_drive() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings,
                      withRates(kTunables, /*speed_rate=*/1.0f, 0.0f, 0.0f),
                      std::ref(rec));

  // A long climb at a steady measured 3 cm/s: the drive runs ~5.6 s, well
  // past terminal_speed_drive_min (2 s), so the stop speed counts as a
  // terminal-speed observation.
  p.moveToHeight(99.0f, 1000, true, 80.0f);
  uint32_t t = 1100;
  float h = 80.3f;
  while (p.moving() && t < 10000) {
    p.tick(t, true, h, kFresh);
    t += 100;
    h += 0.3f;
  }
  TEST_ASSERT_FALSE(p.moving());  // stopped by the predicted coast, not timeout
  TEST_ASSERT_TRUE(p.seeking());

  p.tick(t + 200, true, 98.9f, kFresh);  // settle within deadband
  TEST_ASSERT_FALSE(p.seeking());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, p.learnedState().terminal_speed_up);
}

void test_seek_learning_is_gated_above_the_fine_resolution_limit() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings,
                      withRates(kTunables, 1.0f, 1.0f, 1.0f), std::ref(rec));

  // Everything above 100 cm reports whole centimetres only: the estimator
  // refuses those samples (fallback speed applies) and the settle-phase
  // learning must skip its update entirely.
  p.moveToHeight(110.0f, 1000, true, 95.0f);
  p.tick(1200, true, 95.0f, kFresh);
  p.tick(1300, true, 99.5f, kFresh);
  p.tick(1400, true, 101.0f, kFresh);  // coarse sample resets the estimator
  p.tick(1500, true, 103.0f, kFresh);
  p.tick(1600, true, 106.5f, kFresh);  // 106.5 + 4 >= 110 -> settle
  TEST_ASSERT_FALSE(p.moving());

  p.tick(1800, true, 108.0f, kFresh);  // settle fires; error 2.0 -> tap
  TEST_ASSERT_TRUE(p.moving());
  // No decel/terminal learning happened: the stop speed was the fallback and
  // the endpoints sit in coarse territory.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, p.learnedState().decel_up);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, p.learnedState().terminal_speed_up);

  p.tick(2100, true, 108.5f, kFresh);  // tap over (282 ms) -> settling
  TEST_ASSERT_FALSE(p.moving());
  p.tick(2300, true, 109.0f, kFresh);  // tap moved 1.0 cm — but above 100 cm
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, p.learnedState().tap_gain_up);
}

void test_seek_stop_decision_runs_between_command_frames() {
  // The reached check must fire on the tick a satisfying height report
  // arrives, not be held until the next command-frame slot — that delay is a
  // late stop of up to a full command interval, i.e. a built-in overshoot.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, true, 90.0f);
  p.tick(1200, true, 94.0f, kFresh);  // frame slot: 94 + 4 < 99 -> keep driving
  TEST_ASSERT_TRUE(p.moving());       // next frame not due until 1300

  p.tick(1250, true, 95.5f, kFresh);  // mid-interval report: 95.5 + 4 >= 99
  TEST_ASSERT_FALSE(p.moving());      // stops now, not at the 1300 frame slot
  TEST_ASSERT_TRUE(p.seeking());      // settling
}

void test_correction_tap_ends_at_its_computed_duration() {
  // A tap's end must be honoured to tick resolution, not rounded up to the
  // next command-frame slot — otherwise actual tap durations quantize to the
  // frame cadence and the learned quadratic gain is fitted to noise.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, true, 90.0f);
  p.tick(1300, true, 95.1f, kFresh);  // fallback stop (95.1 + 4 >= 99)
  p.tick(1500, true, 97.0f, kFresh);  // settle: error 2.0 -> 282 ms tap (ends 1782)
  TEST_ASSERT_TRUE(p.moving());

  p.tick(1700, true, 97.5f, kFresh);  // tap frame sent; next slot would be 1800
  TEST_ASSERT_TRUE(p.moving());

  p.tick(1785, true, 97.8f, kFresh);  // past 1782 -> tap ends now, not at 1800
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_TRUE(p.seeking());  // settling after the tap

  p.tick(2000, true, 98.7f, kFresh);  // |98.7 - 99| <= 0.5 -> done
  TEST_ASSERT_FALSE(p.seeking());
}

void test_seek_dead_reckons_between_height_reports() {
  // The display only reports every ~100 ms; the stop must fire at the
  // *predicted* crossing between reports, not wait for the report that
  // confirms it. Learning then measures the coast from the dead-reckoned
  // cut-off position, not the stale report.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings,
                      withRates(kTunables, 0.0f, /*decel_rate=*/1.0f, 0.0f),
                      std::ref(rec));

  // Steady measured 3 cm/s climb; reports every 100 ms. The drive starts low
  // enough that the early fallback-coast phase (estimator not yet valid)
  // can't trip the stop.
  p.moveToHeight(98.6f, 1000, true, 90.0f);
  uint32_t t = 1100;
  float h = 90.3f;
  float last_h = h;
  while (t <= 3000) {
    p.tick(t, true, h, kFresh);
    last_h = h;
    t += 100;
    h += 0.3f;
  }
  // Last report 96.0 at 3000: 96.0 + 2.25 < 98.6 -> still driving.
  TEST_ASSERT_TRUE(p.moving());

  // No new report, but 150 ms later dead reckoning puts the desk at
  // 96.0 + 3·0.15 = 96.45: 96.45 + 2.25 >= 98.6 -> stop mid-interval.
  p.tick(3150, true, last_h, kFresh);
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_TRUE(p.seeking());

  // Settles at 98.2: coast measured from the dead-reckoned 96.45, not the
  // 96.0 report = 1.75 cm at 3 cm/s -> decel 9/(2·1.75) = 2.57 (rate 1.0
  // replaces the 2.0 seed outright). |98.2 - 98.6| <= 0.5 -> done.
  p.tick(3350, true, 98.2f, kFresh);
  TEST_ASSERT_FALSE(p.seeking());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.57f, p.learnedState().decel_up);
}

void test_coarse_zone_widens_the_deadband() {
  // At/above fine_height_limit the display reports whole centimetres, so the
  // fine deadband (0.5 here) can be unsatisfiable: a target of 110.9 reads as
  // 110 (diff 0.9) or 111 (diff 0.1... but after a tap lands at 110.6 it reads
  // 111 only past 110.5) and the planner would ping-pong between the two
  // readings. The coarse deadband (1.0 here) accepts the nearest reading.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  // Already as close as a whole-cm reading can get: no movement at all.
  p.moveToHeight(110.9f, 1000, true, 110.0f);
  TEST_ASSERT_FALSE(p.moving());
  TEST_ASSERT_TRUE(rec.sent.empty());

  // A seek settling in the coarse zone accepts within the coarse deadband
  // instead of starting a correction tap.
  p.moveToHeight(110.9f, 2000, true, 105.0f);
  TEST_ASSERT_TRUE(p.moving());
  p.tick(2200, true, 107.0f, kFresh);  // 107 + 4 >= 110.9 -> settling
  TEST_ASSERT_FALSE(p.moving());
  p.tick(2400, true, 110.0f, kFresh);  // |110 - 110.9| = 0.9 <= 1.0 -> done
  TEST_ASSERT_FALSE(p.seeking());
}

void test_seek_waits_for_height_stability_before_sampling() {
  // Verifies that the settle phase waits until height stops changing for
  // stable_duration ms before firing, rather than sampling a mid-coast reading.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kStabilitySettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, true, 80.0f);
  p.tick(1300, true, 95.1f, kFresh);  // fallback stop -> settling

  // Height is still coasting — keeps changing, so stability resets each tick.
  p.tick(1400, true, 96.5f, kFresh);
  TEST_ASSERT_FALSE(p.moving());  // settling, not tapping

  p.tick(1500, true, 97.2f, kFresh);
  TEST_ASSERT_FALSE(p.moving());  // still coasting

  // Height stable for 100 ms: settle fires, 1.8 cm outside deadband -> tap.
  p.tick(1600, true, 97.2f, kFresh);
  TEST_ASSERT_TRUE(p.moving());  // correction tap now running
}

void test_coarse_zone_settle_waits_out_the_full_delay() {
  // Whole-centimetre readings can hold one value well past stable_duration
  // while the desk is still coasting, so in the coarse zone only
  // seek_settle_delay ends the settle.
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kStabilitySettings, kTunables, std::ref(rec));

  p.moveToHeight(115.0f, 1000, true, 105.0f);
  p.tick(1200, true, 111.0f, kFresh);  // 111 + 4 >= 115 -> settling
  TEST_ASSERT_FALSE(p.moving());

  p.tick(1300, true, 113.0f, kFresh);
  p.tick(1600, true, 113.0f, kFresh);  // unchanged for 300 ms (> stable_duration)
  TEST_ASSERT_TRUE(p.seeking());       // ...but still settling

  p.tick(1700, true, 114.0f, kFresh);  // the coast's last step
  p.tick(1799, true, 114.0f, kFresh);
  TEST_ASSERT_TRUE(p.seeking());

  p.tick(1800, true, 114.0f, kFresh);  // seek_settle_delay after cut-off
  TEST_ASSERT_FALSE(p.seeking());      // |114 - 115| <= 1.0 -> done
  DeskMotionPlanner::SeekReport r{};
  TEST_ASSERT_TRUE(p.takeSeekReport(r));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 114.0f, r.settled_height);
}

void test_completed_seek_yields_a_report_once() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  DeskMotionPlanner::SeekReport r{};
  TEST_ASSERT_FALSE(p.takeSeekReport(r));  // nothing completed yet

  p.moveToHeight(99.0f, 1000, true, 90.0f);
  p.tick(1300, true, 95.1f, kFresh);       // fallback stop: predicted coast 4.0
  TEST_ASSERT_FALSE(p.takeSeekReport(r));  // still settling — not complete
  p.tick(1500, true, 97.0f, kFresh);       // settle: obs coast 1.9; err 2.0 -> tap
  p.tick(1800, true, 97.9f, kFresh);       // tap over -> settling again
  p.tick(2000, true, 98.7f, kFresh);       // |98.7 - 99| <= 0.5 -> complete
  TEST_ASSERT_FALSE(p.seeking());

  TEST_ASSERT_TRUE(p.takeSeekReport(r));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 99.0f, r.target);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 90.0f, r.start_height);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 95.1f, r.stop_height);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, r.stop_speed);  // terminal fallback
  TEST_ASSERT_FALSE(r.stop_speed_measured);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, r.predicted_coast);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.9f, r.observed_coast);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 98.7f, r.settled_height);
  TEST_ASSERT_EQUAL(1, r.correction_taps);
  TEST_ASSERT_EQUAL(1000, r.duration_ms);

  TEST_ASSERT_FALSE(p.takeSeekReport(r));  // one-shot: consumed above
}

void test_aborted_seek_yields_no_report() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  p.moveToHeight(99.0f, 1000, true, 90.0f);
  p.tick(1200, true, 91.0f, kFresh);  // driving
  p.stop();                           // user STOP mid-seek

  DeskMotionPlanner::SeekReport r{};
  TEST_ASSERT_FALSE(p.takeSeekReport(r));
}

void test_set_learned_state_sanitizes_implausible_values() {
  Recorder rec;
  DeskMotionPlanner p(kMin, kMax, kSeekSettings, kTunables, std::ref(rec));

  // A restore from a missing/corrupt flash file arrives as zeros.
  DeskMotionPlanner::LearnedState bad{};
  p.setLearnedState(bad);

  const auto s = p.learnedState();
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, s.terminal_speed_up);  // back to seed
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, s.decel_down);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, s.tap_gain_up);

  // Plausible values pass through untouched.
  DeskMotionPlanner::LearnedState good{};
  good.terminal_speed_up = 3.1f;
  good.terminal_speed_down = 3.4f;
  good.decel_up = 1.5f;
  good.decel_down = 2.2f;
  good.tap_gain_up = 18.0f;
  good.tap_gain_down = 30.0f;
  p.setLearnedState(good);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.1f, p.learnedState().terminal_speed_up);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.5f, p.learnedState().decel_up);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 30.0f, p.learnedState().tap_gain_down);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_drive_wakes_then_sends_frames_at_cadence);
  RUN_TEST(test_stop_halts_a_drive);
  RUN_TEST(test_drive_stops_at_travel_limits);
  RUN_TEST(test_runaway_movement_stops_after_travel_timeout);
  RUN_TEST(test_drive_survives_a_stale_report_at_wakeup);
  RUN_TEST(test_drive_aborts_when_height_reports_go_stale);
  RUN_TEST(test_drive_aborts_when_no_fresh_report_ever_arrives);
  RUN_TEST(test_first_fresh_report_lifts_the_first_report_deadline);
  RUN_TEST(test_move_to_height_seeks_toward_target_and_stops_on_arrival);
  RUN_TEST(test_pursuing_target_covers_the_deferred_phase);
  RUN_TEST(test_pursuing_target_clears_on_stop);
  RUN_TEST(test_target_reports_the_clamped_target);
  RUN_TEST(test_move_to_height_within_deadband_does_not_move);
  RUN_TEST(test_move_to_height_defers_until_a_height_is_known);
  RUN_TEST(test_move_to_height_rewakes_periodically_while_awaiting_report);
  RUN_TEST(test_move_to_height_gives_up_if_no_height_report_arrives);
  RUN_TEST(test_one_shot_command_wakes_then_sends_after_settle);
  RUN_TEST(test_one_shot_command_cancels_an_in_progress_move);
  RUN_TEST(test_halt_cancels_the_desks_own_travel);
  RUN_TEST(test_halt_skips_the_cancel_if_travel_ended_while_settling);
  RUN_TEST(test_a_new_command_drops_a_pending_cancel);
  RUN_TEST(test_a_second_stop_during_the_same_travel_sends_no_second_cancel);
  RUN_TEST(test_a_new_travel_can_be_cancelled_again);
  RUN_TEST(test_a_key_sent_before_the_millis_rollover_does_not_block_a_later_cancel);
  RUN_TEST(test_stop_after_a_preset_cancelled_the_travel_sends_no_cancel);
  RUN_TEST(test_a_slider_command_replaces_a_queued_preset);
  RUN_TEST(test_halt_leaves_an_idle_desk_alone);
  RUN_TEST(test_halt_of_our_own_drive_only_stops_sending);
  RUN_TEST(test_a_held_command_replaces_a_seek);
  RUN_TEST(test_a_held_command_replaces_a_seek_awaiting_its_height);
  RUN_TEST(test_busy_covers_every_kind_of_pending_work);
  RUN_TEST(test_stop_cancels_a_pending_one_shot);
  RUN_TEST(test_held_command_repeats_at_cadence_then_stops);
  RUN_TEST(test_seek_stops_early_by_fallback_coast_without_speed_estimate);
  RUN_TEST(test_seek_uses_measured_speed_to_shrink_the_coast_prediction);
  RUN_TEST(test_seek_sizes_correction_taps_quadratically);
  RUN_TEST(test_seek_learns_decel_from_the_observed_coast);
  RUN_TEST(test_seek_learns_terminal_speed_after_a_long_drive);
  RUN_TEST(test_seek_learning_is_gated_above_the_fine_resolution_limit);
  RUN_TEST(test_seek_stop_decision_runs_between_command_frames);
  RUN_TEST(test_correction_tap_ends_at_its_computed_duration);
  RUN_TEST(test_seek_dead_reckons_between_height_reports);
  RUN_TEST(test_coarse_zone_widens_the_deadband);
  RUN_TEST(test_seek_waits_for_height_stability_before_sampling);
  RUN_TEST(test_coarse_zone_settle_waits_out_the_full_delay);
  RUN_TEST(test_completed_seek_yields_a_report_once);
  RUN_TEST(test_aborted_seek_yields_no_report);
  RUN_TEST(test_set_learned_state_sanitizes_implausible_values);
  return UNITY_END();
}
