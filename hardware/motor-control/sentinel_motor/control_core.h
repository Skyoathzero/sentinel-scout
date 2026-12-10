#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

namespace ss {

static const char FIRMWARE_NAME[] = "sentinel_motor";
static const int FIRMWARE_VERSION = 2;

static const int WHEEL_COUNT = 4;
static const int SIDE_COUNT = 2;
static const int WHEELS_PER_SIDE = 2;

static const uint16_t PWM_MAX = 1023;
static const int32_t MAX_SPEED_MM_S = 600;
static const float ACCEL_MM_S2 = 1500.0f;
static const uint32_t CMD_TIMEOUT_MS = 500;
static const uint32_t ARM_GRACE_MS = 3000;
static const uint32_t ARM_SETTLE_MS = 250;
static const float DUTY_RISE_PER_S = 2046.0f;
static const uint32_t LONGEST_RISE_INTERVAL_MS = 50;
static const uint32_t MAX_RUN_MS = 10000;
static const uint32_t MAX_PWM_RUN_MS = 5000;
static const uint32_t BRAKE_HOLD_MS = 500;
static const int32_t MAX_OPEN_LOOP_PERCENT = 100;
static const uint16_t STALL_DUTY = 600;
static const uint16_t STALL_MS = 600;
static const uint32_t STALL_TIMER_CEILING_MS = 60000;
static const float STALL_MIN_MM_S = 20.0f;
static const size_t MAX_LINE = 32;
static const float WHEEL_CIRC_MM = 204.2f;
static const float SPEED_FILTER_WEIGHT = 0.5f;
static const float MILLISECONDS_PER_SECOND = 1000.0f;
static const float GAIN_SCALE = 1000.0f;
static const int32_t MAX_GAIN_THOUSANDTHS = 100000;
static const int32_t MIN_COUNTS_PER_TURN = 100;
static const int32_t MAX_COUNTS_PER_TURN = 100000;
static const int32_t DEFAULT_COUNTS_PER_TURN = 937;
static const float DEFAULT_KP = 1.0f;
static const float DEFAULT_KI = 6.0f;
static const float DEFAULT_KFF = 1.08f;

static const uint8_t PHASE_A_BIT = 2;
static const uint8_t PHASE_B_BIT = 1;
static const uint8_t BOTH_PHASE_BITS = 3;

enum Mode : uint8_t { DISARMED = 0, ARMED_IDLE = 1, VELOCITY = 2, OPEN_LOOP = 3, BRAKING = 4 };
enum Event : uint8_t { EV_NONE = 0, EV_DONE = 1, EV_WATCHDOG = 2, EV_STALL = 3 };

struct Config {
  float mm_per_count;
  float kp;
  float ki;
  float kff;
  int32_t cpr;
  int8_t enc_sign[WHEEL_COUNT];
};

struct PinReadback {
  uint8_t stby_pad;
  uint8_t direction_pads;
  uint16_t pwm_duty[WHEEL_COUNT];
};

struct EncoderPhases {
  uint32_t edges_a[WHEEL_COUNT];
  uint32_t edges_b[WHEEL_COUNT];
  uint32_t double_steps[WHEEL_COUNT];
  uint8_t level_ab[WHEEL_COUNT];
};

struct Core {
  Config cfg;
  PinReadback pins;
  EncoderPhases phases;
  EncoderPhases phases_at_zero;
  uint32_t deadline_ms;
  uint32_t armed_at_ms;
  float target[SIDE_COUNT];
  float ramped[SIDE_COUNT];
  float integ[WHEEL_COUNT];
  float speed[WHEEL_COUNT];
  int32_t last_count[WHEEL_COUNT];
  int32_t zero_count[WHEEL_COUNT];
  int32_t vbat_mv;
  int32_t mq_mv;
  int16_t open_pct[WHEEL_COUNT];
  uint16_t stall_ms[WHEEL_COUNT];
  uint16_t duty[WHEEL_COUNT];
  int8_t dir[SIDE_COUNT];
  uint8_t stby;
  uint8_t brake;
  uint8_t mode;
  uint8_t have_count;
  uint8_t telemetry;
  uint8_t timed_run;
  uint8_t event;
  uint8_t stall_wheel;
};

inline Config default_config() {
  Config k;
  memset(&k, 0, sizeof k);
  k.cpr = DEFAULT_COUNTS_PER_TURN;
  k.mm_per_count = WHEEL_CIRC_MM / (float)k.cpr;
  k.kp = DEFAULT_KP; k.ki = DEFAULT_KI; k.kff = DEFAULT_KFF;
  for (int i = 0; i < WHEEL_COUNT; ++i) k.enc_sign[i] = 1;
  return k;
}

inline void init(Core& c, const Config& cfg) {
  memset(&c, 0, sizeof c);
  c.cfg = cfg;
  c.mode = DISARMED;
}

inline void release_all_drive(Core& c) {
  for (int s = 0; s < SIDE_COUNT; ++s) { c.target[s] = 0; c.ramped[s] = 0; c.dir[s] = 0; }
  for (int i = 0; i < WHEEL_COUNT; ++i) { c.integ[i] = 0; c.stall_ms[i] = 0; c.duty[i] = 0; c.open_pct[i] = 0; }
}

inline void disarm(Core& c, uint8_t ev) {
  c.mode = DISARMED;
  c.stby = 0;
  c.brake = 0;
  c.timed_run = 0;
  release_all_drive(c);
  if (ev != EV_NONE) c.event = ev;
}

inline void expire(Core& c, uint32_t now_ms) {
  if (c.mode != DISARMED && (int32_t)(now_ms - c.deadline_ms) >= 0)
    disarm(c, c.timed_run ? EV_DONE : EV_WATCHDOG);
}

inline uint8_t take_event(Core& c) { uint8_t e = c.event; c.event = EV_NONE; return e; }

inline bool settling_after_arm(const Core& c, uint32_t now_ms) {
  return (uint32_t)(now_ms - c.armed_at_ms) < ARM_SETTLE_MS;
}

inline int8_t quad_step(uint8_t prev, uint8_t cur) {
  static const int8_t T[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};
  return T[((prev & BOTH_PHASE_BITS) << 2) | (cur & BOTH_PHASE_BITS)];
}

inline uint8_t quad_changed(uint8_t prev, uint8_t cur) { return (uint8_t)((prev ^ cur) & BOTH_PHASE_BITS); }

struct Tok { const char* p; size_t n; };

inline bool tok_eq(const Tok& t, const char* s) { size_t n = strlen(s); return t.n == n && memcmp(t.p, s, n) == 0; }

inline int split(const char* line, Tok* t, int max) {
  size_t len = strlen(line);
  if (len == 0 || len > MAX_LINE) return -1;
  for (size_t i = 0; i < len; ++i) { unsigned char ch = (unsigned char)line[i]; if (ch < 0x20 || ch > 0x7E) return -1; }
  int n = 0; size_t start = 0;
  for (size_t i = 0; i <= len; ++i) {
    if (i == len || line[i] == ' ') {
      if (i == start) return -1;
      if (n >= max) return -1;
      t[n].p = line + start; t[n].n = i - start; ++n;
      start = i + 1;
    }
  }
  return n;
}

inline bool parse_int(const Tok& t, int32_t lo, int32_t hi, int32_t* out) {
  size_t i = 0; bool neg = false;
  if (t.n > 0 && t.p[0] == '-') { neg = true; i = 1; }
  size_t digits = t.n - i;
  if (digits < 1 || digits > 6) return false;
  int32_t v = 0;
  for (; i < t.n; ++i) { char ch = t.p[i]; if (ch < '0' || ch > '9') return false; v = v * 10 + (ch - '0'); }
  if (neg) v = -v;
  if (v < lo || v > hi) return false;
  *out = v;
  return true;
}

inline void say(char* reply, size_t n, const char* s) { snprintf(reply, n, "%s", s); }

inline void start_open_loop(Core& c, uint32_t now_ms, uint32_t run_ms) {
  c.mode = OPEN_LOOP;
  c.timed_run = 1;
  c.deadline_ms = now_ms + run_ms;
}

inline void handle_line(Core& c, const char* line, uint32_t now_ms, char* reply, size_t rn) {
  expire(c, now_ms);
  Tok t[4];
  int n = split(line, t, 4);
  if (n < 1) { say(reply, rn, "ERR LINE"); return; }

  if (n == 1 && tok_eq(t[0], "PING")) { say(reply, rn, "PONG"); return; }

  if (n == 1 && tok_eq(t[0], "STOP")) { disarm(c, EV_NONE); say(reply, rn, "OK STOP"); return; }

  if (n == 1 && tok_eq(t[0], "ARM")) {
    if (c.mode != DISARMED) { say(reply, rn, "ERR ARMED"); return; }
    c.mode = ARMED_IDLE; c.stby = 1; c.timed_run = 0;
    c.armed_at_ms = now_ms;
    c.deadline_ms = now_ms + ARM_GRACE_MS;
    say(reply, rn, "OK ARM"); return;
  }

  bool is_v = tok_eq(t[0], "V"), is_run = tok_eq(t[0], "RUN");
  if ((is_v && n == 3) || (is_run && n == 4)) {
    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }
    if (c.mode == OPEN_LOOP || c.mode == BRAKING) { say(reply, rn, "ERR BUSY"); return; }
    int32_t l, r, ms = 0;
    if (!parse_int(t[1], -MAX_SPEED_MM_S, MAX_SPEED_MM_S, &l) || !parse_int(t[2], -MAX_SPEED_MM_S, MAX_SPEED_MM_S, &r)) { say(reply, rn, "ERR RANGE"); return; }
    if (is_run && !parse_int(t[3], 1, (int32_t)MAX_RUN_MS, &ms)) { say(reply, rn, "ERR RANGE"); return; }
    c.mode = VELOCITY;
    c.target[0] = (float)l; c.target[1] = (float)r;
    c.timed_run = is_run ? 1 : 0;
    c.deadline_ms = now_ms + (is_run ? (uint32_t)ms : CMD_TIMEOUT_MS);
    say(reply, rn, is_run ? "OK RUN" : "OK"); return;
  }

  if (n == 4 && tok_eq(t[0], "PWM")) {
    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }
    if (c.mode != ARMED_IDLE) { say(reply, rn, "ERR BUSY"); return; }
    int32_t l, r, ms;
    if (!parse_int(t[1], -MAX_OPEN_LOOP_PERCENT, MAX_OPEN_LOOP_PERCENT, &l) || !parse_int(t[2], -MAX_OPEN_LOOP_PERCENT, MAX_OPEN_LOOP_PERCENT, &r) || !parse_int(t[3], 1, (int32_t)MAX_PWM_RUN_MS, &ms)) { say(reply, rn, "ERR RANGE"); return; }
    c.open_pct[0] = (int16_t)l; c.open_pct[1] = (int16_t)l;
    c.open_pct[2] = (int16_t)r; c.open_pct[3] = (int16_t)r;
    start_open_loop(c, now_ms, (uint32_t)ms);
    say(reply, rn, "OK PWM"); return;
  }

  if (n == 4 && tok_eq(t[0], "M")) {
    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }
    if (c.mode != ARMED_IDLE) { say(reply, rn, "ERR BUSY"); return; }
    int32_t wheel, pct, ms;
    if (!parse_int(t[1], 1, WHEEL_COUNT, &wheel) || !parse_int(t[2], -MAX_OPEN_LOOP_PERCENT, MAX_OPEN_LOOP_PERCENT, &pct) || !parse_int(t[3], 1, (int32_t)MAX_PWM_RUN_MS, &ms)) { say(reply, rn, "ERR RANGE"); return; }
    for (int i = 0; i < WHEEL_COUNT; ++i) c.open_pct[i] = 0;
    c.open_pct[wheel - 1] = (int16_t)pct;
    start_open_loop(c, now_ms, (uint32_t)ms);
    say(reply, rn, "OK M"); return;
  }

  if (n == 1 && tok_eq(t[0], "BRAKE")) {
    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }
    if (c.mode == BRAKING) { say(reply, rn, "ERR BUSY"); return; }
    release_all_drive(c);
    c.mode = BRAKING; c.brake = 1; c.timed_run = 1;
    c.deadline_ms = now_ms + BRAKE_HOLD_MS;
    say(reply, rn, "OK BRAKE"); return;
  }

  if (n == 1 && tok_eq(t[0], "E")) {
    snprintf(reply, rn, "E %ld %ld %ld %ld",
             (long)(c.cfg.enc_sign[0] * (c.last_count[0] - c.zero_count[0])), (long)(c.cfg.enc_sign[1] * (c.last_count[1] - c.zero_count[1])),
             (long)(c.cfg.enc_sign[2] * (c.last_count[2] - c.zero_count[2])), (long)(c.cfg.enc_sign[3] * (c.last_count[3] - c.zero_count[3])));
    return;
  }

  if (n == 1 && tok_eq(t[0], "Z")) {
    for (int i = 0; i < WHEEL_COUNT; ++i) c.zero_count[i] = c.last_count[i];
    c.phases_at_zero = c.phases;
    say(reply, rn, "OK Z"); return;
  }

  if (n == 2 && tok_eq(t[0], "Q")) {
    int32_t wheel;
    if (!parse_int(t[1], 1, WHEEL_COUNT, &wheel)) { say(reply, rn, "ERR RANGE"); return; }
    const int i = wheel - 1;
    snprintf(reply, rn, "Q %ld a=%lu b=%lu bad=%lu ab=%u", (long)wheel,
             (unsigned long)(c.phases.edges_a[i] - c.phases_at_zero.edges_a[i]),
             (unsigned long)(c.phases.edges_b[i] - c.phases_at_zero.edges_b[i]),
             (unsigned long)(c.phases.double_steps[i] - c.phases_at_zero.double_steps[i]),
             (unsigned)(c.phases.level_ab[i] & BOTH_PHASE_BITS));
    return;
  }

  if (n == 1 && tok_eq(t[0], "I")) {
    snprintf(reply, rn, "I stby=%u stby_pad=%u brake=%u in_pads=%u%u%u%u pwm=%u %u %u %u",
             (unsigned)c.stby, (unsigned)c.pins.stby_pad, (unsigned)c.brake,
             (unsigned)((c.pins.direction_pads >> 3) & 1u), (unsigned)((c.pins.direction_pads >> 2) & 1u),
             (unsigned)((c.pins.direction_pads >> 1) & 1u), (unsigned)(c.pins.direction_pads & 1u),
             (unsigned)c.pins.pwm_duty[0], (unsigned)c.pins.pwm_duty[1], (unsigned)c.pins.pwm_duty[2], (unsigned)c.pins.pwm_duty[3]);
    return;
  }

  if (n == 1 && tok_eq(t[0], "S")) {
    snprintf(reply, rn, "S mode=%u vbat_mv=%ld mq_mv=%ld", (unsigned)c.mode, (long)c.vbat_mv, (long)c.mq_mv);
    return;
  }

  if (n == 2 && tok_eq(t[0], "T")) {
    int32_t on;
    if (!parse_int(t[1], 0, 1, &on)) { say(reply, rn, "ERR RANGE"); return; }
    c.telemetry = (uint8_t)on; say(reply, rn, "OK T"); return;
  }

  if (n == 4 && tok_eq(t[0], "K")) {
    if (c.mode != DISARMED) { say(reply, rn, "ERR ARMED"); return; }
    int32_t kp, ki, kff;
    if (!parse_int(t[1], 0, MAX_GAIN_THOUSANDTHS, &kp) || !parse_int(t[2], 0, MAX_GAIN_THOUSANDTHS, &ki) || !parse_int(t[3], 0, MAX_GAIN_THOUSANDTHS, &kff)) { say(reply, rn, "ERR RANGE"); return; }
    c.cfg.kp = kp / GAIN_SCALE; c.cfg.ki = ki / GAIN_SCALE; c.cfg.kff = kff / GAIN_SCALE;
    say(reply, rn, "OK K"); return;
  }

  if (n == 2 && tok_eq(t[0], "C")) {
    if (c.mode != DISARMED) { say(reply, rn, "ERR ARMED"); return; }
    int32_t cpr;
    if (!parse_int(t[1], MIN_COUNTS_PER_TURN, MAX_COUNTS_PER_TURN, &cpr)) { say(reply, rn, "ERR RANGE"); return; }
    c.cfg.cpr = cpr; c.cfg.mm_per_count = WHEEL_CIRC_MM / (float)cpr;
    say(reply, rn, "OK C"); return;
  }

  if (n == 1 && tok_eq(t[0], "G")) {
    snprintf(reply, rn, "G kp=%ld ki=%ld kff=%ld cpr=%ld", (long)(c.cfg.kp * GAIN_SCALE + 0.5f), (long)(c.cfg.ki * GAIN_SCALE + 0.5f),
             (long)(c.cfg.kff * GAIN_SCALE + 0.5f), (long)c.cfg.cpr);
    return;
  }

  say(reply, rn, "ERR CMD");
}

inline void measure_speeds(Core& c, const int32_t counts[WHEEL_COUNT], float dt_s) {
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    if (c.have_count) {
      int32_t moved = (int32_t)((uint32_t)counts[i] - (uint32_t)c.last_count[i]);
      float instant = (float)moved * (float)c.cfg.enc_sign[i] * c.cfg.mm_per_count / dt_s;
      c.speed[i] = (1.0f - SPEED_FILTER_WEIGHT) * c.speed[i] + SPEED_FILTER_WEIGHT * instant;
    }
    c.last_count[i] = counts[i];
  }
  c.have_count = 1;
}

inline void hold_all_outputs_at_zero(Core& c) {
  for (int s = 0; s < SIDE_COUNT; ++s) { c.dir[s] = 0; c.ramped[s] = 0; }
  for (int i = 0; i < WHEEL_COUNT; ++i) { c.duty[i] = 0; c.integ[i] = 0; c.stall_ms[i] = 0; }
}

inline uint16_t risen_duty(uint16_t previous, float wanted, float rise_step) {
  float ceiling = (float)previous + rise_step;
  float limited = wanted < ceiling ? wanted : ceiling;
  if (limited > (float)PWM_MAX) limited = (float)PWM_MAX;
  if (!(limited >= 0.0f)) limited = 0.0f;
  return (uint16_t)(limited + 0.5f);
}

inline void drive_side_closed_loop(Core& c, int s, float dt_s, float rise_step) {
  const float ramp_step = ACCEL_MM_S2 * dt_s;
  float diff = c.target[s] - c.ramped[s];
  if (diff > ramp_step) diff = ramp_step;
  if (diff < -ramp_step) diff = -ramp_step;
  float r = c.ramped[s] + diff;
  if (r > (float)MAX_SPEED_MM_S) r = (float)MAX_SPEED_MM_S;
  if (r < -(float)MAX_SPEED_MM_S) r = -(float)MAX_SPEED_MM_S;
  c.ramped[s] = r;
  const int8_t d = (int8_t)((r > 0.0f) - (r < 0.0f));
  const bool reversing = d * c.dir[s] == -1;
  const bool direction_changed = d != c.dir[s];
  c.dir[s] = d;
  const float mag = r < 0.0f ? -r : r;
  for (int i = WHEELS_PER_SIDE * s; i < WHEELS_PER_SIDE * (s + 1); ++i) {
    if (direction_changed) c.integ[i] = 0;
    if (d == 0 || reversing) { c.duty[i] = 0; c.integ[i] = 0; continue; }
    float e = mag - c.speed[i] * (float)d;
    float integ = c.integ[i] + c.cfg.ki * e * dt_s;
    float u = c.cfg.kff * mag + c.cfg.kp * e + integ;
    if (!(u >= 0.0f)) { u = 0.0f; if (e < 0.0f) integ = c.integ[i]; }
    if (u > (float)PWM_MAX) { u = (float)PWM_MAX; if (e > 0.0f) integ = c.integ[i]; }
    if (u > (float)c.duty[i] + rise_step && e > 0.0f) integ = c.integ[i];
    if (integ > (float)PWM_MAX) integ = (float)PWM_MAX;
    if (!(integ >= -(float)PWM_MAX)) integ = -(float)PWM_MAX;
    c.integ[i] = integ;
    c.duty[i] = risen_duty(c.duty[i], u, rise_step);
  }
}

inline void drive_side_open_loop(Core& c, int s, float rise_step) {
  int8_t d = 0;
  for (int i = WHEELS_PER_SIDE * s; i < WHEELS_PER_SIDE * (s + 1); ++i) {
    if (c.open_pct[i] > 0) d = 1;
    if (c.open_pct[i] < 0) d = -1;
  }
  c.dir[s] = d;
  for (int i = WHEELS_PER_SIDE * s; i < WHEELS_PER_SIDE * (s + 1); ++i) {
    const int32_t magnitude = c.open_pct[i] < 0 ? -c.open_pct[i] : c.open_pct[i];
    const float wanted = (float)((magnitude * (int32_t)PWM_MAX) / MAX_OPEN_LOOP_PERCENT);
    c.duty[i] = risen_duty(c.duty[i], wanted, rise_step);
  }
}

inline void guard_against_stall(Core& c, uint32_t dt_ms) {
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    const int s = i / WHEELS_PER_SIDE;
    const bool pushing = c.duty[i] >= STALL_DUTY;
    const bool moving = c.speed[i] * (float)c.dir[s] >= STALL_MIN_MM_S;
    if (pushing && !moving) {
      uint32_t acc = (uint32_t)c.stall_ms[i] + dt_ms;
      c.stall_ms[i] = (uint16_t)(acc > STALL_TIMER_CEILING_MS ? STALL_TIMER_CEILING_MS : acc);
      if (c.stall_ms[i] >= STALL_MS) { c.stall_wheel = (uint8_t)i; disarm(c, EV_STALL); return; }
    } else {
      c.stall_ms[i] = 0;
    }
  }
}

inline void tick(Core& c, const int32_t counts[WHEEL_COUNT], uint32_t now_ms, uint32_t dt_ms) {
  if (dt_ms == 0) dt_ms = 1;
  const float dt_s = (float)dt_ms / MILLISECONDS_PER_SECOND;

  measure_speeds(c, counts, dt_s);

  expire(c, now_ms);
  if (c.mode == DISARMED) return;
  c.stby = 1;

  if (c.mode == ARMED_IDLE || c.mode == BRAKING || settling_after_arm(c, now_ms)) {
    hold_all_outputs_at_zero(c);
    return;
  }

  const uint32_t rise_interval_ms = dt_ms < LONGEST_RISE_INTERVAL_MS ? dt_ms : LONGEST_RISE_INTERVAL_MS;
  const float rise_step = DUTY_RISE_PER_S * (float)rise_interval_ms / MILLISECONDS_PER_SECOND;
  for (int s = 0; s < SIDE_COUNT; ++s) {
    if (c.mode == VELOCITY) drive_side_closed_loop(c, s, dt_s, rise_step);
    else drive_side_open_loop(c, s, rise_step);
  }

  guard_against_stall(c, dt_ms);
}

inline void format_telemetry(const Core& c, uint32_t now_ms, char* out, size_t n) {
  snprintf(out, n, "T %lu %d %d %d %d %u %u %u %u", (unsigned long)now_ms,
           (int)c.speed[0], (int)c.speed[1], (int)c.speed[2], (int)c.speed[3],
           (unsigned)c.duty[0], (unsigned)c.duty[1], (unsigned)c.duty[2], (unsigned)c.duty[3]);
}

inline void format_banner(char* out, size_t n) {
  snprintf(out, n, "READY %s %d (disarmed)", FIRMWARE_NAME, FIRMWARE_VERSION);
}

}
