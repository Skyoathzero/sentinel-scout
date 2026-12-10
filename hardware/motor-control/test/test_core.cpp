#include "control_core.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace ss;

static long g_checks = 0;
#define REQUIRE(cond, law, ...)                                                        \
  do {                                                                                 \
    ++g_checks;                                                                        \
    if (!(cond)) {                                                                     \
      fprintf(stderr, "LAW %s VIOLATED (%s:%d): ", law, __FILE__, __LINE__);         \
      fprintf(stderr, __VA_ARGS__);                                                    \
      fprintf(stderr, "\n");                                                           \
      exit(1);                                                                         \
    }                                                                                  \
  } while (0)

enum EncMode { ENC_NORMAL = 0, ENC_FROZEN = 1, ENC_REVERSED = 2 };

static const double MODEL_FREE_SPEED_MM_S = 950.0;
static const double MODEL_TIME_CONSTANT_MS = 80.0;
static const uint32_t CHECKER_TICK_MS = 20;
static const double CHECKER_RISE_PER_S = 2046.0;
static const uint32_t CHECKER_LONGEST_RISE_MS = 50;
static const uint32_t CHECKER_SETTLE_MS = 250;
static const uint32_t CHECKER_BRAKE_HOLD_MS = 500;
static const int CHECKER_FULL_DUTY = 1023;
static const uint32_t CHECKER_ZERO_TO_FULL_MS = 500;

struct Sim {
  Core c;
  uint32_t now;
  double pos[4];
  double vel[4];
  int32_t frozen[4];
  int enc;
  uint32_t shadow_stall[4];
  uint32_t shadow_armed_at;
  uint32_t shadow_brake_at;
  int shadow_open_pct[4];
  int shadow_single_wheel_run;
};

static void sim_init(Sim& s, uint32_t t0) {
  memset(&s, 0, sizeof s);
  init(s.c, default_config());
  s.now = t0;
}

static void check_invariants(const Sim& s, const char* ctx) {
  const Core& c = s.c;
  if (c.mode == DISARMED) {
    REQUIRE(c.stby == 0, "L1", "STBY high while disarmed after %s", ctx);
    for (int i = 0; i < 4; ++i) REQUIRE(c.duty[i] == 0, "L1", "duty[%d]=%u while disarmed after %s", i, c.duty[i], ctx);
    for (int k = 0; k < 2; ++k) REQUIRE(c.dir[k] == 0, "L1", "dir[%d]=%d while disarmed after %s", k, c.dir[k], ctx);
  } else {
    int32_t left = (int32_t)(c.deadline_ms - s.now);
    REQUIRE(left > 0, "L3", "armed past its deadline (%ld ms) after %s", (long)left, ctx);
    REQUIRE(left <= (int32_t)MAX_RUN_MS, "L3", "armed for %ld ms > MAX_RUN_MS after %s", (long)left, ctx);
  }

  REQUIRE(c.brake <= 1, "L11", "brake=%u after %s", c.brake, ctx);
  REQUIRE((c.brake == 1) == (c.mode == BRAKING), "L11", "brake=%u in mode %u after %s", c.brake, c.mode, ctx);
  if (c.mode == BRAKING) {
    REQUIRE(c.stby == 1, "L11", "braking with STBY low after %s", ctx);
    for (int i = 0; i < 4; ++i) REQUIRE(c.duty[i] == 0, "L11", "duty[%d]=%u while braking after %s", i, c.duty[i], ctx);
    for (int k = 0; k < 2; ++k) REQUIRE(c.dir[k] == 0, "L11", "dir[%d]=%d while braking after %s", k, c.dir[k], ctx);
    REQUIRE((uint32_t)(s.now - s.shadow_brake_at) < CHECKER_BRAKE_HOLD_MS, "L11", "braking for %lu ms after %s",
            (unsigned long)(s.now - s.shadow_brake_at), ctx);
  }

  REQUIRE(c.mode <= BRAKING, "L4", "bad mode %u", c.mode);
  for (int k = 0; k < 2; ++k) REQUIRE(c.dir[k] >= -1 && c.dir[k] <= 1, "L4", "dir[%d]=%d after %s", k, c.dir[k], ctx);
  for (int i = 0; i < 4; ++i) {
    REQUIRE(c.duty[i] <= PWM_MAX, "L4", "duty[%d]=%u > PWM_MAX after %s", i, c.duty[i], ctx);
    if (c.duty[i] > 0)
      REQUIRE((c.mode == VELOCITY || c.mode == OPEN_LOOP) && c.stby == 1 && c.dir[i / 2] != 0, "L4",
              "duty[%d]=%u with mode=%u stby=%u dir=%d after %s", i, c.duty[i], c.mode, c.stby, c.dir[i / 2], ctx);
  }
  for (int k = 0; k < 2; ++k) {
    REQUIRE(std::fabs(c.target[k]) <= (float)MAX_SPEED_MM_S, "L5", "target[%d]=%f after %s", k, c.target[k], ctx);
    REQUIRE(std::fabs(c.ramped[k]) <= (float)MAX_SPEED_MM_S, "L6", "ramped[%d]=%f after %s", k, c.ramped[k], ctx);
    if (c.mode == VELOCITY) {
      int sign = (c.ramped[k] > 0) - (c.ramped[k] < 0);
      REQUIRE(c.dir[k] == sign, "L6", "dir[%d]=%d but ramped=%f after %s", k, c.dir[k], c.ramped[k], ctx);
    }
  }

  if (c.mode != DISARMED && (uint32_t)(s.now - s.shadow_armed_at) < CHECKER_SETTLE_MS)
    for (int i = 0; i < 4; ++i)
      REQUIRE(c.duty[i] == 0, "L9", "duty[%d]=%u only %lu ms after ARM (%s)", i, c.duty[i], (unsigned long)(s.now - s.shadow_armed_at), ctx);

  if (c.mode == OPEN_LOOP) {
    for (int i = 0; i < 4; ++i) {
      int asked = s.shadow_open_pct[i] < 0 ? -s.shadow_open_pct[i] : s.shadow_open_pct[i];
      REQUIRE((int)c.duty[i] <= asked * CHECKER_FULL_DUTY / 100, "L12", "duty[%d]=%u but %d %% was asked (%s)", i, c.duty[i], s.shadow_open_pct[i], ctx);
    }
    if (!s.shadow_single_wheel_run)
      for (int k = 0; k < 2; ++k)
        REQUIRE(c.duty[2 * k] == c.duty[2 * k + 1], "L12", "side %d duties differ: %u and %u (%s)", k, c.duty[2 * k], c.duty[2 * k + 1], ctx);
  }
}

static void check_reversal_starts_from_zero(const Core& before, const Core& after, const char* ctx) {
  for (int k = 0; k < 2; ++k)
    if (before.dir[k] * after.dir[k] == -1)
      for (int i = 2 * k; i < 2 * k + 2; ++i)
        REQUIRE(after.duty[i] == 0, "L9", "side %d reversed with duty[%d]=%u (%s)", k, i, after.duty[i], ctx);
}

static bool is_motion_line(const char* line) {
  return (line[0] == 'V' || line[0] == 'R' || line[0] == 'M' || line[0] == 'B' || (line[0] == 'P' && strcmp(line, "PING") != 0));
}

static void remember_open_loop_request(Sim& s, const char* line, const char* reply) {
  int a = 0, b = 0, ms = 0;
  if (strcmp(reply, "OK PWM") == 0 && sscanf(line, "PWM %d %d %d", &a, &b, &ms) == 3) {
    s.shadow_open_pct[0] = s.shadow_open_pct[1] = a;
    s.shadow_open_pct[2] = s.shadow_open_pct[3] = b;
    s.shadow_single_wheel_run = 0;
  } else if (strcmp(reply, "OK M") == 0 && sscanf(line, "M %d %d %d", &a, &b, &ms) == 3) {
    for (int i = 0; i < 4; ++i) s.shadow_open_pct[i] = 0;
    s.shadow_open_pct[a - 1] = b;
    s.shadow_single_wheel_run = 1;
  }
}

static void op_line(Sim& s, const char* line) {
  const Core before = s.c;
  Core expired = s.c;
  expire(expired, s.now);
  char reply[96];
  reply[0] = 0;
  handle_line(s.c, line, s.now, reply, sizeof reply);
  REQUIRE(reply[0] != 0, "L5", "no reply to '%s'", line);
  if (strncmp(reply, "ERR", 3) == 0)
    REQUIRE(memcmp(&s.c, &expired, sizeof(Core)) == 0, "L5", "rejected line '%s' (%s) changed the state", line, reply);
  if (expired.mode == DISARMED && s.c.mode != DISARMED) {
    REQUIRE(strcmp(line, "ARM") == 0, "L2", "line '%s' armed the core", line);
    s.shadow_armed_at = s.now;
  }
  if (expired.mode == DISARMED && is_motion_line(line))
    REQUIRE(strncmp(reply, "ERR", 3) == 0, "L5", "motion line '%s' accepted while disarmed (%s)", line, reply);
  if (expired.mode != BRAKING && s.c.mode == BRAKING) {
    REQUIRE(strcmp(line, "BRAKE") == 0, "L11", "line '%s' started braking", line);
    s.shadow_brake_at = s.now;
  }
  for (int i = 0; i < 4; ++i)
    REQUIRE(s.c.duty[i] <= before.duty[i], "L9", "line '%s' raised duty[%d] from %u to %u", line, i, before.duty[i], s.c.duty[i]);
  check_reversal_starts_from_zero(before, s.c, line);
  remember_open_loop_request(s, line, reply);
  for (int i = 0; i < 4; ++i)
    if (s.c.duty[i] < STALL_DUTY) s.shadow_stall[i] = 0;
  check_invariants(s, line);
}

static void op_tick(Sim& s, uint32_t dt_ms) {
  const Core before = s.c;
  for (int i = 0; i < 4; ++i) {
    double drive = (double)s.c.duty[i] / PWM_MAX * MODEL_FREE_SPEED_MM_S * s.c.dir[i / 2];
    double a = (double)dt_ms / MODEL_TIME_CONSTANT_MS; if (a > 1.0) a = 1.0;
    s.vel[i] += (drive - s.vel[i]) * a;
    s.pos[i] += s.vel[i] * dt_ms / 1000.0 / s.c.cfg.mm_per_count;
  }
  int32_t counts[4];
  for (int i = 0; i < 4; ++i) {
    int32_t truth = (int32_t)llround(s.pos[i]);
    if (s.enc == ENC_NORMAL) { counts[i] = truth; s.frozen[i] = truth; }
    else if (s.enc == ENC_FROZEN) counts[i] = s.frozen[i];
    else counts[i] = -truth;
  }
  s.now += dt_ms;
  tick(s.c, counts, s.now, dt_ms);

  const float step = ACCEL_MM_S2 * (float)dt_ms / 1000.0f + 1e-3f;
  if (before.mode == VELOCITY && s.c.mode == VELOCITY)
    for (int k = 0; k < 2; ++k) {
      REQUIRE(std::fabs(s.c.ramped[k] - before.ramped[k]) <= step, "L6", "ramped[%d] jumped %f -> %f", k, before.ramped[k], s.c.ramped[k]);
      if (before.dir[k] * s.c.dir[k] == -1)
        REQUIRE(std::fabs(before.ramped[k]) <= step && std::fabs(s.c.ramped[k]) <= step, "L6", "direction flipped at speed %f -> %f", before.ramped[k], s.c.ramped[k]);
    }
  for (int i = 0; i < 4; ++i) {
    bool pushing = s.c.duty[i] >= STALL_DUTY;
    bool moving = s.c.speed[i] * s.c.dir[i / 2] >= STALL_MIN_MM_S;
    s.shadow_stall[i] = (pushing && !moving) ? s.shadow_stall[i] + dt_ms : 0;
    REQUIRE(s.shadow_stall[i] <= STALL_MS, "L7", "wheel %d pushed hard without moving for %lu ms", i, (unsigned long)s.shadow_stall[i]);
  }

  const uint32_t rise_ms = dt_ms < CHECKER_LONGEST_RISE_MS ? dt_ms : CHECKER_LONGEST_RISE_MS;
  const int allowed_rise = (int)std::ceil(CHECKER_RISE_PER_S * rise_ms / 1000.0) + 1;
  for (int i = 0; i < 4; ++i)
    REQUIRE((int)s.c.duty[i] <= (int)before.duty[i] + allowed_rise, "L9", "duty[%d] rose %u -> %u in a %lu ms tick (allowed +%d)",
            i, before.duty[i], s.c.duty[i], (unsigned long)dt_ms, allowed_rise);
  check_reversal_starts_from_zero(before, s.c, "tick");
  check_invariants(s, "tick");
}

static void advance(Sim& s, uint32_t ms) { for (uint32_t t = 0; t < ms; t += CHECKER_TICK_MS) op_tick(s, CHECKER_TICK_MS); }

static const char* LINES[] = {
  "ARM", "STOP", "V 300 300", "V -600 600", "V 0 0", "RUN 600 -600 10000", "RUN 200 200 300",
  "PWM 100 100 5000", "PWM -40 40 400", "M 1 40 400", "M 4 -100 5000", "BRAKE", "PING", "E", "Q 2", "I",
  "V 601 0", "RUN 1 1 10001", "PWM 101 0 100", "M 5 10 100", "junk", "V 300", "ARM "};
static const int N_LINES = sizeof(LINES) / sizeof(LINES[0]);
static const uint32_t ADV[] = {20, 300, 600, 5000};
static const int N_ADV = 4;
static const int N_EVENTS = N_LINES + N_ADV + 3;

static void apply_event(Sim& s, int e) {
  if (e < N_LINES) op_line(s, LINES[e]);
  else if (e < N_LINES + N_ADV) advance(s, ADV[e - N_LINES]);
  else s.enc = e - N_LINES - N_ADV;
}

static long g_sequences = 0;
static void explore(const Sim& s, int depth) {
  if (depth == 0) { ++g_sequences; return; }
  for (int e = 0; e < N_EVENTS; ++e) {
    Sim n = s;
    apply_event(n, e);
    explore(n, depth - 1);
  }
}

static uint32_t rng_state = 0x1234567u;
static uint32_t rnd() { rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5; return rng_state; }

static void scenarios_arming_and_watchdog() {
  Sim s;
  sim_init(s, 1000);
  REQUIRE(s.c.mode == DISARMED && s.c.stby == 0, "L2", "not disarmed after init");
  check_invariants(s, "init");
  op_line(s, "V 100 100"); REQUIRE(s.c.mode == DISARMED, "L2", "V armed the core");
  op_line(s, "RUN 100 100 1000"); REQUIRE(s.c.mode == DISARMED, "L2", "RUN armed the core");
  op_line(s, "PWM 50 50 1000"); REQUIRE(s.c.mode == DISARMED, "L2", "PWM armed the core");
  op_line(s, "M 1 50 1000"); REQUIRE(s.c.mode == DISARMED, "L2", "M armed the core");
  op_line(s, "BRAKE"); REQUIRE(s.c.mode == DISARMED, "L2", "BRAKE armed the core");
  op_line(s, "arm"); REQUIRE(s.c.mode == DISARMED, "L2", "lower-case arm armed the core");

  op_line(s, "ARM"); REQUIRE(s.c.mode == ARMED_IDLE, "L2", "ARM did not arm");
  op_line(s, "V 300 300");
  advance(s, 480); REQUIRE(s.c.mode == VELOCITY, "L3", "watchdog fired early");
  advance(s, 40); REQUIRE(s.c.mode == DISARMED && s.c.event == EV_WATCHDOG, "L3", "watchdog did not fire at 500 ms");

  sim_init(s, 1000); op_line(s, "ARM");
  advance(s, ARM_GRACE_MS + 20); REQUIRE(s.c.mode == DISARMED, "L3", "armed-idle did not time out");

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "RUN 200 200 1000");
  advance(s, 980); REQUIRE(s.c.mode == VELOCITY, "L3", "RUN ended early");
  advance(s, 40); REQUIRE(s.c.mode == DISARMED && s.c.event == EV_DONE, "L3", "RUN did not end");

  sim_init(s, 0xFFFFFF00u); op_line(s, "ARM"); op_line(s, "RUN 200 200 1000");
  advance(s, 980); REQUIRE(s.c.mode == VELOCITY, "L3", "RUN ended early across the millis() wrap");
  advance(s, 40); REQUIRE(s.c.mode == DISARMED, "L3", "RUN did not end across the millis() wrap");
}

static void scenarios_stall_ramp_and_model() {
  Sim s;
  for (int enc = ENC_FROZEN; enc <= ENC_REVERSED; ++enc) {
    sim_init(s, 1000); s.enc = enc;
    op_line(s, "ARM"); op_line(s, "RUN 600 600 10000");
    advance(s, 3000);
    REQUIRE(s.c.mode == DISARMED && s.c.event == EV_STALL, "L7", "encoder fault %d was not caught (mode=%u event=%u)", enc, s.c.mode, s.c.event);
  }

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "RUN 600 600 5000");
  advance(s, 1000); op_line(s, "RUN -600 -600 5000"); advance(s, 2000);
  REQUIRE(s.c.dir[0] == -1 && s.c.ramped[0] <= -599.0f, "L6", "did not reach the reversed speed");

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "RUN 300 300 3000");
  advance(s, 1500);
  for (int i = 0; i < 4; ++i)
    REQUIRE(std::fabs(s.c.speed[i] - 300.0f) < 30.0f && s.c.duty[i] < PWM_MAX, "MODEL", "wheel %d at %f mm/s, duty %u", i, s.c.speed[i], s.c.duty[i]);
}

static void scenarios_soft_start() {
  Sim s;
  sim_init(s, 1000); op_line(s, "ARM");
  REQUIRE(s.c.stby == 1, "L9", "ARM did not enable the drivers");
  char reply[96];
  handle_line(s.c, "V 600 600", s.now, reply, sizeof reply);
  REQUIRE(strcmp(reply, "OK") == 0, "L9", "a V inside the settle window was answered '%s'", reply);
  handle_line(s.c, "STOP", s.now, reply, sizeof reply);

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "PWM 100 100 5000");
  uint32_t first_power_ms = 0, full_power_ms = 0;
  for (uint32_t elapsed = CHECKER_TICK_MS; elapsed <= 2000; elapsed += CHECKER_TICK_MS) {
    op_tick(s, CHECKER_TICK_MS);
    if (first_power_ms == 0 && s.c.duty[0] > 0) first_power_ms = elapsed;
    if (full_power_ms == 0 && s.c.duty[0] == PWM_MAX) full_power_ms = elapsed;
  }
  REQUIRE(first_power_ms >= CHECKER_SETTLE_MS, "L9", "first power %lu ms after ARM", (unsigned long)first_power_ms);
  REQUIRE(first_power_ms <= CHECKER_SETTLE_MS + CHECKER_TICK_MS, "L9", "power only started %lu ms after ARM", (unsigned long)first_power_ms);
  REQUIRE(full_power_ms != 0, "L9", "full power was never reached");
  const uint32_t last_zero_ms = first_power_ms - CHECKER_TICK_MS;
  REQUIRE(full_power_ms - last_zero_ms >= CHECKER_ZERO_TO_FULL_MS, "L9", "zero to full power took only %lu ms", (unsigned long)(full_power_ms - last_zero_ms));
  REQUIRE(full_power_ms - last_zero_ms <= CHECKER_ZERO_TO_FULL_MS + CHECKER_TICK_MS, "L9", "zero to full power took %lu ms", (unsigned long)(full_power_ms - last_zero_ms));

  op_line(s, "STOP");
  for (int i = 0; i < 4; ++i) REQUIRE(s.c.duty[i] == 0, "L9", "STOP left duty[%d]=%u", i, s.c.duty[i]);
}

static void scenarios_brake_and_single_wheel() {
  Sim s;
  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "RUN 300 300 3000");
  advance(s, 1000); op_line(s, "BRAKE");
  REQUIRE(s.c.mode == BRAKING && s.c.brake == 1, "L11", "BRAKE did not start braking");
  op_line(s, "V 100 100"); REQUIRE(s.c.mode == BRAKING, "L11", "a V line ended the brake");
  advance(s, 480); REQUIRE(s.c.mode == BRAKING, "L11", "brake ended early");
  advance(s, 40); REQUIRE(s.c.mode == DISARMED && s.c.event == EV_DONE && s.c.brake == 0, "L11", "brake did not end disarmed");

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "M 3 40 1000");
  advance(s, 700);
  REQUIRE(s.c.duty[2] == 40 * CHECKER_FULL_DUTY / 100, "L12", "M 3 40 gave duty %u", s.c.duty[2]);
  REQUIRE(s.c.duty[0] == 0 && s.c.duty[1] == 0 && s.c.duty[3] == 0, "L12", "M 3 drove another wheel");
  REQUIRE(s.c.dir[1] == 1 && s.c.dir[0] == 0, "L12", "M 3 set directions %d %d", s.c.dir[0], s.c.dir[1]);

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "M 2 -30 1000");
  advance(s, 700);
  REQUIRE(s.c.duty[1] == 30 * CHECKER_FULL_DUTY / 100 && s.c.dir[0] == -1, "L12", "M 2 -30 gave duty %u dir %d", s.c.duty[1], s.c.dir[0]);

  sim_init(s, 1000); op_line(s, "ARM"); op_line(s, "PWM 30 -60 1000");
  advance(s, 700);
  REQUIRE(s.c.duty[0] == 30 * CHECKER_FULL_DUTY / 100 && s.c.duty[3] == 60 * CHECKER_FULL_DUTY / 100, "L12", "PWM 30 -60 gave duties %u %u", s.c.duty[0], s.c.duty[3]);
  REQUIRE(s.c.dir[0] == 1 && s.c.dir[1] == -1, "L12", "PWM 30 -60 set directions %d %d", s.c.dir[0], s.c.dir[1]);
}

static void law8_quadrature_steps() {
  const uint8_t fwd[5] = {0, 2, 3, 1, 0};
  int sum = 0, valid = 0, zero = 0;
  for (int k = 0; k < 4; ++k) { sum += quad_step(fwd[k], fwd[k + 1]); REQUIRE(quad_step(fwd[k], fwd[k + 1]) == 1, "L8", "forward step %d", k); }
  REQUIRE(sum == 4, "L8", "forward cycle sums to %d", sum);
  sum = 0;
  for (int k = 4; k > 0; --k) { sum += quad_step(fwd[k], fwd[k - 1]); REQUIRE(quad_step(fwd[k], fwd[k - 1]) == -1, "L8", "reverse step %d", k); }
  REQUIRE(sum == -4, "L8", "reverse cycle sums to %d", sum);
  for (uint8_t p = 0; p < 4; ++p)
    for (uint8_t q = 0; q < 4; ++q) {
      int8_t st = quad_step(p, q);
      int changed = ((p ^ q) & 1) + (((p ^ q) >> 1) & 1);
      if (changed == 1) { REQUIRE(st == 1 || st == -1, "L8", "single-bit move %u->%u gives %d", p, q, st); ++valid; }
      else { REQUIRE(st == 0, "L8", "move %u->%u gives %d, want 0", p, q, st); ++zero; }
      REQUIRE(quad_step(q, p) == -st, "L8", "%u->%u is not the opposite of %u->%u", q, p, p, q);
    }
  REQUIRE(valid == 8 && zero == 8, "L8", "expected 8 valid and 8 zero transitions");
}

static void law10_phase_accounting() {
  for (uint8_t p = 0; p < 4; ++p)
    for (uint8_t q = 0; q < 4; ++q) {
      const bool a_differs = ((p >> 1) & 1) != ((q >> 1) & 1);
      const bool b_differs = (p & 1) != (q & 1);
      const uint8_t reported = quad_changed(p, q);
      REQUIRE(((reported & PHASE_A_BIT) != 0) == a_differs, "L10", "phase A report wrong for %u->%u", p, q);
      REQUIRE(((reported & PHASE_B_BIT) != 0) == b_differs, "L10", "phase B report wrong for %u->%u", p, q);
      REQUIRE((quad_step(p, q) != 0) == (a_differs != b_differs), "L10", "step and phase reports disagree for %u->%u", p, q);
    }
}

static void fuzz_lines(int n) {
  static const char* SEEDS[] = {"ARM", "STOP", "V 100 -100", "RUN 600 600 10000", "PWM 50 50 500", "M 2 50 500", "BRAKE",
                                "K 1000 6000 1080", "C 937", "T 1", "E", "Z", "S", "G", "Q 1", "I", "PING"};
  Sim s; sim_init(s, 5000);
  for (int k = 0; k < n; ++k) {
    char line[48]; int len;
    uint32_t r = rnd();
    if (r % 3 == 0) {
      len = rnd() % 40;
      for (int i = 0; i < len; ++i) line[i] = (char)(1 + rnd() % 255);
    } else {
      const char* seed = SEEDS[rnd() % (sizeof(SEEDS) / sizeof(SEEDS[0]))];
      len = (int)strlen(seed); memcpy(line, seed, len);
      int hits = rnd() % 3;
      for (int h = 0; h < hits && len > 0; ++h) {
        static const char CH[] = "0123456789- VRPAMUNWSTOEZKCGBQI";
        line[rnd() % len] = CH[rnd() % (sizeof(CH) - 1)];
      }
      if (rnd() % 8 == 0 && len < 40) line[len++] = (char)('0' + rnd() % 10);
    }
    line[len] = 0;
    op_line(s, line);
    if (rnd() % 4 == 0) advance(s, 20 * (1 + rnd() % 40));
  }
}

int main(int argc, char** argv) {
  int depth = argc > 1 ? atoi(argv[1]) : 5;
  long random_events = argc > 2 ? atol(argv[2]) : 3000000;

  law8_quadrature_steps();
  law10_phase_accounting();
  scenarios_arming_and_watchdog();
  scenarios_stall_ramp_and_model();
  scenarios_soft_start();
  scenarios_brake_and_single_wheel();

  const uint32_t bases[2] = {1000u, 0xFFFFE000u};
  for (int b = 0; b < 2; ++b) { Sim s; sim_init(s, bases[b]); explore(s, depth); }

  for (int b = 0; b < 2; ++b) {
    Sim s; sim_init(s, bases[b]);
    for (long k = 0; k < random_events / 2; ++k) {
      if (rnd() % 5 == 0) op_tick(s, 1 + rnd() % 150);
      else apply_event(s, (int)(rnd() % N_EVENTS));
    }
  }
  fuzz_lines(300000);

  printf("ALL LAWS HOLD: %ld event sequences to depth %d (alphabet %d), %ld random events, 300000 fuzzed lines, %ld checks\n",
         g_sequences, depth, N_EVENTS, random_events, g_checks);
  return 0;
}
