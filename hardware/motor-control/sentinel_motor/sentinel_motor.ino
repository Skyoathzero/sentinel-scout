#include <Arduino.h>
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_task_wdt.h"
#include "soc/gpio_struct.h"
#include "control_core.h"

static const uint8_t PIN_PWM[ss::WHEEL_COUNT] = {25, 13, 21, 5};
static const uint8_t PIN_ENC_A[ss::WHEEL_COUNT] = {34, 32, 23, 17};
static const uint8_t PIN_ENC_B[ss::WHEEL_COUNT] = {35, 33, 22, 16};
static const uint8_t PIN_IN1[ss::SIDE_COUNT] = {27, 18};
static const uint8_t PIN_IN2[ss::SIDE_COUNT] = {26, 19};
static const uint8_t PIN_STBY = 4;
static const uint8_t PIN_VBAT = 36;
static const uint8_t PIN_MQ4 = 39;
static const bool BATTERY_SENSE_FITTED = false;
static const bool MQ4_FITTED = false;
static const int32_t SENSOR_NOT_FITTED_MV = -1;

static const bool SIDE_FWD_IN1_HIGH[ss::SIDE_COUNT] = {true, false};
static const int8_t ENC_SIGN[ss::WHEEL_COUNT] = {+1, +1, -1, -1};

static const uint32_t SERIAL_BAUD = 115200;
static const uint32_t TICK_MS = 20;
static const uint32_t SLOW_PERIOD_MS = 100;
static const uint32_t PWM_HZ = 20000;
static const uint8_t PWM_BITS = 10;
static const uint8_t ADC_BITS = 12;
static const uint32_t LOOP_WATCHDOG_MS = 1000;
static const uint32_t CORE_0_IDLE_TASK_MASK = 1u << 0;
static const uint32_t STBY_PAD_MASK = 1u << PIN_STBY;
static const int64_t VBAT_DIVIDER_TOP_PLUS_BOTTOM_KOHM = 122;
static const int64_t VBAT_DIVIDER_BOTTOM_KOHM = 22;
static const int64_t MQ4_DIVIDER_TOP_PLUS_BOTTOM_KOHM = 37;
static const int64_t MQ4_DIVIDER_BOTTOM_KOHM = 22;
static const size_t REPLY_CAPACITY = 96;

static volatile int32_t enc_count[ss::WHEEL_COUNT];
static volatile uint8_t enc_state[ss::WHEEL_COUNT];
static volatile uint32_t enc_edges_a[ss::WHEEL_COUNT];
static volatile uint32_t enc_edges_b[ss::WHEEL_COUNT];
static volatile uint32_t enc_double_steps[ss::WHEEL_COUNT];

#if defined(SENTINEL_LOOP_HANG_TEST)
static const uint8_t PIN_HANG_PROBE = 2;
static const uint32_t HANG_PROBE_PAD_MASK = 1u << PIN_HANG_PROBE;
static const uint32_t HOOK_RAN_MARK = 0x484F4F4Bu;
RTC_NOINIT_ATTR static uint32_t hook_ran_mark;
RTC_NOINIT_ATTR static uint32_t probe_level_after_hook;
static volatile uint32_t pads_cut_by_watchdog = STBY_PAD_MASK;
static int probe_level_at_boot = 0;
#else
static const uint32_t pads_cut_by_watchdog = STBY_PAD_MASK;
#endif

extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {
  GPIO.out_w1tc = pads_cut_by_watchdog;
#if defined(SENTINEL_LOOP_HANG_TEST)
  probe_level_after_hook = (GPIO.in >> PIN_HANG_PROBE) & 1u;
  hook_ran_mark = HOOK_RAN_MARK;
#endif
}

static uint8_t read_encoder_levels(uint32_t wheel) {
  return (uint8_t)((gpio_get_level((gpio_num_t)PIN_ENC_A[wheel]) << 1) | gpio_get_level((gpio_num_t)PIN_ENC_B[wheel]));
}

static void IRAM_ATTR enc_isr(void* arg) {
  const uint32_t i = (uint32_t)(uintptr_t)arg;
  const uint8_t cur = read_encoder_levels(i);
  const uint8_t prev = enc_state[i];
  const uint8_t changed = ss::quad_changed(prev, cur);
  enc_count[i] = enc_count[i] + ss::quad_step(prev, cur);
  if (changed & ss::PHASE_A_BIT) enc_edges_a[i] = enc_edges_a[i] + 1;
  if (changed & ss::PHASE_B_BIT) enc_edges_b[i] = enc_edges_b[i] + 1;
  if (changed == ss::BOTH_PHASE_BITS) enc_double_steps[i] = enc_double_steps[i] + 1;
  enc_state[i] = cur;
}

static void pwm_write(int wheel, uint16_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM[wheel], duty);
#else
  ledcWrite(wheel, duty);
#endif
}

static uint16_t pwm_read(int wheel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return (uint16_t)ledcRead(PIN_PWM[wheel]);
#else
  return (uint16_t)ledcRead(wheel);
#endif
}

static void make_readable_output(uint8_t pin) {
  pinMode(pin, OUTPUT);
  gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT);
}

static void write_direction_pins(bool in1_level[ss::SIDE_COUNT], bool in2_level[ss::SIDE_COUNT]) {
  for (int s = 0; s < ss::SIDE_COUNT; ++s) {
    digitalWrite(PIN_IN1[s], in1_level[s] ? HIGH : LOW);
    digitalWrite(PIN_IN2[s], in2_level[s] ? HIGH : LOW);
  }
}

static void apply_outputs(const ss::Core& c) {
  bool in1[ss::SIDE_COUNT] = {false, false};
  bool in2[ss::SIDE_COUNT] = {false, false};
  if (!c.stby) {
    for (int i = 0; i < ss::WHEEL_COUNT; ++i) pwm_write(i, 0);
    digitalWrite(PIN_STBY, LOW);
    write_direction_pins(in1, in2);
    return;
  }
  for (int s = 0; s < ss::SIDE_COUNT; ++s) {
    const bool fwd = c.dir[s] > 0, rev = c.dir[s] < 0;
    in1[s] = c.brake ? true : (SIDE_FWD_IN1_HIGH[s] ? fwd : rev);
    in2[s] = c.brake ? true : (SIDE_FWD_IN1_HIGH[s] ? rev : fwd);
  }
  for (int i = 0; i < ss::WHEEL_COUNT; ++i) if (c.brake || c.duty[i] == 0) pwm_write(i, 0);
  write_direction_pins(in1, in2);
  if (!c.brake) for (int i = 0; i < ss::WHEEL_COUNT; ++i) pwm_write(i, c.duty[i]);
  digitalWrite(PIN_STBY, HIGH);
}

static ss::Core core;
static char line_buf[ss::MAX_LINE + 1];
static size_t line_len = 0;
static bool line_overflow = false;
static uint32_t last_tick_ms = 0;
static uint32_t last_slow_ms = 0;

static void read_pins_back(ss::Core& c) {
  c.pins.stby_pad = (uint8_t)digitalRead(PIN_STBY);
  c.pins.direction_pads = (uint8_t)((digitalRead(PIN_IN1[0]) << 3) | (digitalRead(PIN_IN2[0]) << 2) |
                                    (digitalRead(PIN_IN1[1]) << 1) | digitalRead(PIN_IN2[1]));
  for (int i = 0; i < ss::WHEEL_COUNT; ++i) c.pins.pwm_duty[i] = pwm_read(i);
}

static void copy_encoder_state(ss::Core& c, int32_t counts[ss::WHEEL_COUNT]) {
  noInterrupts();
  for (int i = 0; i < ss::WHEEL_COUNT; ++i) {
    counts[i] = enc_count[i];
    c.phases.edges_a[i] = enc_edges_a[i];
    c.phases.edges_b[i] = enc_edges_b[i];
    c.phases.double_steps[i] = enc_double_steps[i];
    c.phases.level_ab[i] = enc_state[i];
  }
  interrupts();
}

static void report_event() {
  switch (ss::take_event(core)) {
    case ss::EV_DONE: Serial.println("EVT DONE"); break;
    case ss::EV_WATCHDOG: Serial.println("EVT WATCHDOG"); break;
    case ss::EV_STALL: Serial.print("EVT STALL M"); Serial.println(core.stall_wheel + 1); break;
    default: break;
  }
}

static void boot_step_drivers_off() {
  make_readable_output(PIN_STBY);
  digitalWrite(PIN_STBY, LOW);
  for (int s = 0; s < ss::SIDE_COUNT; ++s) {
    make_readable_output(PIN_IN1[s]); digitalWrite(PIN_IN1[s], LOW);
    make_readable_output(PIN_IN2[s]); digitalWrite(PIN_IN2[s], LOW);
  }
}

static void boot_step_pwm_at_zero() {
  for (int i = 0; i < ss::WHEEL_COUNT; ++i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_PWM[i], PWM_HZ, PWM_BITS);
#else
    ledcSetup(i, PWM_HZ, PWM_BITS);
    ledcAttachPin(PIN_PWM[i], i);
#endif
    pwm_write(i, 0);
  }
}

static void boot_step_encoders() {
  for (int i = 0; i < ss::WHEEL_COUNT; ++i) {
    pinMode(PIN_ENC_A[i], INPUT);
    pinMode(PIN_ENC_B[i], INPUT);
    enc_state[i] = read_encoder_levels(i);
    attachInterruptArg(digitalPinToInterrupt(PIN_ENC_A[i]), enc_isr, (void*)(uintptr_t)i, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(PIN_ENC_B[i]), enc_isr, (void*)(uintptr_t)i, CHANGE);
  }
  analogReadResolution(ADC_BITS);
}

static bool boot_step_loop_watchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t config = {};
  config.timeout_ms = LOOP_WATCHDOG_MS;
  config.idle_core_mask = CORE_0_IDLE_TASK_MASK;
  config.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&config) != ESP_OK && esp_task_wdt_init(&config) != ESP_OK) return false;
#else
  if (esp_task_wdt_init(LOOP_WATCHDOG_MS / 1000, true) != ESP_OK) return false;
#endif
  return esp_task_wdt_add(NULL) == ESP_OK;
}

static void print_boot_step(int step, const char* what) {
  read_pins_back(core);
  char text[REPLY_CAPACITY];
  snprintf(text, sizeof text, "BOOT %d %s stby_pad=%u in_pads=%u%u%u%u pwm=%u %u %u %u", step, what,
           (unsigned)core.pins.stby_pad,
           (unsigned)((core.pins.direction_pads >> 3) & 1u), (unsigned)((core.pins.direction_pads >> 2) & 1u),
           (unsigned)((core.pins.direction_pads >> 1) & 1u), (unsigned)(core.pins.direction_pads & 1u),
           (unsigned)core.pins.pwm_duty[0], (unsigned)core.pins.pwm_duty[1], (unsigned)core.pins.pwm_duty[2], (unsigned)core.pins.pwm_duty[3]);
  Serial.println(text);
}

static void read_slow_sensors() {
  core.vbat_mv = BATTERY_SENSE_FITTED
    ? (int32_t)((int64_t)analogReadMilliVolts(PIN_VBAT) * VBAT_DIVIDER_TOP_PLUS_BOTTOM_KOHM / VBAT_DIVIDER_BOTTOM_KOHM)
    : SENSOR_NOT_FITTED_MV;
  core.mq_mv = MQ4_FITTED
    ? (int32_t)((int64_t)analogReadMilliVolts(PIN_MQ4) * MQ4_DIVIDER_TOP_PLUS_BOTTOM_KOHM / MQ4_DIVIDER_BOTTOM_KOHM)
    : SENSOR_NOT_FITTED_MV;
}

static void report_telemetry(uint32_t now) {
  if (core.telemetry && core.mode != ss::DISARMED) {
    char t[REPLY_CAPACITY];
    ss::format_telemetry(core, now, t, sizeof t);
    Serial.println(t);
  }
}

#if defined(SENTINEL_LOOP_HANG_TEST)
static void report_loop_hang_test() {
  char text[REPLY_CAPACITY];
  snprintf(text, sizeof text, "DIAG reset_reason=%d hook_ran=%d probe_after_hook=%u probe_at_boot=%d",
           (int)esp_reset_reason(), hook_ran_mark == HOOK_RAN_MARK ? 1 : 0,
           (unsigned)(hook_ran_mark == HOOK_RAN_MARK ? probe_level_after_hook : 0u), probe_level_at_boot);
  Serial.println(text);
  hook_ran_mark = 0;
}

static void stop_the_loop_if_asked(const char* line) {
  const bool hook_cuts_probe = strcmp(line, "HANG CUT") == 0;
  const bool hook_keeps_probe = strcmp(line, "HANG KEEP") == 0;
  const bool loop_unwatched = strcmp(line, "HANG UNWATCHED") == 0;
  if (!hook_cuts_probe && !hook_keeps_probe && !loop_unwatched) return;
  gpio_set_direction((gpio_num_t)PIN_HANG_PROBE, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_level((gpio_num_t)PIN_HANG_PROBE, 1);
  if (hook_cuts_probe) pads_cut_by_watchdog = STBY_PAD_MASK | HANG_PROBE_PAD_MASK;
  if (loop_unwatched) esp_task_wdt_delete(NULL);
  Serial.println("OK HANG");
  Serial.flush();
  for (;;) {}
}
#endif

void setup() {
#if defined(SENTINEL_LOOP_HANG_TEST)
  probe_level_at_boot = gpio_get_level((gpio_num_t)PIN_HANG_PROBE);
#endif
  boot_step_drivers_off();
  boot_step_pwm_at_zero();

  ss::Config cfg = ss::default_config();
  for (int i = 0; i < ss::WHEEL_COUNT; ++i) cfg.enc_sign[i] = ENC_SIGN[i];
  ss::init(core, cfg);
  apply_outputs(core);

  Serial.begin(SERIAL_BAUD);
  Serial.println();
  print_boot_step(1, "drivers_off");
  print_boot_step(2, "pwm_zero");
  boot_step_encoders();
  print_boot_step(3, "encoders_on");
  print_boot_step(4, boot_step_loop_watchdog() ? "loop_watchdog_on" : "loop_watchdog_FAILED");

  read_slow_sensors();
  char banner[REPLY_CAPACITY];
  ss::format_banner(banner, sizeof banner);
  Serial.println(banner);
#if defined(SENTINEL_LOOP_HANG_TEST)
  report_loop_hang_test();
#endif
  last_tick_ms = millis();
}

static void handle_serial_input() {
  while (Serial.available() > 0) {
    const char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (line_overflow) {
        Serial.println("ERR LONG");
      } else if (line_len > 0) {
        line_buf[line_len] = 0;
#if defined(SENTINEL_LOOP_HANG_TEST)
        stop_the_loop_if_asked(line_buf);
#endif
        char reply[REPLY_CAPACITY];
        read_pins_back(core);
        ss::handle_line(core, line_buf, millis(), reply, sizeof reply);
        apply_outputs(core);
        Serial.println(reply);
        report_event();
      }
      line_len = 0; line_overflow = false;
    } else if (line_len < ss::MAX_LINE) {
      line_buf[line_len++] = ch;
    } else {
      line_overflow = true;
    }
  }
}

void loop() {
  esp_task_wdt_reset();
  handle_serial_input();

  const uint32_t now = millis();
  const uint32_t dt = now - last_tick_ms;
  if (dt < TICK_MS) return;
  last_tick_ms = now;

  int32_t counts[ss::WHEEL_COUNT];
  copy_encoder_state(core, counts);
  ss::tick(core, counts, now, dt);
  apply_outputs(core);
  report_event();

  if (now - last_slow_ms >= SLOW_PERIOD_MS) {
    last_slow_ms = now;
    read_slow_sensors();
    report_telemetry(now);
  }
}
