#include <Servo.h>

const int SERVO_PIN = D5;
const int MIN_ANGLE = 60;
const int MAX_ANGLE = 120;
const unsigned long SERVO_TIMEOUT_MS = 3000;
const size_t MAX_COMMAND_LENGTH = 32;

Servo test_servo;
String command_line;
bool discard_line = false;
unsigned long last_servo_command_ms = 0;

void handle_command(const String& command) {
  if (command == "PING") {
    Serial1.println("PONG");
    return;
  }

  if (command == "STOP") {
    test_servo.detach();
    Serial1.println("STOPPED");
    return;
  }

  if (!command.startsWith("SERVO ")) {
    Serial1.println("ERR COMMAND");
    return;
  }

  String angle_text = command.substring(6);
  if (angle_text.length() == 0 || angle_text.length() > 3) {
    Serial1.println("ERR ANGLE");
    return;
  }
  for (size_t i = 0; i < angle_text.length(); ++i) {
    if (angle_text[i] < '0' || angle_text[i] > '9') {
      Serial1.println("ERR ANGLE");
      return;
    }
  }

  int angle = angle_text.toInt();
  if (angle < MIN_ANGLE || angle > MAX_ANGLE) {
    Serial1.println("ERR RANGE 60 120");
    return;
  }

  // The first pulse uses the requested target; boot does not attach the servo.
  if (!test_servo.attached()) {
    test_servo.attach(SERVO_PIN, 1000, 2000, angle);
  } else {
    test_servo.write(angle);
  }
  last_servo_command_ms = millis();
  Serial1.print("OK SERVO ");
  Serial1.println(angle);
}

void setup() {
  // Receive Pi commands on D7, away from the USB programming RX pin.
  Serial.begin(115200, SERIAL_8N1, SERIAL_RX_ONLY);
  Serial.swap();

  // Reply on D4/GPIO2 instead of the boot-low pin D8/GPIO15.
  Serial1.begin(115200);
  command_line.reserve(MAX_COMMAND_LENGTH);
  Serial1.println("READY");
}

void loop() {
  // Bound input work so even a continuous stream cannot starve the timeout.
  for (int count = 0; count < 64 && Serial.available() > 0; ++count) {
    char next = Serial.read();
    if (next == '\n') {
      if (discard_line) {
        Serial1.println("ERR LINE");
      } else {
        command_line.trim();
        handle_command(command_line);
      }
      command_line = "";
      discard_line = false;
    } else if (!discard_line) {
      bool invalid_byte = (next < 32 && next != '\r') || next > 126;
      if (invalid_byte || command_line.length() >= MAX_COMMAND_LENGTH) {
        command_line = "";
        discard_line = true;
      } else {
        command_line += next;
      }
    }
  }

  if (test_servo.attached() &&
      millis() - last_servo_command_ms >= SERVO_TIMEOUT_MS) {
    test_servo.detach();
    Serial1.println("TIMEOUT SERVO");
  }
}
