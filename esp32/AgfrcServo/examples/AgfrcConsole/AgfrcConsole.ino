// AGFRC servo console, 115200 baud. Type one of:
//   connect            find the servo; power it up AFTER the ESP32
//   read               print the config
//   set <off> <value>  change one config byte (both hex), e.g. "set 02 14"
//
// Wiring: TX_PIN and RX_PIN joined -> 330 ohm -> servo signal wire
//         4.7 k from the joined GPIOs to 3.3 V
//         servo + to its own supply, all grounds together
// If the servo needs 5 V signals, put a BSS138 bidirectional level shifter
// between the joined GPIOs (3.3 V side) and the 330 ohm resistor (5 V side).
// Config offsets are in PROTOCOL.md section 5. Keep a copy of "read" first.
#include <AgfrcEsp32.h>

#if CONFIG_IDF_TARGET_ESP32
static const gpio_num_t TX_PIN = GPIO_NUM_25, RX_PIN = GPIO_NUM_26;
#else
static const gpio_num_t TX_PIN = GPIO_NUM_4, RX_PIN = GPIO_NUM_5;
#endif
static agfrc::Esp32Link wire(TX_PIN, RX_PIN);
static agfrc::Servo servo(wire);
static uint8_t cfg[agfrc::kMaxConfig];

static bool ok(agfrc::Status s) {
  if (s != agfrc::Status::Ok) Serial.printf("error: %s\n", agfrc::statusText(s));
  return s == agfrc::Status::Ok;
}

static void printConfig() {
  for (size_t i = 0; i < servo.configSize(); i++)
    Serial.printf("%02x%c", cfg[i], i % 16 == 15 ? '\n' : ' ');
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(60000);
  const esp_err_t e = wire.begin();
  Serial.printf("\nlink: %s. Power the servo, then type connect\n", esp_err_to_name(e));
}

void loop() {
  String line = Serial.readStringUntil('\n');
  line.trim();
  unsigned off, value;
  if (line == "connect") {
    const agfrc::Status s = servo.connect();
    const uint8_t *id = servo.id();
    if (ok(s)) Serial.printf("ID %02x %02x %02x %02x\n", id[0], id[1], id[2], id[3]);
  } else if (line == "read") {
    if (ok(servo.readConfig(cfg))) printConfig();
  } else if (sscanf(line.c_str(), "set %x %x", &off, &value) == 2) {
    if (!ok(servo.readConfig(cfg))) return;
    if (off >= servo.configSize() || value > 0xFF) {
      Serial.println("error: out of range");
      return;
    }
    cfg[off] = value;
    if (ok(servo.writeConfig(cfg))) Serial.println("saved and verified");
  } else if (line.length()) {
    Serial.println("commands: connect, read, set <off> <value>");
  }
}
