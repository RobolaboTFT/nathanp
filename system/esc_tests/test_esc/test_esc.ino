// Tests ONE ESC, on GPIO 13: 16-bit PWM (0.3 us steps), no Wi-Fi or MQTT.
// Used to measure the deadband of each ESC and compute its trim (README, section 6.4).
// ESP32 core 2.0.x.
//
// PROPELLERS CLEAR. Red wire of the ESC unplugged from VIN while USB is plugged in
// (black and signal wires stay connected, the ESC is powered by the battery).
//
// Serial monitor at 115200 baud (arduino-cli: --config dtr=off --config rts=off):
//   1500 + Enter   -> sends 1500 us to the ESC (1400 to 1600)
//   out of range   -> back to 1500 us

const int PIN = 13;
const int CHANNEL = 0;
const int FREQ = 50;       // Hz, so a period of 20000 us
const int BITS = 16;
const int MIN_US = 1400, MAX_US = 1600;  // close to neutral, for safety

uint32_t usToDuty(int us) {
  return (uint32_t)((uint64_t)us * 65536 / 20000);
}

void sendUs(int us) {
  ledcWrite(CHANNEL, usToDuty(us));
  Serial.printf("Signal : %d us\n", us);
}

void setup() {
  Serial.begin(115200);
  ledcSetup(CHANNEL, FREQ, BITS);
  ledcWrite(CHANNEL, usToDuty(1500));  // neutral ready before the pin is driven
  ledcAttachPin(PIN, CHANNEL);
  sendUs(1500);
}

// Reads digits until Enter. Any other byte (noise such as \0 or 0x80) is ignored,
// so that it does not bring the signal back to 1500.
String buf;

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '0' && c <= '9') {
      if (buf.length() < 6) buf += c;
    } else if (c == '\n' || c == '\r') {
      if (buf.length() > 0) {
        int us = buf.toInt();
        if (us < MIN_US || us > MAX_US) us = 1500;
        sendUs(us);
      }
      buf = "";
    }
  }
}
