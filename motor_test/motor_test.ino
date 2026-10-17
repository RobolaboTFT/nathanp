#include <ESP32Servo.h>

// Same motor setup as the main Aetherius sketch.
// Command is a literal 0 (servo angle 0 -> 1000 us pulse), for ESCs whose neutral is no longer 90.
const int MOTOR_CMD = 0;

Servo Moteur1;
Servo Moteur2;
Servo Moteur3;

void setup() {
  Serial.begin(115200);

  Moteur1.attach(25, 1000, 2000);
  Moteur2.attach(26, 1000, 2000);
  Moteur3.attach(32, 1000, 2000);

  Moteur1.write(MOTOR_CMD);
  Moteur2.write(MOTOR_CMD);
  Moteur3.write(MOTOR_CMD);

  Serial.println("Motors initialized to 0.");
}

void loop() {
  // Keep re-sending the command so the ESCs keep receiving a valid signal.
  Moteur1.write(MOTOR_CMD);
  Moteur2.write(MOTOR_CMD);
  Moteur3.write(MOTOR_CMD);
  delay(20);
}
