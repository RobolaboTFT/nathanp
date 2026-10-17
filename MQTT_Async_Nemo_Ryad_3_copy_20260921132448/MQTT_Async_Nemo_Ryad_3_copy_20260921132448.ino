#include <WiFi.h>
#include <AsyncMqttClient.h>
#include <Ticker.h>
#include <ESP32Servo.h>
#include <ArduinoOTA.h>

#include <Wire.h>
#include <LSM303.h>

const char* ssid = "robolaboros";
const char* password = "robolaboros";
const char* mqtt_server = "192.168.0.235";
const int mqttPort = 1883;

// DEFAULT IDENTITY: Will be overwritten by the Dashboard on boot
String robotName = "Unassigned"; 

Servo Moteur1;
Servo Moteur2;
Servo Moteur3;

LSM303 compass;

float pi = 3.141592;

// DEFAULT CALIBRATION: Will be overwritten by the Dashboard on boot
float x_offset = 0, y_offset = 0;
float x_scale = 1, y_scale = 1;

// AUTO-CALIBRATION (state 4): robot spins in place and records raw min/max
unsigned long CALIB_DURATION_MS = 20000;   // overridable via <name>/calib_duration (seconds)
float CALIB_SPIN = 20;                      // PWM offset from neutral 90, overridable via <name>/calib_spin
const unsigned long CALIB_SETTLE_MS = 1500; // ignore samples while spinning up
const float CALIB_MIN_SPAN = 500;
unsigned long calib_start = 0;
float mx_min, mx_max, my_min, my_max;
float calib_progress = 0;

float data = 0;
float Kp1 = 0, Kp2 = 0, Kp3 = 0;
float Ki1 = 0, Ki2 = 0;
float Kd1 = 0, Kd2 = 0, Kd3 = 0;

float x_pos = 0, y_pos = 0;
int state = 3;

float desired_direction = 0, desired_rotation = 0, desired_orientation = 0;
float desired_x_pos = 0, desired_y_pos = 0;

float level = 0;
float measured_orientation = 0;
float M1 = 0, M2 = 0, M3 = 0;
float F1 = 0, F2 = 0, F3 = 0;

unsigned long realtime = 0; 
float dt = 0;
float prex = -1, prey = -1;
float dir_theta = 0;
float headingerror = 0, integral = 0, previouserror = 0;
float computed_direction = 0, dir_error = 0;
float poserrorx = 0, poserrory = 0, previous_position_error = 0;
float distance = 0, speedadjust = 0, integral2 = 0, prev_dir_error = 0;

static unsigned long lastPub = 0;
volatile unsigned long last_mqtt_rx = 0; // written from the MQTT task, read in loop()

AsyncMqttClient mqttClient;
Ticker wifiReconnectTimer;
Ticker mqttReconnectTimer;

void resetval() {
  integral = 0;
  integral2 = 0;
  previouserror = 0;
  prev_dir_error = 0;
}

void startCalibration() {
  calib_start = millis();
  calib_progress = 0;
  mx_min = 32767; mx_max = -32768;
  my_min = 32767; my_max = -32768;
  Serial.println("Compass calibration started.");
}

void publishCalibResult(String result) {
  mqttClient.publish((robotName + "/calib_result").c_str(), 1, false, result.c_str());
  Serial.println("Calibration result: " + result);
}

void finishCalibration() {
  state = 3;
  M1 = 90; M2 = 90; M3 = 90;

  float xs = mx_max - mx_min;
  float ys = my_max - my_min;
  if (xs < CALIB_MIN_SPAN || ys < CALIB_MIN_SPAN) {
    publishCalibResult("FAIL,span too small (robot did not turn?)");
    return;
  }
  if (xs / ys < 0.6 || xs / ys > 1.6) {
    publishCalibResult("FAIL,x/y scale ratio out of range");
    return;
  }

  x_offset = (mx_max + mx_min) / 2;
  y_offset = (my_max + my_min) / 2;
  x_scale = xs;
  y_scale = ys;
  calib_progress = 100;
  publishCalibResult(String(x_offset, 0) + "," + String(y_offset, 0) + "," + String(x_scale, 0) + "," + String(y_scale, 0));
}

void onMqttMessage(char* topic, char* payload, AsyncMqttClientMessageProperties properties,
                   size_t len, size_t index, size_t total) {
  last_mqtt_rx = millis(); 

  String message = "";
  for (size_t i = 0; i < len; i++) {
    message += (char)payload[i];
  }

  // Intercept Dashboard Initialization Response
  String mac = WiFi.macAddress();
  if (String(topic) == "Init/" + mac) {
    int comma1 = message.indexOf(',');
    int comma2 = message.indexOf(',', comma1 + 1);
    int comma3 = message.indexOf(',', comma2 + 1);
    int comma4 = message.indexOf(',', comma3 + 1);

    if (comma1 > 0 && comma4 > 0) {
      robotName = message.substring(0, comma1);
      x_offset = message.substring(comma1 + 1, comma2).toFloat();
      y_offset = message.substring(comma2 + 1, comma3).toFloat();
      x_scale = message.substring(comma3 + 1, comma4).toFloat();
      y_scale = message.substring(comma4 + 1).toFloat();

      Serial.println("--- SWARM INITIALIZED ---");
      Serial.println("Identity: " + robotName);
      
      // Subscribe to our freshly assigned command topics
      mqttClient.subscribe((robotName + "/#").c_str(), 0);
      ArduinoOTA.setHostname(robotName.c_str()); 
    }
    return; // Exit function so we don't try to parse this string as a float
  }

  // Process standard telemetry commands
  data = message.toFloat();

  if (String(topic) == robotName + "/Kp1") { resetval(); Kp1 = data; }
  else if (String(topic) == robotName + "/Kp2") { resetval(); Kp2 = data; }
  else if (String(topic) == robotName + "/Kp3") { resetval(); Kp3 = data; }
  else if (String(topic) == robotName + "/Ki1") { resetval(); Ki1 = data; }
  else if (String(topic) == robotName + "/Ki2") { resetval(); Ki2 = data; }
  else if (String(topic) == robotName + "/Kd1") { resetval(); Kd1 = data; }
  else if (String(topic) == robotName + "/Kd2") { resetval(); Kd2 = data; }
  else if (String(topic) == robotName + "/Kd3") { resetval(); Kd3 = data; }
  else if (String(topic) == robotName + "/x_pos") { prex = x_pos; x_pos = data; }
  else if (String(topic) == robotName + "/y_pos") { prey = y_pos; y_pos = data; }
  else if (String(topic) == robotName + "/state") {
    resetval();
    if (state == 4 && int(data) != 4) { publishCalibResult("FAIL,cancelled"); }
    state = int(data);
    if (state == 4) { startCalibration(); }
  }
  else if (String(topic) == robotName + "/calib_duration") { CALIB_DURATION_MS = data * 1000; }
  else if (String(topic) == robotName + "/calib_spin") { CALIB_SPIN = data; }
  else if (String(topic) == robotName + "/desired_direction") { resetval(); desired_direction = data; }
  else if (String(topic) == robotName + "/desired_rotation") { resetval(); desired_rotation = data; }
  else if (String(topic) == robotName + "/desired_orientation") { resetval(); desired_orientation = data; }
  else if (String(topic) == robotName + "/desired_x_pos") { resetval(); desired_x_pos = data; }
  else if (String(topic) == robotName + "/desired_y_pos") { resetval(); desired_y_pos = data; }
  else if (String(topic) == robotName + "/level") { level = data / 100; }
}

void connectToMqtt() {
  Serial.println("Connecting to MQTT...");
  mqttClient.connect();
}

void onMqttConnect(bool sessionPresent) {
  Serial.println("Connected to MQTT.");
  
  // Ask the Dashboard for Identity and Calibration on boot
  String mac = WiFi.macAddress();
  mqttClient.subscribe(("Init/" + mac).c_str(), 0); 
  mqttClient.publish("Swarm/Hello", 0, false, mac.c_str());
  
  last_mqtt_rx = millis();
}

void onMqttDisconnect(AsyncMqttClientDisconnectReason reason) {
  Serial.println("MQTT Disconnected.");
  mqttReconnectTimer.once(2, connectToMqtt);
}

void connectToWifi() {
  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);
}

void onWifiConnect(WiFiEvent_t event, WiFiEventInfo_t info) {
  Serial.print("Connected! IP: ");
  Serial.println(WiFi.localIP());
  connectToMqtt();
}

void onWifiDisconnect(WiFiEvent_t event, WiFiEventInfo_t info) {
  Serial.println("WiFi lost connection, reconnecting...");
  wifiReconnectTimer.once(2, connectToWifi);
}

void setup() {
  Serial.begin(115200);

  Moteur1.attach(25, 1000, 2000);
  Moteur2.attach(26, 1000, 2000);
  Moteur3.attach(32, 1000, 2000);

  Wire.begin(21, 22);
  compass.init();
  compass.enableDefault();

  WiFi.onEvent(onWifiConnect, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.onEvent(onWifiDisconnect, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  connectToWifi();

  mqttClient.onConnect(onMqttConnect);
  mqttClient.onDisconnect(onMqttDisconnect);
  mqttClient.onMessage(onMqttMessage);
  mqttClient.setServer(mqtt_server, mqttPort);

  ArduinoOTA.onStart([]() { Moteur1.write(90); Moteur2.write(90); Moteur3.write(90); });
  ArduinoOTA.begin();
}

void loop() {
  ArduinoOTA.handle();

  // Signed difference: last_mqtt_rx can be updated by the MQTT task just after millis() is read,
  // which would make an unsigned difference wrap around to ~4 billion and trigger a false timeout.
  unsigned long last_rx = last_mqtt_rx;
  long since_rx = (long)(millis() - last_rx);
  if (since_rx > 1000) {
    if (state != 3) {
      Serial.println("CRITICAL: MQTT timeout (" + String(since_rx) + " ms). Forcing STOP mode.");
      if (state == 4) { publishCalibResult("FAIL,timeout"); }
      state = 3;
    }
  }

  unsigned long current_time = micros();
  dt = (current_time - realtime) / 1000000.0; 

  if (dt >= 0.01) {
    compass.read();
    float x = (compass.m.x - x_offset) / x_scale;
    float y = (compass.m.y - y_offset) / y_scale;
    float heading = atan2(y, x);
    if (heading < 0) heading += 2 * PI;
    measured_orientation = heading * 180.0 / PI;

    if (state == 0) {
      dir_theta = desired_direction * pi / 180;
      headingerror = fmod( desired_orientation - measured_orientation + 180 , 360 )- 180;
      integral = integral + headingerror * dt;

      F1 = 2 * cos(dir_theta) / sqrt(3) + headingerror * (Kp1) + (integral * Ki1) + (headingerror - previouserror) * Kd1 / dt;
      F2 = -(cos(dir_theta) + sqrt(3) * sin(dir_theta)) / sqrt(3) + headingerror * (Kp1) + (integral * Ki1) + (headingerror - previouserror) * Kd1 / dt;
      F3 = -(cos(dir_theta) - sqrt(3) * sin(dir_theta)) / sqrt(3) + headingerror * (Kp1) + (integral * Ki1) + (headingerror - previouserror) * Kd1 / dt;

      M1 = 90 + F1 * 90 * sqrt(3) / 2;
      M2 = 90 + F2 * 90 * sqrt(3) / 2; 
      M3 = 90 + F3 * 90 * sqrt(3) / 2;

      M1 = (M1 - 90) * level + 90;
      M2 = (M2 - 90) * level + 90;
      M3 = (M3 - 90) * level + 90;

      previouserror = headingerror;
    }

    else if (state == 1) {
      integral = integral + (desired_rotation - measured_orientation) * dt;
      M1 = (desired_rotation - measured_orientation) * (Kp1) + (integral * Ki1) + (desired_rotation - measured_orientation - previouserror) * Kd1 / dt + 90;
      M2 = (desired_rotation - measured_orientation) * (Kp1) + (integral * Ki1) + (desired_rotation - measured_orientation - previouserror) * Kd1 / dt + 90;
      M3 = (desired_rotation - measured_orientation) * (Kp1) + (integral * Ki1) + (desired_rotation - measured_orientation - previouserror) * Kd1 / dt + 90;
      M1 = (M1 - 90) * level + 90; M2 = (M2 - 90) * level + 90; M3 = (M3 - 90) * level + 90;
      previouserror = desired_rotation - measured_orientation;
    }

    else if (state == 2 && prex != -1) {
      poserrorx = desired_x_pos - x_pos;
      poserrory = desired_y_pos - y_pos;
      computed_direction = -atan2(y_pos - prey, x_pos - prex);
      if (computed_direction > PI) { computed_direction -= 2 * PI; }

      dir_error = -atan2(poserrory, poserrorx) - computed_direction;
      if (dir_error > PI) { dir_error -= 2 * PI; }
      if (dir_error < -PI) { dir_error += 2 * PI; }

      integral2 = integral2 + dir_error * dt;
      dir_theta = -atan2(poserrory, poserrorx) + dir_error * Kp2 + integral2 * Ki2 + (dir_error - prev_dir_error) * Kd2 / dt;
      prev_dir_error = dir_error;

      headingerror = fmod(desired_orientation - measured_orientation + 180, 360) - 180;
      integral = integral + headingerror * dt;

      F1 = 2 * cos(dir_theta) / sqrt(3) + headingerror * (Kp1) + (integral * Ki1) + (headingerror - previouserror) * Kd1 / dt;
      F2 = -(cos(dir_theta) + sqrt(3) * sin(dir_theta)) / sqrt(3) + headingerror * (Kp1) + (integral * Ki1) + (headingerror - previouserror) * Kd1 / dt;
      F3 = -(cos(dir_theta) - sqrt(3) * sin(dir_theta)) / sqrt(3) + headingerror * (Kp1) + (integral * Ki1) + (headingerror - previouserror) * Kd1 / dt;

      M1 = 90 + F1 * 90 * sqrt(3) / 2; M2 = 90 + F2 * 90 * sqrt(3) / 2; M3 = 90 + F3 * 90 * sqrt(3) / 2;
      distance = sqrt(pow(poserrorx, 2) + pow(poserrory, 2));
      speedadjust = level;
      if ((((distance - previous_position_error) / dt) * Kd3 + distance * Kp3) < 1) {
        speedadjust = level * (((distance - previous_position_error) / dt) * Kd3 + distance * Kp3);
      }
      M1 = (M1 - 90) * speedadjust + 90; M2 = (M2 - 90) * speedadjust + 90; M3 = (M3 - 90) * speedadjust + 90;
      previouserror = headingerror; previous_position_error = distance;
    }

    else if (state == 3) { M1 = 90; M2 = 90; M3 = 90; }

    else if (state == 4) {
      // All three thrusters push the same way -> robot spins in place
      M1 = 90 + CALIB_SPIN; M2 = 90 + CALIB_SPIN; M3 = 90 + CALIB_SPIN;

      unsigned long elapsed = millis() - calib_start;
      if (elapsed > CALIB_SETTLE_MS) {
        if (compass.m.x < mx_min) mx_min = compass.m.x;
        if (compass.m.x > mx_max) mx_max = compass.m.x;
        if (compass.m.y < my_min) my_min = compass.m.y;
        if (compass.m.y > my_max) my_max = compass.m.y;
      }
      calib_progress = 100.0 * elapsed / CALIB_DURATION_MS;
      if (elapsed >= CALIB_DURATION_MS) { finishCalibration(); }
    }

    if (M1 < 0) { M1 = 0; }
    if (M2 < 0) { M2 = 0; }
    if (M3 < 0) { M3 = 0; }
    if (M1 > 180) { M1 = 180; }
    if (M2 > 180) { M2 = 180; }
    if (M3 > 180) { M3 = 180; }

    Moteur1.write(M1); Moteur2.write(M2); Moteur3.write(M3);
    realtime = current_time; 
  }

  if (millis() - lastPub > 50 && robotName != "Unassigned") {
    mqttClient.publish((robotName + "/measured_orientation").c_str(), 0, false, String(measured_orientation).c_str());
    mqttClient.publish((robotName + "/M1").c_str(), 0, false, String(M1).c_str());
    mqttClient.publish((robotName + "/M2").c_str(), 0, false, String(M2).c_str());
    mqttClient.publish((robotName + "/M3").c_str(), 0, false, String(M3).c_str());
    mqttClient.publish((robotName + "/computed_direction").c_str(), 0, false, String(computed_direction).c_str());
    if (state == 4) {
      mqttClient.publish((robotName + "/calib_progress").c_str(), 0, false, String(calib_progress).c_str());
    }
    lastPub = millis();
  }
}