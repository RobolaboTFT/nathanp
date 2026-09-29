# Firmware & Dashboard Refactoring Report

This document outlines the critical safety, reliability, and maintainability upgrades implemented in the Nemo Swarm project. These changes address physical safety risks, mathematical instability in the control loop, and heavy technical debt in the firmware deployment process.

---

## 1. Network Watchdog & Fail-Safe (Safety Upgrade)

### Problem

Previously, the ESP32 firmware lacked a timeout mechanism for its MQTT connection. If the robot drove out of WiFi range or the dashboard crashed, the robot retained its last known `etat` (state) and target coordinates, causing it to drive endlessly without any vision feedback.

### Implementation

A 1-second network watchdog was introduced. Because the Python dashboard publishes coordinates at roughly 30Hz, a 1000ms silence guarantees a broken connection.

### Changes in `MQTT_Async_Nemo_Ryad_2.ino`

1. A global timer was added to track the last received message:

```cpp
unsigned long last_mqtt_rx = 0; // Watchdog timer
```

2. The timer is refreshed every time the dashboard recieves a message:

```cpp
void onMqttMessage(...) {
  last_mqtt_rx = millis(); // Reset watchdog
  // ...
```

3. We check the the connection timeout and put robots to STOP if so

```cpp
void loop() {
  ArduinoOTA.handle();

  // Network Watchdog Fail-Safe
  if (millis() - last_mqtt_rx > 1000) {
    if (etat != 3) {
      Serial.println("CRITICAL: MQTT timeout. Forcing STOP mode.");
      etat = 3;
    }
  }
  // ...
```

## 2. Improved time resolution in PID

### Problem

The original PID loop calculated dt using `millis()`:

```cpp
dt = millis() - realtime;
if (dt <= 0) dt = 1;
```

Because the loop executed faster than 1 millisecond, dt constantly evaluated to 0 and was coerced to 1. This wronged the Integral and Derivative PID terms, causing massive spikes in motor commands or robots not reacting to the PDI correction anymore.

### Implementation

We now mesure the time with a $1\mu s$ precision using `micros()`.
Wrapped the entire kinematic and PID execution block in a 100Hz gate.

### Changes in `MQTT_Async_Nemo_Ryad_2.ino`

```cpp
unsigned long current_time = micros();
  dt = (current_time - realtime) / 1000000.0; // Precise dt in seconds

  // Gated Control Loop (Execute exactly at 100Hz / 0.01s)
  if (dt >= 0.01) {
    // 1. Read Compass (Moved here for minimum latency)
    compass.read();

    // 2. PID Calculations...

    // 3. Write to Motors...

    // 4. Update realtime ONLY after the loop executes
    realtime = current_time;
  }
```

## 3. 180° problem

## 4. Universal robot softwart and SSOT architecture

### Problem

The ESP32 firmware previously hardcoded the robot's identity (String robotName = "Nemo3";) and its physical compass calibration offsets (x_offset = -669, etc.)[cite: 2]. Maintaining the swarm required managing 5 separate C++ files or risking wildly inaccurate headings by sharing one calibration file across all robots.

### Implementation

A "Single Source of Truth" (SSOT) architecture was introduced. All network, identity, and calibration settings were moved to a config.json file on the Ground Station PC. The firmware is now universally identical for all robots.

1. New `config.json`

```json
{
  "network": {
    "broker_ip": "192.168.0.100",
    "broker_port": 1883
  },
  "robots": {
    "24:62:AB:CD:EF:01": { "id": "Nemo1", "calib": [-600, 400, 4500, 4500] },
    "88:13:BF:0C:43:7C": { "id": "Nemo2", "calib": [-610, 410, 4510, 4510] },
    "24:62:AB:CD:EF:03": { "id": "Nemo3", "calib": [-669, 448, 4491, 4588] },
    "24:62:AB:CD:EF:04": { "id": "Nemo4", "calib": [-620, 420, 4520, 4520] },
    "24:62:AB:CD:EF:05": { "id": "Nemo5", "calib": [-630, 430, 4530, 4530] },
    "24:62:AB:CD:EF:06": { "id": "Nemo6", "calib": [-630, 430, 4530, 4530] }
  }
}
```

2. Greeting with macAdress in `MQTT_Async_Nemo_Ryad_2.ino`

```cpp
void onMqttConnect(bool sessionPresent) {
  String mac = WiFi.macAddress();
  mqttClient.subscribe(("Init/" + mac).c_str(), 0);
  mqttClient.publish("Swarm/Hello", 0, false, mac.c_str());
}
```

3. Receiving macAdress in `dashboard.py`

```python
if topic == "Swarm/Hello":
            mac = value_str.strip()
            if mac in config["robots"]:
                robot_info = config["robots"][mac]
                r_id = robot_info["id"]
                cal = robot_info["calib"]

                init_string = f"{r_id},{cal[0]},{cal[1]},{cal[2]},{cal[3]}"
                client.publish(f"Init/{mac}", init_string)
```

4. Receiving and parsin the initialization data in `MQTT_Async_Nemo_Ryad_2.ino`

```cpp
if (String(topic) == "Init/" + mac) {
    // ... String parsing logic ...
    robotName = parsed_name;
    x_offset = parsed_x_offset;
    // ...

    // Subscribe to standard command topics using the new identity
    mqttClient.subscribe((robotName + "/#").c_str(), 0);
    return;
  }
```

## 5.Another change
