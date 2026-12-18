# Smart Greenhouse Control System

IoT-based greenhouse monitoring and closed-loop environmental control system using **ESP32, MQTT, Node-RED, and feedback control**.

## Overview

This project implements an automated greenhouse control system that monitors environmental conditions and coordinates multiple actuators to maintain suitable growing conditions.

The ESP32 performs sensor acquisition and actuator interfacing, while Node-RED provides supervisory control, feedback algorithms, MQTT communication, and system monitoring.

The final architecture focuses on distributed control using:

* ESP32
* MQTT
* Node-RED
* Temperature and humidity sensing
* Soil moisture sensing
* Light intensity sensing
* Fan speed control
* Mist control
* Irrigation control
* Grow light control

## System Architecture

```text
Sensors
   │
   ▼
 ESP32
   │
   │ MQTT
   ▼
Node-RED
   │
   ├── Fan PID Controller
   ├── Mist Supervisor
   ├── Irrigation Controller
   ├── Grow Light Controller
   └── Safety / Operating Logic
   │
   │ MQTT
   ▼
 ESP32
   │
   ▼
Actuators
```

## Hardware

### Controller

* ESP32

### Sensors

* Air temperature sensor
* Relative humidity sensor
* Soil moisture sensors
* BH1750 light intensity sensor

### Actuators

* PWM-controlled ventilation fan
* Mist solenoid
* Irrigation pump
* Grow light

## Control Architecture

The system separates fast actuator control from slower supervisory decisions.

### Fan PID Control

The ventilation fan is controlled using a discrete PID controller.

The temperature control error is defined as:

```text
e(k) = T(k) - Tsp(k)
```

where:

* `T(k)` is the measured greenhouse temperature
* `Tsp(k)` is the temperature setpoint

The controller adjusts the fan PWM output according to the temperature error.

The output is constrained to the actuator operating range.

```text
Temperature
     │
     ▼
Error Calculation
     │
     ▼
PID Controller
     │
     ▼
PWM Limiter
     │
     ▼
Ventilation Fan
```

## Mist Supervisor

Mist control operates as a slower supervisory loop.

The controller evaluates:

* Relative humidity
* Fan operating level
* Average fan PWM
* Temperature-control demand
* Maximum permitted mist duty

Mist is enabled only when operating conditions are safe.

The supervisory strategy coordinates mist operation with ventilation instead of controlling the two actuators independently.

```text
Fan PWM History
      │
      ▼
Average Fan Demand
      │
      ▼
Mist Supervisor
      │
      ├── Humidity Safety Check
      ├── Minimum Airflow Check
      └── Duty Calculation
      │
      ▼
Mist Solenoid
```

## Irrigation Control

Soil moisture is used as feedback for irrigation.

The pump controller uses:

* Soil moisture threshold
* Hysteresis / deadband
* Duty-window control
* Soak delay
* Maximum pump operating time
* Safe OFF behavior for invalid data

A fixed control window determines the pump ON duration from the calculated duty cycle.

Example:

```text
10 s control window

30% duty → 3 s ON
50% duty → 5 s ON
```

## Grow Light Control

The BH1750 provides measured light intensity in lux.

The grow light controller uses separate ON and OFF thresholds to prevent rapid switching around a single threshold.

```text
Low light
   ↓
Grow light ON

Sufficient light
   ↓
Grow light OFF
```

## Safety Logic

The control system includes supervisory conditions to prevent unsafe actuator operation.

Examples include:

* Maximum humidity limit
* Minimum fan airflow before mist operation
* Pump operating-time limit
* Invalid sensor-data handling
* Safe actuator shutdown
* Manual / automatic operating modes
* Coordinated actuator shutdown before deep sleep

## MQTT Communication

MQTT is used as the communication layer between the ESP32 and Node-RED.

```text
ESP32
  │
  ├── Sensor measurements
  │
  ▼
MQTT Broker
  │
  ▼
Node-RED
  │
  ├── Control algorithms
  ├── Supervisory logic
  └── Monitoring
  │
  ▼
MQTT Broker
  │
  ├── Fan command
  ├── Mist command
  ├── Pump command
  └── Grow light command
  │
  ▼
ESP32
```

## Node-RED

The main Node-RED control flow is provided in:

```text
greenhouse_automation_flow.json
```

The flow contains the final supervisory and environmental control architecture.

It can be imported into Node-RED using:

```text
Menu → Import → Select a file
```

## ESP32 Firmware

The main ESP32 firmware is located in:

```text
smart_greenhouse_esp32/
└── smart_greenhouse_esp32.ino
```

The firmware handles sensor acquisition, MQTT communication, and actuator interfacing.

Wi-Fi credentials are kept out of the repository. Before uploading, copy
`smart_greenhouse_esp32/secrets.example.h` to `secrets.h` in the same folder and fill in your
network name and password. `secrets.h` is listed in `.gitignore`.

## MATLAB Model

A MATLAB implementation used for control-system analysis and simulation is provided as:

```text
greenhouse_node_red_exact_with_control_toolbox.m
```

This model was used to evaluate the control behavior corresponding to the Node-RED implementation.

## System Diagrams

Engineering diagrams are available in:

```text
diagram/
```

They include diagrams for:

* Overall Node-RED architecture
* ESP32 logic
* Sensor acquisition
* MQTT communication
* Fan PID control
* Mist control
* Irrigation control
* Grow light control
* Safety logic
* Deep sleep sequence

## Repository Structure

```text
smart-greenhouse-control/
│
├── README.md
├── .gitignore
│
├── greenhouse_automation_flow.json
├── greenhouse_node_red_exact_with_control_toolbox.m
│
├── smart_greenhouse_esp32/
│   └── smart_greenhouse_esp32.ino
│
└── diagram/
    ├── Node-red.png
    ├── ESP32 logic.png
    ├── Fan PID controller.png
    ├── mist control.png
    ├── Pump PI.png
    ├── Led control.png
    ├── safety.png
    └── ...
```

## Technologies

| Technology  | Purpose                                |
| ----------- | -------------------------------------- |
| ESP32       | Embedded sensing and actuator control  |
| Node-RED    | Supervisory and feedback control       |
| MQTT        | Communication                          |
| Mosquitto   | MQTT broker                            |
| MATLAB      | Control-system simulation and analysis |
| PID Control | Temperature / fan regulation           |
| BH1750      | Light intensity measurement            |

## Project Focus

This project demonstrates integration across:

* Embedded systems
* IoT communication
* Feedback control
* Environmental automation
* Sensor integration
* Supervisory control
* Safety logic
* System-level engineering

## Author

**Anthony Nguyen**

Mechatronics / Robotics Engineering Student

Focus areas:

* Robotics
* Embedded Systems
* Control Engineering
* IoT
* Industrial Automation
