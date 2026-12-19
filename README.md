<p align="center">
  <img src="docs/images/logo.png" alt="Cyclops" width="480">
</p>

<p align="center">
  <b>A remote-driven warehouse courier robot with a live floor map.</b><br>
  Built on the iRobot Create CyBot with a TM4C123 microcontroller, bare-metal C and a Python control station.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/MCU-TM4C123-c41e3a" alt="TM4C123">
  <img src="https://img.shields.io/badge/firmware-C%20(bare%20metal)-555555" alt="C">
  <img src="https://img.shields.io/badge/GUI-Python%20%2B%20pygame--ce-3776ab" alt="Python">
  <img src="https://img.shields.io/badge/link-WiFi%20%E2%86%92%20UART-2ea44f" alt="WiFi">
  <img src="https://img.shields.io/badge/course-CprE%20288%20%40%20Iowa%20State-f1be48" alt="CprE 288">
</p>

<p align="center">
  <img src="docs/images/cybot.jpg" alt="Cyclops robot" width="48%">
  <img src="docs/images/gui_run.png" alt="Live map after a run" width="44%">
</p>

---

## Overview

In a busy warehouse, a technician should not have to walk the floor to fetch a part. **Cyclops** is a small courier robot that an operator drives from a laptop. It carries parts from the supply station to a parking bay. The operator never sees the floor directly, so the robot reports everything it senses, and the GUI turns that into a live map of the warehouse.

Along the way Cyclops:

- **scans** the area with an IR sensor and a PING ultrasonic sensor on a servo turret
- **sorts** tall objects into support pillars and equipment carts by width
- **avoids** short objects it bumps into and holes in the floor on its own
- **stops** at the boundary tape and re-aligns the map to it
- **parks** in a bay, plays a tune and turns on a green light for pickup

| On the field | On the map | How it is found |
|---|---|---|
| Tall thin object | Support pillar (blue) | Scan, narrower than 8 cm |
| Tall wide object | Equipment cart (teal) | Scan, 8 cm or wider |
| Short object | Parts bin (orange) | Bumper |
| Hole | Maintenance opening (red tile) | Floor sensors on the black tape |
| Boundary tape | White X | Floor sensors on the white tape |
| Start spot | Supply station | Fixed at power on |
| Parking spot | BAY 1 / BAY 2 | Where the operator presses park |

## Demo

<p align="center">
  <img src="docs/images/gui.png" alt="Cyclops GUI" width="80%">
</p>

<p align="center">
  <img src="docs/images/field.jpg" alt="Test field" width="30%">
  <img src="docs/images/cybot_top.jpg" alt="Top view" width="30%">
  <img src="docs/images/cybot_arduino.jpg" alt="Arduino parking lights" width="30%">
</p>

## System design

```
 Laptop (Python GUI)  --TCP over WiFi-->  ESP32 bridge  --UART 115200-->  TM4C123 (C firmware)
        ^                                                                  |
        |                                                                  +-- iRobot Open Interface: wheels, bumpers, cliff sensors, songs
        +---------------- telemetry lines (pose, scans, hazards) ----------+-- Servo + IR (ADC) + PING (timer input capture)
                                                                           +-- BNO055 IMU (I2C) for accurate turns
                                                                           +-- PE5 status signal --> Arduino --> red / green lights
```

<p align="center">
  <img src="docs/images/tech_sketch.png" alt="Technical sketch" width="45%">
  <img src="docs/images/field_sketch.png" alt="Test field sketch" width="45%">
</p>

**Firmware highlights**

- Heading hold while driving straight (proportional wheel trim) so the robot does not drift
- 300 ms keepalive: if the laptop stops sending, the robot stops
- Wheel odometry for position, IMU for turns when it is present
- Avoid state machine: back up, then turn away by 45, 90 or 180 degrees based on which sensor hit
- Per-sensor floor calibration to tell floor, white tape and black tape apart

**GUI highlights**

- Live robot pose, trail and 50 cm scan range drawn to scale on the 61 cm floor tiles
- Repeat sightings of the same object are merged into one
- The hole tile is picked by voting across every floor sensor hit
- The map snaps back onto the boundary tape to cancel drift

## Repository layout

```
Cyclops/
├── firmware/              Code Composer Studio project for the TM4C123
│   ├── main.c             command loop and telemetry
│   ├── movement.c         driving, heading hold, avoid state machine
│   ├── scan.c             servo sweep, IR + PING object detection
│   ├── cliff.c            floor sensor calibration and hazard checks
│   ├── imu.c              BNO055 over I2C
│   ├── sound.c  led.c     songs and the Arduino status signal
│   └── ...                drivers: uart, adc, ping, servo, lcd, timer
├── arduino/
│   └── ParkingLights/     Arduino sketch for the red / green status lights
├── gui/
│   ├── gui_client.py      operator GUI and live map
│   ├── mock_cybot_server.py   fake robot for testing without hardware
│   └── requirements.txt
└── docs/
    ├── Cyclops_Proposal.pdf
    └── images/
```

## Getting started

### 1. Firmware

1. Install [Code Composer Studio](https://www.ti.com/tool/CCSTUDIO) and TivaWare.
2. **File > Import > Code Composer Studio > CCS Projects** and select the `firmware` folder.
3. Build, then debug and run on the CyBot.
4. At power on, set the servo angles with the LCD buttons. The LCD then shows `Cyclops ready`.

### 2. Parking lights (optional)

Open `arduino/ParkingLights/ParkingLights.ino` in the Arduino IDE and upload it.

| Connection | |
|---|---|
| CyBot PE5 | Arduino A0 |
| CyBot GND | Arduino GND |
| Arduino pin 6 | 1 kΩ, red LED |
| Arduino pin 7 | 1 kΩ, green LED |

Red blinks while the robot moves. Green stays on when it is parked.

### 3. GUI

Connect the laptop to the CyBot WiFi, then:

```bash
cd gui
pip install -r requirements.txt
python gui_client.py
```

No robot? Run the mock server in one terminal and the GUI in another:

```bash
python mock_cybot_server.py
python gui_client.py --host 127.0.0.1 --port 2880
```

## Controls

| Key / button | Action |
|---|---|
| `W` `A` `S` `D` or arrows | Drive while held |
| `Space` / `X` | Stop |
| `G` / start | Start a run (plays the start tune) |
| `P` / park | Park and lock driving until start |
| `M` / scan | 180 degree scan |
| `I` `J` `K` `L` | Nudge the drawn field to line up with the real tape |
| `R` / reset_pos | Reset the robot to the start spot |
| `C` / clear_map | Clear the map |
| Mouse wheel | Zoom |

## Protocol

The GUI sends single characters: `w a s d` to drive, space when a key is released, `x` stop, `m` scan, `g` start, `p` park, `r` reset and `?` hello.

The robot replies with one line per message:

| Line | Meaning |
|---|---|
| `P x y heading state bumpL bumpR f1 f2 f3 f4` | Pose and sensor state |
| `SB x y heading` / `S angle ir` / `SE done` | Scan start, one IR reading, scan end |
| `O id start end mid ping width ir` | One detected object |
| `H kind mask x y heading` | Hazard: `HOLE`, `EDGE` or `BUMP` |
| `I text` | Status, such as `READY`, `PARKED` or `BOUNDARY STOP` |

## Team Cyclops

<!-- To add a team photo, put it at docs/images/team.jpg and remove the arrows around the next line -->
<!-- <p align="center"><img src="docs/images/team.jpg" alt="Team Cyclops" width="70%"></p> -->

| Member | Focus |
|---|---|
| Adarsh Balaji | IR and PING scanning, BNO055 IMU, Arduino lights |
| Vishnuteja Ambati | Python GUI and live map, WiFi link, driving and parking |
| Yug Patel | ADC and IR calibration, PWM servo control |
| Rohit Myakala | Object detection, parking bays, servo calibration |
| Ananya Joshi | Cliff sensors, hole and boundary handling, sounds |

## Acknowledgments

Built for **CprE 288: Embedded Systems I** at Iowa State University. The low-level drivers `lcd.c`, `open_interface.c`, `Timer.c`, `button.c` and the startup file were provided by the course staff and keep their original author notes.

## License

Copyright © 2026 Team Cyclops. All rights reserved. This code is shared to view only. Please do not copy or reuse it without permission.
