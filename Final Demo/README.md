# Final Demo – SEED LAB

**Colorado School of Mines**

### Team Members

* Josiah Husmann
* Bradley Landrum
* Cailey Cashion
* Stefan Marshall

## Programs

### `finalDemo.py`

Main Pi program for Demo 2. This program:

* Detects ArUco marker using a camera
* Uses solvePnP to get translational vectors between screen center and center of ArUco
* Gets distance from ArUco Marker
* Gets the x-angle and displays it to the LCD screen
* LCD uses threading and time to display the angle every second
* uses masking to find which arrow is next to the ArUco marker
* Sends the angle, distance, and the arrow direction to arduino via I2C

### `FinalDemo.ino`

Arduino movement-control program. This program:

* Rotates to search for a marker
* Starts approaching as soon as a valid marker observation is available
* Uses the marker angle to adjust left and right wheel speeds during approach
* Uses wheel encoders and separate speed controllers for motor feedback
* Cuts motor power at the stopping threshold and waits for the wheels to settle
* Confirms arrival and the requested direction using repeated observations
* Uses encoder position feedback to execute the calibrated left or right turn
* Returns to searching after each turn and finishes at the no-arrow destination

The five states are:

| State | Purpose |
|---|---|
| `SEARCHING` | Rotate until a valid target is available |
| `ALIGNING` | Stop and recover after losing the marker during approach |
| `APPROACHING` | Drive while steering, then stop and confirm arrival |
| `FINAL_TURN` | Execute the requested turn, then start another search |
| `DONE` | Disable motors until reset |

`ALIGNING` is a recovery state. The robot normally moves directly from searching to approaching and steers while driving.

### `VisionI2C.h`

Arduino communication code. It copies incoming packets into a mailbox, validates their contents in the main loop, converts camera measurements to robot coordinates, and provides an optional status reply. Keep this header alongside `FinalDemo.ino`.

## Controls Wiring

| Connection | Arduino Uno pin |
|---|---|
| Motor-driver enable | D4 |
| Left encoder A / B | D2 / D5 |
| Right encoder A / B | D3 / D6 |
| Left motor direction / PWM | D7 / D9 |
| Right motor direction / PWM | D8 / D10 |
| I²C SDA / SCL | A4 / A5 |

Use the working Pi-to-Arduino electrical interface from the miniproject, including the appropriate logic-level interface and common ground. Supply motor power through the motor driver.

## I²C Communication

The Pi is the I²C controller. The Arduino uses address **8**.

| Measurement | Format and meaning |
|---|---|
| Distance | Little-endian float32, camera-to-marker meters |
| Angle | Little-endian float32, degrees; controls expects negative for a marker on the robot's right |
| Direction | Numeric `0` for left, `1` for right, `2` for the no-arrow destination |

## Current Controls Settings

These values describe the current `FinalDemo.ino` in this folder.

| Setting | Value |
|---|---|
| Startup delay | 0 ms; search starts immediately after setup |
| Approach speed command | 0.4 m/s |
| Search rotation command | −0.68 rad/s, counterclockwise on the tested robot |
| Stopping threshold | 1.3 ft |
| Maximum accepted arrival distance | 1.5 ft |
| Next-marker minimum acquisition distance | About 2 ft |
| Final-turn wheel-speed limit | 3.0 rad/s |
| Search/approach wheel-speed limit | 6.0 rad/s |
| Left / right calibrated turn targets | 100° / 100° |
| Control update interval | Nominally 10 ms |
| Timeout | 58 seconds per marker segment, including its turn |

Search and approach use proportional wheel-speed control. Final turns add an outer wheel-position controller with `KP_POS = 5.0`. Integral control is disabled with `KI_POS = 0.0`. Speed gains are `1.978` for the left wheel and `2.2722` for the right wheel.

Wheel calculations use 1600 counts per revolution, a 0.06985 m radius, and a 0.3362 m effective turn wheelbase. Motor-voltage calculations assume a 7.8 V battery and limit commands to 7.0 V.

## Setup and Running

1. Place `FinalDemo.ino` and `VisionI2C.h` in an Arduino sketch folder named `FinalDemo` and open the sketch in Arduino IDE.
2. Select Arduino Uno and the correct port, then upload. The Arduino code uses the built-in `Wire` library and manual encoder interrupts.
3. For stationary communication checks, set `COMMUNICATION_TEST_ONLY = true` and inspect readings in Serial Monitor at **115200 baud**.
4. For route operation, set `COMMUNICATION_TEST_ONLY = false` and `TRIAL_TYPE = 2`, then upload again. Trial type `1` finishes after the first arrival.
5. Prepare the Pi vision program and robot power, then reset the Arduino to begin. The current startup delay is zero.

## Tuning and Limitations

* Adjust `APPROACH_SPEED_M_S` for forward speed, `SEARCH_YAW_RAD_S` for search speed/direction, and `TURN_SPEED_RAD_S` for the final-turn speed limit.
* Adjust `STOP_DISTANCE_M` to change where motor power cuts off. Keep it at or below `ARRIVAL_LIMIT_M`.
* Calibrate `LEFT_TURN_TARGET_DEG` and `RIGHT_TURN_TARGET_DEG` separately using measured floor angles. The 100° targets are calibration commands intended to produce the required physical turns.
* Set the camera mounting offsets from measured geometry. All three offset constants currently equal zero. The conversion assumes a level, forward-facing camera.
* Check stopping distance after speed changes. The robot coasts after motor power is cut, so the threshold does not guarantee an exact physical gap.
* The 10 m measurement-validation limit does not specify the camera's reliable detection range.

Record measured route times, stopping gaps, and physical turn angles separately from the code settings above.


