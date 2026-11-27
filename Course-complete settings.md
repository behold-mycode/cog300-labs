# Course-completing line follower

The car completed the physical course on November 26 with the November 18 direct follower (9569b34) and the LOW-tape startup fix. The exact pre-preset firmware image is saved alongside this file as `Course-complete original UNO R4 WiFi.bin`. It contains the robot's Wi-Fi credentials and is kept local. The tagged source uses the ignored local WirelessSecrets.h at build time.

## Settings captured from the stopped car

| Setting | Course run |
|---|---:|
| Straight speed | 142 mm/s |
| Recovery speed | 132 mm/s |
| Outside correction speed | 95 mm/s |
| Inside correction speed | 79 mm/s |
| Reference PWM / minimum PWM | 98 / 0 |
| Motor reference speed | 200 mm/s |
| Feed-forward offset | 18.82 PWM |
| Proportional / integral gain | 0.2353 / 0.5647 |
| Launch PWM | 61 |
| Tape polarity | LOW |
| Motor settings (power, minimum, invert A, invert B) | 255, 255, 1, 0 |
| Follow and wall distances | 20 cm, 10 cm |

The wheel controller uses PI feedback. Its full-precision float values were checked in board RAM. The installed hardware geometry and encoder configuration are in Robot/HardwareProfile.h and Robot/AutoSetup.cpp. Encoder distance uses a 65 mm wheel and 40 edges per revolution, with 130 mm wheel spacing. No new wheel or sensor calibration was performed.

After flashing the exact original image, its runtime speed and reference PWM must be reapplied while stopped: `LINESPEED 142 132 95 79` and `LINECFG 98 0`. The subsequent preset firmware applies these values automatically at boot.

Original firmware SHA-256: `4147261c93c9be2e1909b8d40fce9b95ee9eb372959b1ba32e8924cd49e6cb92`

## Wi-Fi presets

After taking Wi-Fi control, use the controls below Start to select **Course · 142 mm/s** or **Faster · 170 mm/s**. Applying either preset stops the car and restores the motor tuning above. Start line following separately. The faster trial targets 170 mm/s on straights, 114/95 mm/s on the outside/inside wheels in a bend, and 158 mm/s in recovery. The custom driving-speed slider also scales these targets together. A power cycle restores Course.

## Maze exit test

Place the car on bare floor facing the starting stripe, with the HC-SR04 pointing forward on the D1 servo. Connect to COGS-Robot, take Wi-Fi control, then select **Start maze exit test**. Keep the control page visible. Stop and loss of the control heartbeat cancel the run.

Use a clear entry lane. The test drives straight using the encoders and floor sensors, crosses the stripe, and clears it before scanning. A measured close obstacle stops entry. Missing sonar echoes allow entry to continue, so keep the lane clear through the first scan position. A full sweep with only invalid readings stops with OBJECT_NO_VALID_SONAR. The wheels stop for the first scan after the IR sensors measure 2.5 cm of floor past the stripe. The Object radar panel plots the sweep and target lock. **Scan in place** checks the servo and sonar with the drive motors stopped. The optional clear-radius field is a measured obstacle-free radius around that axle position, in centimetres. A zero leaves that space unknown. If the sensors cannot establish space for a turn or detour, the car can stop.

The scanner sweeps 60° left and right, estimates the physical width of fully visible foreground contours, and checks the widest candidate with a finer scan. The approach uses a 20 cm front standoff, checks the swept chassis clearance, and attempts a detour when it can verify a route. Perimeter tape interrupts pursuit. A hidden object or a different object with the same apparent width cannot be reliably distinguished by this sonar.
