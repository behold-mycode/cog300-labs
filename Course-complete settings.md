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

## Object search

Place the car inside the arena with 30 cm clear around its axle, connect to COGS-Robot, take Wi-Fi control and press **Start object search**. The wheels stay stopped for the initial servo scan. **Starting clearance** can be adjusted to the actual obstacle-free radius or set to zero for unknown. Keep the page visible. **Scan in place** runs the scanner alone. Stop and loss of the control heartbeat cancel either mode.

The servo sweeps 60° left and right in 2° steps at six chassis headings 60° apart. The car compares apparent object widths across those overlapping views and turns to confirm the widest candidate before approaching. Each pivot starts at 245/255 PWM on each wheel. A wheel that stays still for 200 ms gets 255/255. Its first encoder edge hands power back to the speed controller. A pivot that fails reports the phase, stalled wheel and last applied left and right PWM. At about 20 cm, the car checks the forward target and the sides of the approach again, then rolls slowly into the target. Near the surface it uses encoder travel to finish the approach and cuts motor power. OBJECT_TOUCH_ATTEMPTED reports the end of that movement. Physical contact is scored by observation because the car has no bumper switch. Perimeter tape interrupts pursuit. A hidden object or a different object with the same apparent width cannot be reliably distinguished by this sonar.
