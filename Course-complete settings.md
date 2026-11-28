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

Place the car inside the arena, take Wi-Fi control, and press **Start object search**. Keep the phone page visible. **Scan in place** operates the servo with the wheels stopped.

The servo commands −90° to +90° in 2° steps. Each plotted dot is a single echo measured at the commanded angle. The plot origin is the sonar and the table gives the ranges in millimetres. Mechanical travel depends on the mounted servo calibration.

The car locks the widest foreground contour on the first usable sweep. A contour needs visible range boundaries on both sides or a nearer centre between two farther shoulders. Returns clipped by the sweep limit remain visible as dots but cannot win the target lock. It steers toward that bearing using encoder feedback, including during short alignment turns, and drives beyond 12 cm on the same lock. Forward sonar updates check the approach. Three consecutive conflicting echoes or 1.6 seconds without a matching range before the near-contact zone trigger a fresh sweep. A missing target prompts another look. Movement uses 245–255 PWM with coasting to control speed, subject to the configured motor power limit. When tape is detected the car backs off and turns inward. Changed returns and stalled wheels lead to another sweep. Near contact, the car uses the most recent close echo and encoder travel. It cuts power and resumes scanning after a touch attempt. Physical contact is scored by observation. STOP or control-session loss ends the run.
