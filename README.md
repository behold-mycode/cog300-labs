# COGS 300 robot car

## Upload the firmware

Open [Robot/Robot.ino](Robot/Robot.ino) in Arduino IDE. Install **Arduino UNO R4 Boards**, select **Arduino UNO R4 WiFi** and its USB port, then upload.

To enable the phone GUI, first copy [Robot/WirelessSecrets.example.h](Robot/WirelessSecrets.example.h) to `Robot/WirelessSecrets.h`. Set the network name and password to the values below, then upload. Git ignores this local file.

## Control the car

- **Phone over Wi-Fi** — Join `COGS-Robot` with password `cogs300car` and open `http://192.168.4.1`. Use **Take Wi-Fi control** to tune the car, **Start tournament** to run the course, or **STOP** to end a run. Autonomous driving continues if the phone disconnects.
- **Mac over USB** — Close Arduino Serial Monitor and double-click `Launch Robot Controller.command`. The first launch downloads its dependencies. Keep Terminal open, select the robot’s USB port, and click **Connect**. Drive with WASD or the arrow keys. Release the keys to stop manual driving, or press Space or Escape to stop any mode.

## Modify the car

The [Robot folder](Robot/) contains the firmware. Start with [HardwareProfile.h](Robot/HardwareProfile.h) for the hardware configuration. Edit [WirelessPage.h](Robot/WirelessPage.h) to change the phone GUI, run `python3 build_wifi_page.py` from the repository root, and upload the sketch again.

The [controller folder](controller/) contains the USB GUI and serial connection code. Run `python3 controller/controller.py --demo` to try GUI changes without connecting the car.

Use **Start tournament from line** for the full course. **Start tournament from wall** starts alongside the left wall and continues through the exit stripe into arena search. **Test wall following** runs the wall stage alone.

## Tournament wall recovery

**Test wall following** uses the fixed left sonar to track a 10 cm gap by default. In Driving controls, release the **Wall distance** slider to apply a target from 8 to 20 cm. The board saves the value across restarts. With a clear front and a measured wall, gentle corrections keep the outside wheel at the selected wall pace and trim the inside wheel. Below 8 cm the car tightens its right turn. At 3 cm the right wheel stops. If the powered left wheel stalls during a right correction, or near-contact readings persist, the car spins right with the wheels powered in opposite directions. A left opening must be visible while the front is clear for it to justify a left turn when the front closes. A left turn backs out if the outside wheel stalls or if front clearance fails to improve by 3 cm in 600 ms. Each spin wheel drops to PWM 120 after its first 5 mm of reported travel. If either wheel fails to move within 450 ms, or clearance has not returned after 750 ms, both wheels reverse until either wheel travels 65 mm or 900 ms elapse. The car then retries the spin. The phone displays `WALL_RECOVERY_SPIN_RIGHT` or `WALL_RECOVERY_REVERSE` during these maneuvers.

The powered-wheel starting floors are 79 mm/s and PWM 61, subject to the configured power limit. Physical breakaway torque and clearance on the course still need testing.

The stationary survey begins 20 cm of average encoder travel after the IR array first touches the confirmed exit stripe. Both wheels receive the configured maximum PWM on the stripe and again when the drive axle reaches it. Between those crossings the car steers left toward 20° while rolling. The sonar is pre-positioned at the right limit for the stationary survey. **Test tournament arena** uses the same entry.

Each arena pass starts with one stationary sweep. If fewer than three outlined objects are visible and a near surface continues to a servo limit, the car tries a 30° chassis turn toward that edge and measures the overlapping sector once. Each side gets at most one attempt. The car steers toward the selected object while driving forward or proceeds straight when the sweep shows no candidate. A centred echo within 12 cm consistent with the selected object allows the approach to continue. An unexpected close echo commands avoidance. Tape triggers a retreat and an inward turn before the next pass. The trial right servo endpoint is 900 µs, with centre at 1500 µs and left at 2000 µs. Check the physical sweep on the mounted bracket.

The phone radar retains the stationary sector containing the selected object while the car drives. The group count includes confirmed objects from the whole survey. Orange marks the selected group and a square marks its centre. The readout reports the selected bearing, commanded drive heading and encoder-estimated heading change since the scan. **Scan in place** applies the same selection with the wheels idle.

Arena target selection accepts groups whose middle return is at most 1.5 m away. Valid echoes out to 4 m remain visible and help identify where nearer surfaces end.
