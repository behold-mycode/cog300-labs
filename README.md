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

## Tournament wall recovery

**Test wall following** uses the fixed left sonar to track a 15 cm gap. Below 8 cm the car tightens its right turn. At 3 cm the right wheel stops. If the powered left wheel stalls during a right correction, or near-contact readings persist, the car spins right with the wheels powered in opposite directions. If clearance has not returned after 750 ms, both wheels reverse until either wheel travels 65 mm or 900 ms elapse. The car then retries the spin. The phone displays `WALL_RECOVERY_SPIN_RIGHT` or `WALL_RECOVERY_REVERSE` during these maneuvers.

The powered-wheel starting floors are 79 mm/s and PWM 61, subject to the configured power limit. Physical breakaway torque and clearance on the course still need testing.

In a tournament run the car drives forward 60 cm from the trailing edge of the exit stripe before its first arena scan. **Test tournament arena** measures the same entry distance from its starting position. The firmware uses average forward wheel travel from the encoders.
