# Keyboard drive page

A web page for driving the car with a keyboard, without a gamepad. It also shows the steering encoder live and controls the lights. It was written to bench test the firmware, and it runs on the car's Jetson.

The car moves only while a key is held on the page. Keep the wheels off the ground the first time, and be ready to cut the battery.

## Keys

| Key | Action |
| --- | --- |
| W or Up | Forward, 0.15 m/s |
| S or Down | Reverse |
| A, D or Left, Right | Steer 20 degrees, only while driving |
| Shift | 0.30 m/s instead of 0.15 |
| H | Headlights |
| Q, E | Left or right blinker; turns off after the turn |
| Z | Hazard lights |

Brake lights are on while stopped, and the reversing lights follow S.

## When the car stops by itself

- All keys are released, the page loses focus, or the page is silent for 0.4 s. The firmware also stops 200 ms after the last command.
- The board has sent no data for 0.5 s.
- The steering reads more than 45 degrees, which the car cannot do.
- The steering stays more than 10 degrees off the command for 2 s while driving. Release all keys to clear this.

Only one page can drive at a time. A file named `view_only` next to the script switches driving off and keeps the live view.

## Files

| File | Purpose |
| --- | --- |
| `keyboard_drive.py` | ROS node and web server, port 8099 |
| `keyboard_drive.sh` | Runs the page and the micro-ROS agent, and reopens the serial port when data stops for 25 s |
| `cda1tenth-keyboard.service` | Starts it at boot |
| `record.py` | Logs commands and measurements: `record.py SECONDS FILE.csv` |

## Requirements

- Firmware from this repository. The lights need a version that subscribes to `/car/light_command`.
- ROS 2 Humble with the micro-ROS agent. The script expects Vulcanexus in `/opt/vulcanexus/humble`.
- `car_state_msg` and `car_config_msg` built in `~/cda_ws`.
- `~/controller_logs/fastdds_udp_only.xml`, the Fast DDS profile used on the car.
- Something that publishes `/car/config`. The encoder display needs its `encoder_offset`.

Change these paths, and the user name in the service file, if your car differs.

## Install

```bash
cp -r keyboard-drive ~/keyboard_drive
touch ~/controller_logs/firmware_flash_in_progress   # keeps the Logitech service off the serial port
sudo cp ~/keyboard_drive/cda1tenth-keyboard.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable cda1tenth-keyboard
sudo reboot
```

The first start creates a random `token`. Open `http://<car address>:8099/<token>/`, with the token from:

```bash
cat ~/keyboard_drive/token
```

The page uses plain HTTP and the token is its only protection. Anyone on the network who has the link can drive the car, so use a network you trust.

To go back to the Logitech controller:

```bash
sudo systemctl disable --now cda1tenth-keyboard
rm ~/controller_logs/firmware_flash_in_progress
```

## Directions

The page sends a negative `linear.x` for forward, as the car's other software does. If W drives backward, check that the right drive motor is on Motor 0 (CS39) and the left one on Motor 1 (CS40), each with its encoder plug. The firmware reports steering with the opposite sign to the command: the encoder reads negative to the left.

To set straight ahead, point the wheels straight and read the encoder angle on the page. Use it as `encoder_offset`.
