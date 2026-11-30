# Smart Car – Embedded Projects 1 Final Demo

An Arduino Mega 2560 robot car that can be driven with a joystick or from a webpage served by an ESP8266.

## Features

- **Joystick mode**: speed and direction follow how far the stick is pushed.
- **ESP mode**: webpage control over WiFi.
  - Drive 10 cm or 50 cm forwards/backwards (encoder feedback, straight-line correction)
  - Relative turn slider (-360…360°, compass based)
  - North / East / South / West buttons
  - Speed text box (30–100 %), validated on the page, the ESP and the Mega
- **Mode switch** with the joystick button.
- **Compass calibration**: the car faces true North at start-up. The first reading sets an offset so North = 0°, East = 90°, South = 180°, West = 270°.
- **LCD (20×4)**: mode, heading + direction (N, NE, …), pulse counts and distance for both wheels, joystick X/Y (joystick mode) or the latest command (ESP mode).
- **Error handling (stuck turn)**: if the car does not rotate during a turn, it tries harder, then tries the other way round, then gives up. Shown on the LCD; all related lines are marked `// ERROR handling`.

## Folders

| Folder | Board | What it is |
|---|---|---|
| `Final_Car_Mega/` | Arduino Mega 2560 | Main car program |
| `ESP_Final_OneFile/` | ESP8266 | Web server, webpage inside the sketch (one normal upload) |
| `ESP_Final/` | ESP8266 | Same web server, webpage in `data/` (needs a SPIFFS data upload) |

## Hardware / pins

| Part | Pins |
|---|---|
| Motors | DIR 7 (right) / 8 (left), PWM 9 (right) / 10 (left) |
| Encoders | 2 (left), 3 (right) |
| Joystick | X = A8, Y = A9, button = 19 |
| LCD | 37, 36, 35, 34, 33, 32 |
| Compass CMPS14 | I2C 0x60, SDA 20 / SCL 21 |
| ESP8266 | ESP TX → Mega RX0, 115200 baud |

## Setup

1. **WiFi details**: in the ESP folder you use, copy `secrets.example.h` to `secrets.h` and fill in the WiFi name and password. `secrets.h` is in `.gitignore`, so it is never uploaded.
2. **Mega**: open `Final_Car_Mega/Final_Car_Mega.ino`, board *Arduino Mega or Mega 2560*, upload. Unplug the ESP TX → Mega RX0 wire while uploading.
3. **ESP**: open `ESP_Final_OneFile/ESP_Final_OneFile.ino`, board *Generic ESP8266 Module*, upload.
4. Place the car facing **North**, then power it on. Do not touch it during the 3 s calibration.
5. Press the joystick button to switch to ESP mode. The ESP's IP address is shown on the LCD. Open `http://<IP>` in a browser on the same network.

## UART commands (ESP → Mega)

| Command | Range | Meaning |
|---|---|---|
| `Move:<cm>` | -50…50 | Drive, negative = backwards |
| `Turn:<deg>` | -360…360 | Relative turn, positive = clockwise |
| `Find:<dir>` | North/East/South/West | Turn to face that direction |
| `Speed:<%>` | 30…100 | Driving speed |
| `IP:<address>` | – | ESP's IP, shown on the LCD |

The same commands can be typed into the Serial Monitor (115200 baud, Newline).
