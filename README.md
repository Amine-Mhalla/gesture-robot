# ENISO Gesture Robot

You control an ESP32 car with hand gestures in front of the PC camera (MediaPipe).
There are 3 modes. You can also draw a route, upload a drawing of one, or draw it in the air.

```
gesture-robot/
├── firmware/robot_esp32/robot_esp32.ino   <- upload to the ESP32 (replaces your old code)
├── pc/
│   ├── main.py          <- the app: camera + gestures + 3 modes
│   ├── gestures.py      <- recognizes PALM, FIST, OK, POINT, THUMB, 1/2/3 fingers
│   ├── draw_app.py      <- mode 3 drawing board + air drawing
│   ├── path_planner.py  <- drawing -> straight segments, turns, X pauses
│   ├── robot_link.py    <- Bluetooth link to the robot + a simulator
│   ├── calibrate.py     <- makes 1 m on the drawing = 1 m on the floor
│   ├── config.json      <- all settings (COM port, speeds, pause time...)
│   └── routes/          <- saved routes and drawings
├── setup.bat            <- install once
├── run_sim.bat          <- run WITHOUT the robot (simulated car on screen)
├── run_robot.bat        <- run with the real robot
├── calibrate.bat        <- calibrate distance / turning / straightness
└── list_ports.bat       <- shows the Bluetooth COM ports
```

---

## 1. The robot (ESP32)

### What changed compared to your code
| Your code | New code |
|---|---|
| `EN2 = 26` **and** `RPWM2 = 26`: the same pin twice | EN pins are not used (same as before). If your BTS7960 `R_EN/L_EN` go to the ESP32 and not to 5V, set `USE_EN_PINS 1` and use pins 25 and 33 |
| `vitesse` started at 0, so the car didn't move until a speed digit arrived | starts at 200 |
| commands were single letters only | the letters still work (your phone app still works), and there are new `#...` commands for routes |
| no way to drive an exact shape | the robot stores a route, drives it, pauses at X marks, and records where it went so it can **drive back the same way** |
| straight lines drift | **heading hold** with a gyro, plus **absolute headings**, so errors don't add up |

### Recommended: add an MPU6050 gyro (about 3 €). It keeps straight lines straight.
Without encoders or a gyro, the robot can't tell that it's drifting. The firmware works without one
(it uses timing plus left/right trim from `calibrate.py`), but with an MPU6050 it measures its
heading 500+ times per second and corrects itself:

```
MPU6050   ESP32
VCC  ->   3.3V
GND  ->   GND
SDA  ->   GPIO 21
SCL  ->   GPIO 22
```
Mount it flat on the car. It is detected automatically at boot. **Keep the robot still for 2 s
after power-on** while it measures the gyro offset.

How it stays on course:
1. **On the PC:** a wobbly hand-drawn "straight" line is simplified into ONE segment, so it's ONE drive command, not 20 zig-zags.
2. **While driving:** the gyro holds the heading and speeds up or slows down a wheel when it drifts.
3. **Turns:** every turn is "face X degrees" (absolute, relative to the start), not "turn 90".
   An over-turn of 5° on the first corner is fixed on the next one, so errors never add up.
4. **Speed ramps:** soft start and soft stop mean less wheel slip, so distances are more exact.

### Upload
1. Open `firmware/robot_esp32/robot_esp32.ino` in the Arduino IDE.
2. Board: **ESP32 Dev Module** (it compiles on esp32 core 3.3.x, which you already have installed).
3. Upload. If the upload fails at "Connecting...", unplug the wire on **GPIO 12** while uploading.
   GPIO 12 is a boot strapping pin, and a motor driver can pull it HIGH.
4. In Serial Monitor (115200) you should see `MPU6050 ok` or `No MPU6050 found -> timing mode`.
   You can also type commands there, like `#ADD D 50`, `#RUN`, `#HOME`.

### If directions are wrong
- The car turns right when it should turn left: set `TURN_SIGN = -1`.
- The gyro makes it spin forever or turn the wrong way: set `GYRO_SIGN = -1.0`.

---

## 2. The PC

### Install (once)
You need **Python 3.12** (already installed on this PC). MediaPipe's hand tracking doesn't work on 3.13/3.14.
Double-click **`setup.bat`**. Or run:

```powershell
cd pc
py -3.12 -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

> Keep this folder in a **short path** (like `C:\robot\gesture-robot` or Desktop).
> MediaPipe fails with "file name too long" if the path is very long.

### Try it without the robot
Double-click **`run_sim.bat`**. A simulated car appears bottom-left (the green + is home).
Everything works the same way: modes, routes, pauses, fist = go home.

### Connect the real robot
1. Power the robot. In Windows: **Settings → Bluetooth → Add device → "eniso team"** (PIN 1234 or 0000 if asked).
2. Run **`list_ports.bat`**. Bluetooth creates 2 COM ports. Use the **outgoing** one
   (try the lower number first).
3. Put it in `pc/config.json` → `"serial_port": "COM5"`, or run `run_robot.bat --port COM7`.
4. Run **`calibrate.bat`** once (tape measure, about 3 m of floor). It saves the results into `config.json`.
5. Run **`run_robot.bat`**.

Keys in the app: `1 2 3` mode, `0` menu, `SPACE` emergency stop, `H` go home, `+/-` manual speed,
`U` undo, `C` clear, `Q`/`ESC` quit.

---

## 3. The 3 modes and the gestures

The camera image is mirrored, so "point right" means YOUR right.
**Choose a mode:** hold up 1, 2 or 3 fingers (index, then +middle, then +ring) for **1.5 s**.
A green bar fills up while you hold.

### MODE 1 (1 finger): free driving, moves instantly
| Gesture | Robot |
|---|---|
| ✋ open palm | forward |
| 👉 point right / 👈 point left (index only, sideways) | turns on the spot |
| 👎 thumb down | backward |
| ✊ fist, or no hand | stop |

If the PC freezes or loses the hand, the robot stops by itself after 0.7 s (watchdog).

### MODE 2 (2 fingers): gesture route, then OK to go
You "program" the route with your hand, then the robot drives it on its own.
| Gesture | Recorded as |
|---|---|
| ✋ palm held for **N seconds** | forward for N seconds (the counter shows live: `[FWD 2.3s...]`) |
| 👉 point right | turn right 90° (setting: `turn_angle_deg`) |
| 👈 point left | turn left 90° |
| 👎 thumb down held N s | backward N seconds |
| 👌 **OK sign held 1 s** | **GO**: the robot drives the whole route |
| ✊ fist held 1.5 s (not driving) | clear the route |
| 👍 thumb up held 1 s | **replay** the last saved route (record once, repeat forever, like a delivery path) |

Example: palm 3 s → point right → palm 2 s → OK.
The robot drives forward 3 s, turns right, drives forward 2 s.
The robot drives forward exactly as many seconds as you held the palm.
Every route is saved in `pc/routes/`.

### MODE 3 (3 fingers): drawing board
A window opens. Make the route in one of 3 ways:
- **Mouse:** just draw. The grey line is what you drew. The **blue arrow** is what the robot will drive (straightened).
- **Air draw (camera):** draw with your index finger in the air. Open palm = lift the pen.
  👌 OK held 1 s = done. ✊ fist = cancel.
- **Upload scheme:** a photo or scan of a path drawn on paper (dark line on white paper), or a saved `.json`.
  The scheme is shown faded in the background, and the line is traced automatically.

**X marks = 30 s pause:**
- On the board: draw **two short crossing lines** on the path (an X), or pick the *X pause* tool and click.
- On an uploaded paper scheme: draw the X **next to** the line, not touching it.
  It snaps to the closest point of the path.
- The pause length is `pause_seconds` in `config.json`.

Board settings:
- **Floor width:** how many cm the board is wide. The grid is always 50 cm.
- **Straightening:** higher makes shaky lines straighter.
- **"Robot already faces the first line":** put the robot pointing along the first line.
  If you untick it, point the robot to the top of the board.

Press **GO**. The step list on the right shows exactly what will be sent
(`forward 150 cm`, `face -90 deg`, `PAUSE 30 s`...).

### ✊ FIST = force stop + go back (modes 2 and 3)
While the robot drives a route (or waits at an X), show a fist:
1. It stops immediately.
2. It **drives back along the exact path it came from**, including the part of the segment it was on.
   This path is known to be free of obstacles.
3. At home it turns to face the direction it started in.

Keyboard: `SPACE` = stop only, `H` = go home.

---

## 4. Tuning (`pc/config.json`)
| Key | Meaning |
|---|---|
| `serial_port` | Bluetooth COM port |
| `camera_index` | 0 = built-in camera, 1 = USB camera |
| `cm_per_sec`, `deg_per_sec`, `trim_left`, `trim_right` | set by `calibrate.py` |
| `route_speed_pwm` | speed for routes (slower = more exact) |
| `turn_angle_deg` | how much a "point" turns in mode 2 |
| `pause_seconds` | pause at every X |
| `floor_width_cm` | default size of the drawing board |
| `straightness_px`, `min_turn_deg` | how aggressively drawings are straightened |
| `mode_hold_seconds`, `ok_hold_seconds`, `fist_hold_seconds` | how long to hold gestures |

## 5. Troubleshooting
- **"DLL load failed ... file name too long"**: move the folder to a shorter path and run `setup.bat` again.
- **Camera not found**: `run_robot.bat --camera 1`.
- **"cannot open COM5"**: wrong port, or the robot is off. Try the other Bluetooth COM port.
- **Gestures flicker**: use good light, keep your hand 40–80 cm from the camera, palm facing the camera.
- **3 fingers isn't detected**: use index + middle + ring (not thumb + index + middle).
- **Distances are wrong**: run `calibrate.bat` again on the floor you will demo on. Carpet and tiles behave differently.

## 6. Extra ideas to make it even more special
- **Obstacle stop:** an HC-SR04 ultrasonic sensor on the front pauses the route if something is under 20 cm away.
- **Voice + gesture:** say "go" instead of the OK sign (Python `speech_recognition`).
- **Live map on the PC:** the robot already reports `STEP i`. Show the blue path turning green as it drives.
- **Wheel encoders:** with them, distance becomes measured instead of timed, which is the next big jump in accuracy after the gyro.
