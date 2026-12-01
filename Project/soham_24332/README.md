# Smart Robotic Finger

Angle control of a tendon-driven soft finger using an ESP32-C3, an MPU6050 and a hobby servo.
A small neural network runs on the ESP32 and gives the first servo move, then a feedback trim
corrects the remaining error using the angle measured by the MPU6050.

**Student Name:** Soham Saha\
**Roll No.:** 24332\
**Course:** ECS323 (Control Systems), Group 8\
**Group:** Anshuman Anand Jha, Soham Saha, Mahab Mahfooz, Kimmi Rishi, Vishwajna

The full write-up is in `report.pdf`.

## Setup

The finger is a PDMS cuboid (1 cm x 1 cm cross-section) with a V-cut in the middle. The servo
pulls a tendon and bends the finger about the V-cut. The MPU6050 sits on the moving part and
gives the bend angle directly, so we don't need to map ADC values to angle like we had to with
the flex sensor. We kept only 1 degree of freedom.

| Part | Pin / setting |
|---|---|
| ESP32-C3 (Seeed XIAO) | USB, COM17 on our PC |
| MPU6050 | I2C address 0x69, SDA GPIO6, SCL GPIO7 |
| Servo signal | GPIO10 |
| MPU6050 settings | 100 Hz, DLPF ~44 Hz, +-2 g, +-250 deg/s |

Useful range is about 3 to 33 deg. Below roughly 48 deg of servo the tendon is slack (dead zone),
and above about 162 deg the finger saturates.

## How the controller works

1. **Feed-forward (NN).** Inputs are the target angle, the current angle and the last servo
   command (scaled to about 0..1). Two hidden layers of 8 tanh neurons, 113 parameters. The
   weights are in `firmware/ctrl/nn_model.h` and the forward pass runs on the ESP32. Alone it
   lands about 1.2 to 1.3 deg rms from the target, which is fine because its job is only to get
   close fast. The current angle and last command are there because of hysteresis.
2. **Feedback trim.** After the move the controller waits until the gyro is quiet, averages
   0.25 s of angle and corrects:

   `u(k+1) = u(k) + s(k) * e(k) / K(k)`

   where `K(k)` is the gain measured from the last two moves (clamped to 0.10..0.45 and
   averaged with the previous value), the step is limited to +-8 deg, and the step factor `s`
   (starts at 0.9) shrinks by 0.6 on overshoot and grows by 1.3 when the finger is stuck.
   It stops when `|e| <= 0.06 + 0.012*k` deg or after 12 moves. The tolerance grows because the
   finger moves in small stick-slip jumps and an exact 0.06 deg is not always reachable.

Targets below 3 deg are in the dead zone, so the servo just goes to 20 deg and there is no trim.

We used "move, wait, measure, correct" instead of a continuous loop because the system has
about 0.1 s of delay and the accelerometer reading is wrong for a short time right after each
move. A continuous controller kept reacting to these readings and started swinging.

## Results

Measured on the hardware with `src/evaluate.py` (data in `logs/eval/`, plot `results/eval.png`).
Errors are relative to the MPU6050 angle, not an absolute reference.

| Test | n | RMS error | Max error | Within 0.1 deg | Mean time |
|---|---|---|---|---|---|
| Random targets 3 to 32 deg | 29 | 0.099 deg | 0.38 deg | 79 % | 2.9 s |
| Repeatability (8, 15, 22, 28 deg, from above and below) | 24 | 0.071 deg | 0.155 deg | 83 % | 3.1 s |

- One extra random target (2.86 deg) was below 3 deg, so it got no trim and ended 1.0 deg off.
  With it included, n = 30 and the RMS is 0.208 deg.
- Average 4.2 correction moves per target. One target used all 12.
- Largest difference between coming from above and from below: 0.21 deg at 15 deg (hysteresis).

![eval](results/eval.png)

`results/servo_vs_mpu.png` is the first calibration sweep and `results/tf_nn.png` shows the
static map (with hysteresis) and the NN fit.

## Folder layout

```
soham_24332/
├── report.pdf
├── requirements.txt          # Python packages for the scripts in src/
├── firmware/                 # PlatformIO project
│   ├── platformio.ini        # envs: logger, ctrl, web
│   ├── logger/main.cpp       # streams raw MPU data, used for calibration and data collection
│   ├── ctrl/main.cpp         # NN feed-forward + trim controller (serial commands)
│   ├── ctrl/nn_model.h       # NN weights + angle calibration (made by src/fit_train.py)
│   ├── ctrl/lut.h            # linear / lookup-table inverse (made by src/make_lut.py)
│   └── web/                  # same controller + WiFi page
├── src/
│   ├── calibrate_log.py      # step sweep, finds the MPU rotation axis and zero
│   ├── collect_fine.py       # 2 deg staircase + random points for training
│   ├── fit_train.py          # static map fit and NN training, writes nn_model.h
│   ├── make_lut.py           # linear and lookup-table inverse, writes lut.h
│   └── evaluate.py           # accuracy and repeatability test
├── logs/
│   ├── calibration/          # calibration.json, datalog_steps.csv
│   ├── fine/                 # points.csv, meta.json, tf.json, raw_log.csv.gz
│   └── eval/                 # eval.csv, summary.json
└── results/                  # plots
```

## Running it

Needs PlatformIO (VS Code extension or `pip install platformio`). Change `upload_port` in
`firmware/platformio.ini` to your COM port.

```bash
cd firmware
pio run -e ctrl -t upload      # controller, serial only
pio run -e web -t upload       # controller + WiFi page
```

On boot the ESP32 measures gyro bias for about 5 s, so keep the finger still.

**Serial commands** (115200 baud, newline at the end):

| Command | What it does |
|---|---|
| `T15` | go to 15 deg (NN move + trim) |
| `A90` | move servo to 90 deg directly, no control |
| `C0` / `C1` | trim off / on |
| `F0`..`F3` | feed-forward: NN / linear / lookup table / none |
| `Z` | print status |
| `S1` / `S0` | data stream on / off (web firmware only, off by default) |

After each `T` the board prints `# DONE target,measured,error,servo,moves,end,t_ms`
(end: 0 = no trim, 1 = inside tolerance, 2 = hit 12 moves).

**Web page** (env `web`): connect to WiFi `FingerCtrl`, password `finger123`, and open
http://192.168.4.1. Type the angle (3 to 33 deg) and press Go. The page shows the live angle,
and after the move the final error, number of corrections and time taken.

**Re-doing calibration, training and the test** (from `src/`, `pip install -r ../requirements.txt`).
Only one program can use the COM port at a time, so close the serial monitor first.

```bash
# flash env logger first
python calibrate_log.py COM17
python collect_fine.py COM17
python fit_train.py            # writes ../firmware/ctrl/nn_model.h
python make_lut.py             # writes ../firmware/ctrl/lut.h
# flash env ctrl, then:
python evaluate.py COM17 --n 30 --ymax 32 --seed 11 --trim-only --reps 3
```

If the tendon or the MPU mounting changes, the calibration and the NN have to be redone,
otherwise the NN's first move is off and the trim needs more moves.

## Limitations

- Accuracy is relative to the MPU6050 accelerometer angle. The accelerometer offset is not
  calibrated, so the absolute angle can be off by about 1 deg.
- Stick-slip in the tendon means the finger moves in small jumps (about 0.5 deg), which
  limits how close a single move can land.
- The rest position drifts 0.5 to 1.8 deg between runs.
