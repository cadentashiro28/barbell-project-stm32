# Host analysis

Record the IMU stream from the board and replay it offline through a Python port of the
firmware pipeline (Kalman → vertical accel → bias/ZVR → integration → rep state machine).

## Setup
```bash
cd barbell/host
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

## Record
1. Build and flash the firmware with `LOG_CSV 1` (top of `barbell/Core/Src/main.c`).
2. Close picocom/screen. The serial port can only be open in one program at a time.
3. Run the logger:
```bash
.venv/bin/python logger.py --label squat_60kg     # Ctrl+C to stop
```
Files go to `data/YYYYmmdd-HHMMSS_<label>.csv` (git-ignored). Start each recording with the
bar still for 2 or more seconds so the biases settle.

## Analyze
```bash
.venv/bin/python analyze.py                          # newest log, opens 3 plot windows
.venv/bin/python analyze.py data/x.csv --save        # PNGs next to the CSV
.venv/bin/python analyze.py --r 2 --gate 0.3         # replay with different tuning
.venv/bin/python analyze.py --no-gate --no-plot      # summary only
```
Every field of `firmware.Params` is a flag (`--q-theta`, `--zvr-samples`, `--still-va`, ...).
The summary prints the largest difference between the replay and the firmware's logged
`roll`/`pitch`/`va` columns. Near zero means the port matches the C code. If it grows, either
the C changed and `firmware.py` needs updating, or the replay is using different parameters.

## CSV columns
| column | meaning |
|---|---|
| `t` | raw 24-bit IMU timestamp, 25 µs/LSB, wraps (use `(t[i]-t[i-1]) & 0xFFFFFF`) |
| `ax ay az` | raw accel LSB (× 0.488 mg at 16 g) |
| `gx gy gz` | raw gyro LSB (× 70 mdps at 2000 dps) |
| `roll pitch` | firmware Kalman theta, deg |
| `va` | firmware vertical accel after bias removal, m/s² |

## Files
- `logger.py`: serial → CSV
- `firmware.py`: Python port of `kalman.c`, the `main.c` gate, and `physics.c`. Keep it in sync with the C.
- `analyze.py`: load, replay, summary, and plots
