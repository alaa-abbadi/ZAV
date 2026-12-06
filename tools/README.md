# tools/ — Laptop-side Python

Scripts that run on the laptop, not the robot:
- `plotter.py` — live plot of tilt angle / PID output from serial or WiFi telemetry (matplotlib)
- `pid_tuner/` — sliders to tune PID over WiFi
- `vision/` — OpenCV object finder (phase 7)

Setup once:
```bash
cd tools
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

**License:** MIT (see `../LICENSE`).
