# Phaser radar

Real-time FMCW range-Doppler processing for the Analog Devices CN0566 Phaser, PlutoSDR, and Raspberry Pi. The [radar application guide](Playground/README.md) covers operation and calibration. The [beam-steering proposal](docs/beam_steering_scanning_proposal.md) is project design work. See the [Phaser reference index](../../references/phaser-radar/README.md) for vendor documents, examples, and sample calibration data.

## Run on the Phaser Pi

Use the Python environment on the Phaser Pi with the board's IIO support. On an environment that needs the Python packages, install them from `requirements.txt`. From the repository root, run:

```bash
cd projects/phaser-radar
python -m pip install -r requirements.txt
cd Playground
python calibrate.py
python start_radar.py
```

Run calibration and the application from the same working directory so the application can read the generated calibration files. Pluto firmware v0.39 or newer is required for the TDD engine.

## Deploy from the repository root

```bash
bash projects/phaser-radar/tools/deploy.sh
```

The destination on the Pi is `analog@phaser.local:/home/analog/yolo/Playground`. On a deployed Pi, run the application from `/home/analog/yolo/Playground`.
