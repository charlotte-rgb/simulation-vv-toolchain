# Sensor Modeling

LiDAR sensor characterization via controlled parameter sweeps.

## Features

- Range + noise parameter sweeps
- Point cloud density proxy (points per frame)
- Measurement variance proxy (range distribution std)
- Offline analysis highlighting performance boundaries (no safety claims)

## Usage

```bash
# Single run
python run.py --project sensor --config configs/sensors/sensor.yaml

# Parameter sweep (tests 20 configurations: 5 noise × 4 range)
python run.py --project sensor --config configs/sensors/sensor.yaml --sweep

# Analyze results
python analyze.py --project sensor --plot
```

## Key Metrics

| Metric | Description |
|--------|-------------|
| Points/frame (mean/std) | Density proxy across collected frames |
| Range std (mean/p95) | Measurement variance proxy |

## Output

Results are saved to `results/sensor/`:

### CSV/JSON Logs
- `sensor_results.csv` - Aggregated metrics from all runs
- `sweep_results.csv` - Unified sweep log (generated when running with `--sweep`)
- `sensor_<timestamp>.json` - Detailed results per run

### Sensor Data (organized by run)
Each run creates a timestamped subdirectory `run_<timestamp>/` containing:
- `lidar_frame_<N>.ply` - Point cloud in PLY format
- `snapshot_overlay.png` - Optional LiDAR-on-RGB overlay (when enabled in config)

### Analysis Outputs
- `docs/assets/analysis/sensor_analysis.png` - Performance visualization (generated with `--plot`)
