# Vehicle Dynamics

Vehicle dynamics parameter tuning and stability testing.

## Features

- Mass, tire friction, suspension parameterization
- Braking and cornering tests
- Stability analysis (roll/pitch thresholds)
- Steering behavior classification

## Usage

```bash
# Single run
python run.py --project vehicle --config configs/vehicles/vehicle.yaml

# Parameter sweep
python run.py --project vehicle --config configs/vehicles/vehicle.yaml --sweep

# Analyze
python analyze.py --project vehicle --plot
```

## Key Metrics

| Metric | Description |
|--------|-------------|
| Stability | Roll < 10°, Pitch < 10° |
| Steering | Normal / understeer / oversteer |
| Deceleration | Braking performance |

## Output

- Results are saved to `results/vehicle/`:
  - `vehicle_results.csv` - Aggregated metrics from all runs
  - `sweep_results.csv` - Unified sweep log (generated when running with `--sweep`)
  - `vehicle_<timestamp>.json` - Detailed results per run
  - `vehicle_log_mass_<m>_friction_<f>_susp_<k>.csv` - Per-tick time-series log for each configuration
- Analysis plot: `docs/assets/analysis/vehicle_stability_analysis.png`
