# Scenario Verification

Parameterized intersection scenarios for planner V&V.

## Features

- Lane width / turn radius parameterization
- Autopilot-driven vehicles through intersection
- Collision and lane invasion detection
- Time-to-first-violation + peak lateral deviation metrics
- Pass/fail evaluation

## Usage

```bash
# Single run
python run.py --project scenario --config configs/scenarios/intersection.yaml

# Parameter sweep
python run.py --project scenario --config configs/scenarios/intersection.yaml --sweep

# Analyze
python analyze.py --project scenario --plot
```

## Key Metrics

| Metric | Description |
|--------|-------------|
| Lane Invasions | Solid line crossings |
| Collisions | Vehicle-to-vehicle/object |
| Time to First Violation (s) | Time until the first lane invasion or significant collision |
| Peak Lateral Deviation (m) | Maximum lateral distance from the nearest lane centerline |
| Pass/Fail | Based on thresholds |

## Output

- Results are saved to `results/scenario/`:
  - `scenario_results.csv` - Aggregated metrics from all runs
  - `sweep_results.csv` - Unified sweep log (generated when running with `--sweep`)
  - `scenario_<timestamp>.json` - Detailed results per run
- Analysis plot: `docs/assets/analysis/scenario_parameter_space.png`
