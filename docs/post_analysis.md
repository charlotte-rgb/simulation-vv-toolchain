# Post-Analysis

## Usage

```bash
python analyze.py --project {scenario|sensor|vehicle} --plot
```

## Project Analysis

### Scenario Verification
- **Metrics**: Lane invasions, (significant) collisions, time-to-first-violation, peak lateral deviation, pass/fail rate
- **Output**: `docs/assets/analysis/scenario_parameter_space.png`
- **Identifies**: Failure boundaries, critical thresholds

### Sensor Modeling
- **Metrics**: Points per frame (density proxy), range mean/std (variance proxy)
- **Output**: `docs/assets/analysis/sensor_analysis.png`
- **Identifies**: Parameter regions where density thins out and variance rises (no safety claims)

### Vehicle Dynamics
- **Metrics**: Stability (roll/pitch), steering behavior
- **Output**: `docs/assets/analysis/vehicle_stability_analysis.png`
- **Identifies**: Stable configurations, failure modes

## Workflow

```bash
# 1. Run simulation(s)
python run.py --project scenario --config configs/scenarios/intersection.yaml --sweep

# 2. Analyze
python analyze.py --project scenario --plot

# 3. Review outputs in results/scenario/
```
