# Toolkit Usage

## Components

### SimulationRunner (`toolkit/runner.py`)
- Loads YAML config
- Creates MetricsCollector + ResultLogger
- Calls `adapter.run(config, metrics, logger)`

### MetricsCollector (`toolkit/metrics.py`)
```python
metrics.record_event('collision', {...})
metrics.get_count('collision')
metrics.evaluate_pass_fail({'collision': 2})
```

### ResultLogger (`toolkit/logger.py`)
```python
logger.append_csv(results, 'results.csv', subdir='scenario')
logger.save_json(results, 'run_001.json', subdir='scenario')
```

## Adapter Interface

Each project provides:
```python
def run(config, metrics, logger):
    # Use config to set up simulation
    # Record events via metrics
    # Save results via logger
    return results
```

Sweep parameters are defined in config files:
```yaml
sweep:
  param1: [1, 2, 3]
  param2: [4, 5]
```

## Output Structure

```
results/
├── scenario/
│   ├── scenario_results.csv
│   ├── sweep_results.csv
│   └── scenario_*.json
├── sensor/
│   ├── sensor_results.csv
│   ├── sweep_results.csv
│   ├── sensor_*.json
│   └── run_<timestamp>/
│       ├── lidar_frame_<N>.ply
│       └── snapshot_overlay.png
└── vehicle/
    ├── vehicle_results.csv
    ├── sweep_results.csv
    ├── vehicle_*.json
    └── vehicle_log_mass_<m>_friction_<f>_susp_<k>.csv
```
