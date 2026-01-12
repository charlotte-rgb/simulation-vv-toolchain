# Architecture

## Design

- **Separation**: Domain logic (projects) vs infrastructure (toolkit)
- **Configuration-driven**: Parameters in YAML, not code
- **Unified interface**: All projects expose `run(config, metrics, logger)`

## Structure

```
run.py → SimulationRunner → Project Adapter → Domain Code
                ↓                    ↓
         MetricsCollector      ResultLogger
                ↓                    ↓
           results/scenario|sensor|vehicle/
```

## Components

| Component | Purpose |
|-----------|---------|
| `run.py` | CLI entry point |
| `toolkit/runner.py` | Load config, orchestrate execution |
| `toolkit/metrics.py` | Collect events (collisions, etc.) |
| `toolkit/logger.py` | Save CSV/JSON results |
| `toolkit/reporting.py` | Shared helpers for producing analysis artifacts (plots/tables) |
| `projects/*/adapter.py` | Bridge toolkit ↔ domain code |

## Data Flow

1. User: `python run.py --project X --config Y.yaml`
2. Runner loads config, creates metrics/logger
3. Adapter wraps domain code with unified interface
4. Domain code runs (unchanged)
5. Results saved under `results/{scenario|sensor|vehicle}/` (including `sweep_results.csv` during sweeps)
