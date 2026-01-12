# Reproducibility

## Configuration Files

All parameters in YAML configs under `configs/`:
- Version controlled
- Self-documenting
- No code changes to modify behavior

## Result Tracking

Results saved with:
- Timestamp
- Full configuration
- All metrics

## Reproducing Results

1. Check `results/{scenario|sensor|vehicle}/*.json` for the recorded configuration/metrics
2. Re-run with same config file

## Version Control

**Committed**: `configs/`, `projects/`, `toolkit/`, `docs/`

**Ignored**: `results/`, `__pycache__/`
