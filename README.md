# CARLA Simulation V&V Portfolio

Configuration-driven simulation toolchain for autonomous vehicle Verification & Validation (V&V).

- This repository presents **simulation projects focused on scenario-based V&V** for autonomous driving systems, emphasizing **automation, quantitative evaluation, and reproducible experiments**. The portfolio was developed to practice **industry-style simulation workflows** that are used to explore system boundaries and support safety-oriented validation.

---

## Project Overview

### Project 1 — Scenario-Based Planner Verification (CARLA / OpenDRIVE)
📁 `projects/scenario_verification/`

![Scenario verification reel](docs/assets/reels/scenario_reel.gif)

- **Goal**: A parameterized intersection scenario used to verify autonomous planner behavior under controlled changes in road geometry.

![Scenario verification sweep analysis](docs/assets/analysis/scenario_parameter_space.png)

- **Conclusion**: Across 96 intersection scenarios, **0 collisions and 0 failures** were observed. Lane invasions (max = 3) and peak lateral deviation (max = 3.12 m) occur only at small turn radii (≤3 m) and narrow lanes (3.4–3.8 m); all configurations with turn radius ≥5 m show **zero issues**.

---

### Project 2 — Sensor Modeling & Evaluation (LiDAR)
📁 `projects/sensor_modeling/`

![Sensor modeling reel](docs/assets/reels/sensor_reel.png)

- **Goal**: To understand sensor performance boundaries—such as range, noise effects, point density, and measurement variability—through offline, repeatable analysis (not safety validation).

![Sensor modeling analysis](docs/assets/analysis/sensor_analysis.png)

- **Conclusion**: The sensor is **noise-limited, not range-limited**. Reliable perception requires keeping noise below ~0.02 m; beyond that, point cloud sparsity and instability quickly exceed acceptable bounds, especially at short ranges.

---

### Project 3 — Vehicle Dynamics Modeling & Analysis
📁 `projects/vehicle_dynamics/`

![Vehicle dynamics reel](docs/assets/reels/vehicle_reel.gif)

- **Goal**: To characterize vehicle stability, handling, and controllability boundaries (e.g., speed tracking, yaw/acceleration response, slip or oscillation onset) under controlled parameter sweeps, enabling repeatable, quantitative validation of vehicle dynamics models.

![Vehicle dynamics analysis](docs/assets/analysis/vehicle_stability_analysis.png)

- **Conclusion**: Half of the tested configurations are unstable, almost entirely due to cornering. All 1500 kg vehicles are unstable, while 2000–2500 kg vehicles are mostly stable, with remaining failures driven by tire–suspension interactions rather than single parameters.

---

## Structure

```
├── run.py                  # Unified runner (single runs + sweeps)
├── analyze.py              # Unified analysis entrypoint
├── requirements.txt        # Python dependencies
├── configs/                # YAML configurations (sweep params live here)
│   ├── scenarios/          # Scenario configs (e.g., intersection)
│   ├── sensors/            # Sensor configs (e.g., LiDAR characterization)
│   └── vehicles/           # Vehicle dynamics configs
├── toolkit/                # Shared infrastructure (runner/metrics/logging)
├── projects/               # Project modules (domain logic + per-project analyzers)
│   ├── scenario_verification/
│   ├── sensor_modeling/
│   └── vehicle_dynamics/
├── xodr_maps/              # OpenDRIVE maps + generators
└── docs/                   # Documentation (architecture + reproducibility notes)
    └── assets/             # Media artifacts used by the README (analysis plots, reels)
```

## Parameter Sweeps and Key Metrics

<table>
  <thead>
    <tr>
      <th><sub>Project</sub></th>
      <th><sub>Variable Parameters (Sweep)</sub></th>
      <th><sub>Key Metrics Evaluated</sub></th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><sub><b>1. Scenario Verification (Intersection)</b></sub></td>
      <td><sub>Lane width (3.4–8.0 m)<br>Turn radius (2.0–10.0 m)</sub></td>
      <td><sub>Lane invasions (count)<br>Significant collisions (count)<br>Time to first violation (s)<br>Peak lateral deviation (m)</sub></td>
    </tr>
    <tr>
      <td><sub><b>2. Sensor Modeling (LiDAR)</b></sub></td>
      <td><sub>LiDAR range (20–70 m)<br>Noise stddev (0.000–0.050 m)</sub></td>
      <td><sub>Points per frame (mean, std)<br>Range mean (m)<br>Range stddev p95 (m)<br>Point density degradation vs baseline</sub></td>
    </tr>
    <tr>
      <td><sub><b>3. Vehicle Dynamics</b></sub></td>
      <td><sub>Vehicle mass (1500–2500 kg)<br>Tire friction (0.80–1.50)<br>Suspension stiffness (5–20)</sub></td>
      <td><sub>Stability classification (stable / unstable)<br>Max roll (braking, cornering)<br>Max pitch (braking)<br>Yaw rate (mean, max)<br>Steering behavior (understeer / normal / oversteer)</sub></td>
    </tr>
  </tbody>
</table>

This table summarizes the parameter sweeps and quantitative metrics used across projects to support systematic simulation-based V&V.

## Quick Start

```bash
# Install
pip install -r requirements.txt

# Start CARLA server, then:

# Run simulations
python run.py --project scenario --config configs/scenarios/intersection.yaml
python run.py --project sensor --config configs/sensors/sensor.yaml
python run.py --project vehicle --config configs/vehicles/vehicle.yaml

# Parameter sweeps
python run.py --project scenario --config configs/scenarios/intersection.yaml --sweep
python run.py --project sensor --config configs/sensors/sensor.yaml --sweep
python run.py --project vehicle --config configs/vehicles/vehicle.yaml --sweep

# Analyze results
python analyze.py --project scenario --plot
python analyze.py --project sensor --plot
python analyze.py --project vehicle --plot
```

## Key Features

- **Configuration-driven**: YAML configs, no code changes needed
- **Parameter sweeps**: Systematic testing across parameter space
- **Unified logging**: CSV/JSON results in `results/{scenario|sensor|vehicle}/` (including `sweep_results.csv` during sweeps)
- **Quantitative analysis**: Pass/fail criteria, plots, statistics

## Notes on Evidence Artifacts

- **Media location**: Portfolio media is stored under `docs/assets/` (`analysis/` + `reels/`) so it can be version-controlled.
- **Raw run outputs**: `results/` contains large CSV/JSON/PLY artifacts (and some per-run logs, depending on project) and remains gitignored for cleanliness/reproducibility.

