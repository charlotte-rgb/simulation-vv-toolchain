#!/usr/bin/env python3
"""
Unified CLI entry point for simulation toolchain.

Usage:
    python run.py --project scenario --config configs/scenarios/intersection.yaml
    python run.py --project sensor --config configs/sensors/sensor.yaml
    python run.py --project vehicle --config configs/vehicles/vehicle.yaml
"""

import argparse
import sys
from pathlib import Path
from toolkit.runner import SimulationRunner


def load_project_module(project_name):
    """Load the appropriate project module.

    Args:
        project_name: Name of project ('scenario', 'sensor', 'vehicle')

    Returns:
        Module with run function
    """
    project_map = {
        'scenario': 'projects.scenario_verification.adapter',
        'sensor': 'projects.sensor_modeling.adapter',
        'vehicle': 'projects.vehicle_dynamics.adapter'
    }

    if project_name not in project_map:
        raise ValueError(
            f"Unknown project: {project_name}. Choose from: {list(project_map.keys())}")

    module_name = project_map[project_name]
    module = __import__(module_name, fromlist=['run'])

    return module


def main():
    parser = argparse.ArgumentParser(
        description='Unified simulation toolchain runner',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python run.py --project scenario --config configs/scenarios/intersection.yaml
  python run.py --project sensor --config configs/sensors/sensor.yaml --sweep
  python run.py --project vehicle --config configs/vehicles/vehicle.yaml
        """
    )

    parser.add_argument(
        '--project',
        required=True,
        choices=['scenario', 'sensor', 'vehicle'],
        help='Project to run'
    )

    parser.add_argument(
        '--config',
        required=True,
        type=str,
        help='Path to YAML configuration file'
    )

    parser.add_argument(
        '--sweep',
        action='store_true',
        help='Run parameter sweep (if supported)'
    )

    parser.add_argument(
        '--output-dir',
        default='results',
        help='Output directory for results'
    )

    args = parser.parse_args()

    # Validate config file exists
    config_path = Path(args.config)
    if not config_path.exists():
        print(f"Error: Config file not found: {config_path}")
        sys.exit(1)

    try:
        # Load project module
        project_module = load_project_module(args.project)

        # Create runner
        runner = SimulationRunner(args.config, output_dir=args.output_dir)

        # Run simulation
        if args.sweep:
            # Parameter sweep - get from config
            sweep_params = runner.config.get('sweep')

            if sweep_params:
                results = runner.run_sweep(project_module.run, sweep_params)
                print(
                    f"\n✅ Sweep complete: {len(results)} configurations tested")
            else:
                print("Error: No sweep parameters defined in config")
                sys.exit(1)
        else:
            # Single run
            result = runner.run_single(project_module.run)
            print(f"\n✅ Simulation complete")
            print(f"Results: {result}")

    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


if __name__ == '__main__':
    main()
