#!/usr/bin/env python3
"""
Unified analysis entry point for all projects.

This script provides a single, consistent interface for analyzing results
from any project. It automatically redirects to the appropriate project-specific
analyzer while handling common options.

Usage:
    python analyze.py --project scenario --plot
    python analyze.py --project sensor --plot
    python analyze.py --project vehicle --plot
    
    python analyze.py --project scenario --results-dir custom_dir --plot
    python analyze.py --project sensor --plot --output-plot my_plot.png
"""

import argparse
import sys
import subprocess
from pathlib import Path


def get_analyzer_script(project_name):
    """Get the path to the project-specific analyzer.
    
    Args:
        project_name: Name of project ('scenario', 'sensor', 'vehicle')
    
    Returns:
        Path to analyzer script
    """
    analyzer_map = {
        'scenario': 'projects/scenario_verification/analyze_results.py',
        'sensor': 'projects/sensor_modeling/analyze_sensor_results.py',
        'vehicle': 'projects/vehicle_dynamics/analyze_vehicle_results.py'
    }
    
    if project_name not in analyzer_map:
        raise ValueError(f"Unknown project: {project_name}. Choose from: {list(analyzer_map.keys())}")
    
    script_path = Path(analyzer_map[project_name])
    
    if not script_path.exists():
        raise FileNotFoundError(f"Analyzer script not found: {script_path}")
    
    return script_path


def get_default_results_dir(project_name):
    """Get default results directory for a project.
    
    Args:
        project_name: Name of project
    
    Returns:
        Default results directory path
    """
    dir_map = {
        'scenario': 'results/scenario',
        'sensor': 'results/sensor',
        'vehicle': 'results/vehicle'
    }
    return dir_map.get(project_name, 'results')


def main():
    parser = argparse.ArgumentParser(
        description='Unified analysis runner for all projects',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Scenario analysis
  python analyze.py --project scenario --plot
  
  # Sensor analysis with custom directory
  python analyze.py --project sensor --results-dir my_results/sensor --plot
  
  # Vehicle analysis with custom output
  python analyze.py --project vehicle --plot --output-plot vehicle_stability.png

This unified interface provides:
  - Single command to remember
  - Auto-detection of default directories
  - Consistent options across all projects
  - Pass-through of project-specific options
        """
    )
    
    parser.add_argument(
        '--project',
        required=True,
        choices=['scenario', 'sensor', 'vehicle'],
        help='Project to analyze'
    )
    
    parser.add_argument(
        '--results-dir',
        type=str,
        help='Directory containing results (default: results/{project})'
    )
    
    parser.add_argument(
        '--plot',
        action='store_true',
        help='Generate visualization plots'
    )
    
    parser.add_argument(
        '--output-plot',
        type=str,
        help='Output path for plot (default: results/{project}/*.png)'
    )
    
    args, unknown_args = parser.parse_known_args()
    
    try:
        # Get analyzer script
        analyzer_script = get_analyzer_script(args.project)
        
        # Build command
        cmd = [sys.executable, str(analyzer_script)]
        
        # Add results directory
        if args.results_dir:
            cmd.extend(['--results-dir', args.results_dir])
        else:
            default_dir = get_default_results_dir(args.project)
            cmd.extend(['--results-dir', default_dir])
        
        # Add plot flag
        if args.plot:
            cmd.append('--plot')
        
        # Add output plot path
        if args.output_plot:
            cmd.extend(['--output-plot', args.output_plot])
        
        # Add any unknown arguments (project-specific options)
        if unknown_args:
            cmd.extend(unknown_args)
        
        # Print command being executed
        print(f"Running analysis for project: {args.project}")
        print(f"Command: {' '.join(cmd)}")
        print("=" * 70)
        print()
        
        # Execute analyzer
        result = subprocess.run(cmd, check=True)
        sys.exit(result.returncode)
        
    except FileNotFoundError as e:
        print(f"Error: {e}")
        sys.exit(1)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)
    except subprocess.CalledProcessError as e:
        print(f"\nAnalysis failed with exit code {e.returncode}")
        sys.exit(e.returncode)
    except KeyboardInterrupt:
        print("\nAnalysis interrupted by user")
        sys.exit(130)


if __name__ == '__main__':
    main()
