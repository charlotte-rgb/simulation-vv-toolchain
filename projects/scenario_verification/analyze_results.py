"""
Analyze results from intersection scenario parameter sweeps.

This script reads logged results and:
- Prints summary statistics
- Identifies failure boundaries
- Optionally plots parameter space showing pass/fail regions
"""

import pandas as pd
import json
import argparse
import os
from pathlib import Path


def load_results(results_dir='results'):
    """Load results from CSV log file."""
    # Try multiple possible filenames
    possible_files = [
        'results_log.csv',           # Original filename
        'scenario_results.csv',      # New unified toolchain filename
        'sweep_results.csv'          # Parameter sweep filename
    ]
    
    for filename in possible_files:
        csv_path = os.path.join(results_dir, filename)
        if os.path.exists(csv_path):
            print(f"Loading results from: {csv_path}")
            df = pd.read_csv(csv_path)
            return df
    
    print(f"Error: No results file found in {results_dir}")
    print(f"Tried: {', '.join(possible_files)}")
    print("Run intersection scenarios first to generate results.")
    return None


def print_summary_statistics(df):
    """Print summary statistics of scenario results."""
    print("\n" + "="*70)
    print("INTERSECTION SCENARIO - SUMMARY STATISTICS")
    print("="*70)
    
    total_runs = len(df)
    passed_runs = df['passed'].sum()
    failed_runs = total_runs - passed_runs
    
    print(f"\nTotal Scenarios Run: {total_runs}")
    print(f"Passed: {passed_runs} ({100*passed_runs/total_runs:.1f}%)")
    print(f"Failed: {failed_runs} ({100*failed_runs/total_runs:.1f}%)")
    
    print("\n" + "-"*70)
    print("PARAMETER RANGES TESTED")
    print("-"*70)
    print(f"Lane Width: {df['lane_width'].min():.1f}m - {df['lane_width'].max():.1f}m")
    print(f"Turn Radius: {df['turn_radius'].min():.1f}m - {df['turn_radius'].max():.1f}m")
    
    print("\n" + "-"*70)
    print("METRICS SUMMARY")
    print("-"*70)
    print(f"Lane Invasions:")
    print(f"  Mean: {df['lane_invasions'].mean():.2f}")
    print(f"  Max: {df['lane_invasions'].max()}")
    print(f"  Std Dev: {df['lane_invasions'].std():.2f}")
    
    print(f"\nSignificant Collisions:")
    print(f"  Mean: {df['significant_collisions'].mean():.2f}")
    print(f"  Max: {df['significant_collisions'].max()}")
    print(f"  Std Dev: {df['significant_collisions'].std():.2f}")

    if 'time_to_first_violation_s' in df.columns:
        print(f"\nTime to First Violation (s):")
        print(f"  Mean: {df['time_to_first_violation_s'].mean():.2f}")
        print(f"  Min: {df['time_to_first_violation_s'].min():.2f}")
        print(f"  Max: {df['time_to_first_violation_s'].max():.2f}")
        print(f"  Std Dev: {df['time_to_first_violation_s'].std():.2f}")

    if 'peak_lateral_deviation_m' in df.columns:
        print(f"\nPeak Lateral Deviation (m):")
        print(f"  Mean: {df['peak_lateral_deviation_m'].mean():.3f}")
        print(f"  Min: {df['peak_lateral_deviation_m'].min():.3f}")
        print(f"  Max: {df['peak_lateral_deviation_m'].max():.3f}")
        print(f"  Std Dev: {df['peak_lateral_deviation_m'].std():.3f}")
    
    # Best and worst configurations
    print("\n" + "-"*70)
    print("BEST CONFIGURATION (Fewest Total Issues)")
    print("-"*70)
    df['total_issues'] = df['lane_invasions'] + df['significant_collisions']
    best_idx = df['total_issues'].idxmin()
    best = df.loc[best_idx]
    print(f"Lane Width: {best['lane_width']:.1f}m, Turn Radius: {best['turn_radius']:.1f}m")
    print(f"Lane Invasions: {int(best['lane_invasions'])}, Collisions: {int(best['significant_collisions'])}")
    
    print("\n" + "-"*70)
    print("WORST CONFIGURATION (Most Total Issues)")
    print("-"*70)
    worst_idx = df['total_issues'].idxmax()
    worst = df.loc[worst_idx]
    print(f"Lane Width: {worst['lane_width']:.1f}m, Turn Radius: {worst['turn_radius']:.1f}m")
    print(f"Lane Invasions: {int(worst['lane_invasions'])}, Collisions: {int(worst['significant_collisions'])}")


def analyze_failure_boundaries(df):
    """Identify parameter ranges where failures occur."""
    print("\n" + "="*70)
    print("FAILURE BOUNDARY ANALYSIS")
    print("="*70)
    
    failed_df = df[df['passed'] == False]
    
    if len(failed_df) == 0:
        print("\n✅ No failures detected! All configurations passed.")
        return
    
    print(f"\nFailure Conditions: Lane Invasions > 3 OR Significant Collisions > 2")
    print(f"\nFailed Configurations: {len(failed_df)}")
    
    # Analyze by parameter ranges
    print("\n" + "-"*70)
    print("FAILURE PATTERNS")
    print("-"*70)
    
    # Lane width analysis
    print("\nBy Lane Width:")
    for lw in sorted(df['lane_width'].unique()):
        subset = df[df['lane_width'] == lw]
        failed = subset[subset['passed'] == False]
        print(f"  {lw:.1f}m: {len(failed)}/{len(subset)} failed ({100*len(failed)/len(subset):.1f}%)")
    
    # Turn radius analysis
    print("\nBy Turn Radius:")
    for tr in sorted(df['turn_radius'].unique()):
        subset = df[df['turn_radius'] == tr]
        failed = subset[subset['passed'] == False]
        print(f"  {tr:.1f}m: {len(failed)}/{len(subset)} failed ({100*len(failed)/len(subset):.1f}%)")
    
    # Critical thresholds
    print("\n" + "-"*70)
    print("CRITICAL THRESHOLDS")
    print("-"*70)
    
    if len(failed_df) > 0:
        print(f"\nSmallest Lane Width with Failure: {failed_df['lane_width'].min():.1f}m")
        print(f"Largest Lane Width with Failure: {failed_df['lane_width'].max():.1f}m")
        print(f"\nSmallest Turn Radius with Failure: {failed_df['turn_radius'].min():.1f}m")
        print(f"Largest Turn Radius with Failure: {failed_df['turn_radius'].max():.1f}m")


def plot_results(df, output_path='docs/assets/analysis/scenario_parameter_space.png'):
    """Plot parameter space with graded heatmaps (replaces binary pass/fail plots)."""
    try:
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("\nNote: matplotlib not installed. Skipping plot generation.")
        print("Install with: pip install matplotlib")
        return
    
    print("\n" + "="*70)
    print("GENERATING PARAMETER SPACE PLOT")
    print("="*70)
    
    # Create figure (graded heatmaps)
    has_grid = len(df['lane_width'].unique()) > 1 and len(df['turn_radius'].unique()) > 1
    if not has_grid:
        print("\nNot enough unique sweep values to create a heatmap (need >1 lane_width and >1 turn_radius).")
        return

    # Build core derived metric
    df = df.copy()
    df['total_issues'] = df['lane_invasions'] + df['significant_collisions']

    metrics_to_plot = [
        ('total_issues', 'Total Issues\n(Lane Invasions + Significant Collisions)', 'RdYlGn_r', 'Total Issues', '{:.1f}'),
    ]
    if 'time_to_first_violation_s' in df.columns:
        metrics_to_plot.append(
            ('time_to_first_violation_s', 'Time to First Violation (s)\n(higher is better)', 'viridis', 'Seconds', '{:.1f}')
        )
    if 'peak_lateral_deviation_m' in df.columns:
        metrics_to_plot.append(
            ('peak_lateral_deviation_m', 'Peak Lateral Deviation (m)\n(lower is better)', 'RdYlGn_r', 'Meters', '{:.3f}')
        )

    n = len(metrics_to_plot)
    fig, axes = plt.subplots(1, n, figsize=(6*n, 6), squeeze=False)
    axes = axes[0]

    for ax, (col, title, cmap, cbar_label, fmt) in zip(axes, metrics_to_plot):
        pivot = df.pivot_table(
            values=col,
            index='turn_radius',
            columns='lane_width',
            aggfunc='mean'
        )

        im = ax.imshow(pivot.values, cmap=cmap, aspect='auto')
        ax.set_xticks(range(len(pivot.columns)))
        ax.set_yticks(range(len(pivot.index)))
        ax.set_xticklabels([f'{x:.1f}' for x in pivot.columns])
        ax.set_yticklabels([f'{x:.1f}' for x in pivot.index])
        ax.set_xlabel('Lane Width (m)', fontsize=12)
        ax.set_ylabel('Turn Radius (m)', fontsize=12)
        ax.set_title(title, fontsize=14, fontweight='bold')

        cbar = plt.colorbar(im, ax=ax)
        cbar.set_label(cbar_label, rotation=270, labelpad=20)

        # Annotate cells (adaptive font to avoid overlap on dense grids)
        n_rows, n_cols = pivot.shape
        max_dim = max(n_rows, n_cols)
        n_cells = n_rows * n_cols
        if max_dim <= 8:
            annot_fontsize = 9
        elif max_dim <= 12:
            annot_fontsize = 7
        elif max_dim <= 18:
            annot_fontsize = 6
        else:
            annot_fontsize = 5

        # If the grid is extremely dense, annotations become illegible; skip them.
        annotate_cells = n_cells <= 400

        if annotate_cells:
            for i in range(n_rows):
                for j in range(n_cols):
                    val = pivot.values[i, j]
                    if np.isnan(val):
                        text = "—"
                    else:
                        text = fmt.format(val)
                    ax.text(j, i, text, ha="center", va="center", color="black", fontsize=annot_fontsize)
    
    # Ensure output directory exists
    from pathlib import Path
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"\n✅ Plot saved to: {output_path}")
    
    try:
        plt.show()
    except:
        pass  # In case display is not available


def main():
    parser = argparse.ArgumentParser(description='Analyze intersection scenario results')
    parser.add_argument('--results-dir', default='results', 
                       help='Directory containing results (default: results)')
    parser.add_argument('--plot', action='store_true',
                       help='Generate parameter space plot')
    parser.add_argument('--output-plot', default='docs/assets/analysis/scenario_parameter_space.png',
                       help='Output path for plot (default: docs/assets/analysis/scenario_parameter_space.png)')
    
    args = parser.parse_args()
    
    # Load results
    df = load_results(args.results_dir)
    if df is None:
        return
    
    # Print summary statistics
    print_summary_statistics(df)
    
    # Analyze failure boundaries
    analyze_failure_boundaries(df)
    
    # Generate plot if requested
    if args.plot:
        plot_results(df, args.output_plot)
    else:
        print("\n" + "="*70)
        print("Tip: Use --plot to generate parameter space visualization")
        print("="*70)
    
    print("\n" + "="*70)
    print("ANALYSIS COMPLETE")
    print("="*70)
    print(f"\nResults logged and analyzed across {len(df)} parameter sweep runs")
    print("Use this data to identify failure boundaries and validate planner behavior")


if __name__ == '__main__':
    main()
