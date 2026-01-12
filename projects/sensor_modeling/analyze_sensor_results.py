"""
Analyze LiDAR characterization results from parameter sweeps.

Focus:
- Point cloud density proxy: points per frame (mean/std over frames)
- Measurement variance proxy: per-frame range std (mean/p95 over frames)
- Highlight parameter regions where density thins out and variance rises

Non-goals:
- No detection envelopes / safety claims
- No occlusion or downstream reasoning
"""

import pandas as pd
import argparse
import os


def load_results(results_dir='results'):
    """Load results from CSV log file."""
    # Try multiple possible filenames
    possible_files = [
        'sensor_results_log.csv',    # Original filename
        'sensor_results.csv',        # New unified toolchain filename
        'sweep_results.csv'          # Parameter sweep filename
    ]

    for filename in possible_files:
        csv_path = os.path.join(results_dir, filename)
        if os.path.exists(csv_path):
            print(f"Loading results from: {csv_path}")
            try:
                # Try to read with error handling for inconsistent columns
                df = pd.read_csv(csv_path, on_bad_lines='skip')

                if len(df) == 0:
                    print(f"Warning: {csv_path} is empty or malformed")
                    continue

                print(f"Successfully loaded {len(df)} rows")

                # Check if config column exists and parse it
                if 'config' in df.columns:
                    print("Parsing nested config column...")
                    import ast

                    # Extract parameters from config dict
                    for idx, row in df.iterrows():
                        try:
                            config_dict = ast.literal_eval(row['config'])
                            for key, value in config_dict.items():
                                if key not in df.columns:
                                    df.loc[idx, key] = value
                        except:
                            pass

                    print(f"Extracted config parameters into separate columns")

                # Show available columns
                print(f"Available columns: {', '.join(df.columns)}")

                return df

            except Exception as e:
                print(f"Warning: Could not load {csv_path}: {e}")
                continue

    print(f"Error: No valid results file found in {results_dir}")
    print(f"Tried: {', '.join(possible_files)}")
    print("\nPossible issues:")
    print("- CSV file may have inconsistent columns (mixed old/new data)")
    print("- Try deleting results/sensor/*.csv and re-running simulations")
    print("- Or run: python run.py --project sensor --config configs/sensors/sensor.yaml --sweep")
    return None


def print_summary_statistics(df):
    """Print summary statistics of LiDAR characterization results."""
    print("\n" + "="*70)
    print("LIDAR CHARACTERIZATION - SUMMARY STATISTICS")
    print("="*70)

    total_runs = len(df)

    print(f"\nTotal Runs: {total_runs}")

    # Check which columns are available
    available_cols = df.columns.tolist()
    print(f"Available columns: {', '.join(available_cols)}")

    print("\n" + "-"*70)
    print("PARAMETER RANGES TESTED")
    print("-"*70)

    # Canonicalize sweep parameter names (support older CSVs)
    if 'lidar_range_m' not in df.columns and 'range' in df.columns:
        df['lidar_range_m'] = df['range']
    if 'noise_stddev_m' not in df.columns and 'noise_stddev' in df.columns:
        df['noise_stddev_m'] = df['noise_stddev']

    if 'lidar_range_m' in df.columns:
        print(
            f"LiDAR Range: {df['lidar_range_m'].min():.1f}m - {df['lidar_range_m'].max():.1f}m")
    if 'noise_stddev_m' in df.columns:
        print(
            f"LiDAR Noise StdDev: {df['noise_stddev_m'].min():.3f}m - {df['noise_stddev_m'].max():.3f}m")

    print("\n" + "-"*70)
    print("CHARACTERIZATION METRICS")
    print("-"*70)

    # Basic run-level metrics
    if 'points_per_frame_mean' in df.columns:
        print("Points / frame (mean):")
        print(f"  Mean: {df['points_per_frame_mean'].mean():.1f}")
        print(f"  Min: {df['points_per_frame_mean'].min():.1f}")
        print(f"  Max: {df['points_per_frame_mean'].max():.1f}")
    if 'range_std_m' in df.columns:
        print("\nRange std (mean per-frame std, meters):")
        print(f"  Mean: {df['range_std_m'].mean():.3f}m")
        print(f"  Max: {df['range_std_m'].max():.3f}m")


def highlight_boundaries(df: pd.DataFrame) -> None:
    """Print parameter regions where density drops and variance rises (relative to baseline)."""
    if 'lidar_range_m' not in df.columns or 'noise_stddev_m' not in df.columns:
        print("\n⚠️  Missing sweep parameter columns; skipping boundary report.")
        return
    if 'points_per_frame_mean' not in df.columns or 'range_std_m' not in df.columns:
        print("\n⚠️  Missing characterization metric columns; skipping boundary report.")
        return

    # Baseline = lowest noise at highest range (if present)
    base_noise = float(df['noise_stddev_m'].min())
    base_range = float(df['lidar_range_m'].max())
    baseline = df[(df['noise_stddev_m'] == base_noise) &
                  (df['lidar_range_m'] == base_range)]
    if len(baseline) == 0:
        baseline = df.sort_values(
            ['noise_stddev_m', 'lidar_range_m'], ascending=[True, False]).head(1)

    base_points = float(baseline['points_per_frame_mean'].mean())
    base_var = float(baseline['range_std_m'].mean()) if float(
        baseline['range_std_m'].mean()) > 0 else 1e-9

    df = df.copy()
    df['points_rel'] = df['points_per_frame_mean'] / \
        (base_points if base_points > 0 else 1.0)
    df['range_std_rel'] = df['range_std_m'] / base_var

    print("\n" + "="*70)
    print("DEGRADATION BOUNDARIES (relative to baseline)")
    print("="*70)
    print(f"Baseline: range={base_range:.1f}m, noise={base_noise:.3f}m")
    print(f"  points/frame baseline: {base_points:.1f}")
    print(f"  range_std baseline: {base_var:.3f}m")

    # Heuristic flags (not safety envelopes)
    drop_thresh = 0.5
    var_thresh = 2.0
    flagged = df[(df['points_rel'] <= drop_thresh) |
                 (df['range_std_rel'] >= var_thresh)]

    if len(flagged) == 0:
        print("\nNo sharp boundary found under current thresholds.")
        return

    # Print a compact view
    cols = ['lidar_range_m', 'noise_stddev_m', 'points_per_frame_mean',
            'points_rel', 'range_std_m', 'range_std_rel']
    print("\nFlagged regions (points_rel <= 0.5 OR range_std_rel >= 2.0):")
    print(flagged[cols].sort_values(
        ['lidar_range_m', 'noise_stddev_m']).to_string(index=False))


def plot_results(df, output_path='docs/assets/analysis/sensor_analysis.png'):
    """Plot LiDAR characterization metrics."""
    try:
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("\nNote: matplotlib not installed. Skipping plot generation.")
        return

    if 'lidar_range_m' not in df.columns and 'range' in df.columns:
        df['lidar_range_m'] = df['range']
    if 'noise_stddev_m' not in df.columns and 'noise_stddev' in df.columns:
        df['noise_stddev_m'] = df['noise_stddev']

    print("\n" + "="*70)
    print("GENERATING LIDAR CHARACTERIZATION PLOTS")
    print("="*70)

    # Ensure output directory exists
    from pathlib import Path
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(14, 10))

    # Plot 1: points/frame vs noise (lines per range)
    if 'points_per_frame_mean' in df.columns:
        for r in sorted(df['lidar_range_m'].dropna().unique()):
            sub = df[df['lidar_range_m'] == r].sort_values('noise_stddev_m')
            ax1.plot(sub['noise_stddev_m'],
                     sub['points_per_frame_mean'], 'o-', label=f'{r:.0f}m')
        ax1.set_xlabel('Noise stddev (m)')
        ax1.set_ylabel('Points / frame (mean)')
        ax1.set_title('Point cloud density proxy vs noise')
        ax1.grid(True, alpha=0.3)
        ax1.legend(title='Range')
    else:
        ax1.text(0.5, 0.5, 'Missing points_per_frame_mean',
                 ha='center', va='center', transform=ax1.transAxes)

    # Plot 2: points/frame vs range (lines per noise)
    if 'points_per_frame_mean' in df.columns:
        for n in sorted(df['noise_stddev_m'].dropna().unique()):
            sub = df[df['noise_stddev_m'] == n].sort_values('lidar_range_m')
            ax2.plot(sub['lidar_range_m'],
                     sub['points_per_frame_mean'], 's-', label=f'{n:.3f}m')
        ax2.set_xlabel('LiDAR range (m)')
        ax2.set_ylabel('Points / frame (mean)')
        ax2.set_title('Point cloud density proxy vs range')
        ax2.grid(True, alpha=0.3)
        ax2.legend(title='Noise')
    else:
        ax2.text(0.5, 0.5, 'Missing points_per_frame_mean',
                 ha='center', va='center', transform=ax2.transAxes)

    # Plot 3: range std vs noise (lines per range)
    if 'range_std_m' in df.columns:
        for r in sorted(df['lidar_range_m'].dropna().unique()):
            sub = df[df['lidar_range_m'] == r].sort_values('noise_stddev_m')
            ax3.plot(sub['noise_stddev_m'], sub['range_std_m'],
                     'o-', label=f'{r:.0f}m')
        ax3.set_xlabel('Noise stddev (m)')
        ax3.set_ylabel('Range std (m)')
        ax3.set_title('Measurement variance proxy vs noise')
        ax3.grid(True, alpha=0.3)
        ax3.legend(title='Range')
    else:
        ax3.text(0.5, 0.5, 'Missing range_std_m', ha='center',
                 va='center', transform=ax3.transAxes)

    # Plot 4: heatmap of points/frame over (range, noise)
    if 'points_per_frame_mean' in df.columns:
        pivot = df.pivot_table(values='points_per_frame_mean',
                               index='lidar_range_m', columns='noise_stddev_m', aggfunc='mean')
        im = ax4.imshow(pivot.values, aspect='auto', origin='lower')
        ax4.set_title('Points/frame heatmap')
        ax4.set_xlabel('Noise stddev (m)')
        ax4.set_ylabel('LiDAR range (m)')
        ax4.set_xticks(range(len(pivot.columns)))
        ax4.set_xticklabels(
            [f"{x:.3f}" for x in pivot.columns], rotation=45, ha='right')
        ax4.set_yticks(range(len(pivot.index)))
        ax4.set_yticklabels([f"{y:.0f}" for y in pivot.index])
        plt.colorbar(im, ax=ax4, label='Points/frame')
    else:
        ax4.text(0.5, 0.5, 'Missing points_per_frame_mean',
                 ha='center', va='center', transform=ax4.transAxes)

    plt.tight_layout()
    plt.savefig(str(output_path), dpi=150, bbox_inches='tight')
    print(f"\n✅ Plots saved to: {output_path}")

    try:
        plt.show()
    except:
        pass


def main():
    parser = argparse.ArgumentParser(
        description='Analyze LiDAR characterization results')
    parser.add_argument('--results-dir', default='results',
                        help='Directory containing results')
    parser.add_argument('--plot', action='store_true',
                        help='Generate performance plots')
    parser.add_argument('--output-plot', default='docs/assets/analysis/sensor_analysis.png',
                        help='Output path for plots')

    args = parser.parse_args()

    # Load results
    df = load_results(args.results_dir)
    if df is None:
        return

    # Print summary statistics
    print_summary_statistics(df)

    # Highlight boundaries
    highlight_boundaries(df)

    # Generate plots if requested
    if args.plot:
        plot_results(df, args.output_plot)
    else:
        print("\n" + "="*70)
        print("Tip: Use --plot to generate performance visualizations")
        print("="*70)

    print("\n" + "="*70)
    print("ANALYSIS COMPLETE")
    print("="*70)
    print(
        f"\nResults logged and analyzed across {len(df)} sensor configurations")
    print("Sensor performance quantified for systematic V&V workflows")


if __name__ == '__main__':
    main()
