"""
Analyze vehicle dynamics test results from parameter sweeps.

This script reads logged vehicle dynamics results and:
- Compares stability across configurations
- Identifies unsafe parameter combinations
- Plots stability boundaries
- Assesses downstream impact on autonomy
"""

import pandas as pd
import numpy as np
import argparse
import os


def _quantile_summary(series: pd.Series, label: str, q_low: float = 0.10, q_high: float = 0.90) -> str:
    """Format a robust, concentration-oriented range summary for a numeric series."""
    s = pd.to_numeric(series, errors='coerce').dropna()
    if len(s) == 0:
        return f"{label}: (no data)"
    ql = float(s.quantile(q_low))
    qh = float(s.quantile(q_high))
    q25 = float(s.quantile(0.25))
    q50 = float(s.quantile(0.50))
    q75 = float(s.quantile(0.75))
    return f"{label}: median={q50:.3g}, IQR=[{q25:.3g}, {q75:.3g}], p{int(q_low*100)}–p{int(q_high*100)}=[{ql:.3g}, {qh:.3g}] (n={len(s)})"


def _print_instability_concentration_by_value(df: pd.DataFrame, param: str, unstable_mask: pd.Series, top_k: int = 5):
    """Print instability concentration for a discrete sweep parameter (by value)."""
    if param not in df.columns:
        return
    tmp = df[[param]].copy()
    tmp['unstable'] = unstable_mask.astype(int)
    tmp = tmp.dropna(subset=[param])
    if len(tmp) == 0:
        return

    g = tmp.groupby(param).agg(total=('unstable', 'size'), unstable=('unstable', 'sum'))
    g['unstable_rate'] = (g['unstable'] / g['total']) * 100.0
    g = g.sort_values(['unstable_rate', 'unstable', 'total'], ascending=False)

    print(f"\nInstability concentration by `{param}` (sorted by instability rate):")
    shown = g.head(top_k)
    for val, row in shown.iterrows():
        print(f"  {param}={val}: {row['unstable']}/{row['total']} unstable ({row['unstable_rate']:.1f}%)")


def calibrate_steering_behavior(metrics_df: pd.DataFrame):
    """Calibrate under/normal/oversteer thresholds from observed yaw response.

    We classify steering behavior using a *response metric* rather than raw yaw rate:
      yaw_response = mean_yaw_rate / mean_abs_steer

    This makes understeer detectable: low yaw response despite steering input.
    Thresholds are learned from the dataset (using *stable cornering* configs only),
    so they remain meaningful across different test speeds/steer magnitudes.
    """
    df = metrics_df.copy()
    if 'yaw_response' not in df.columns:
        df['steering_behavior'] = df.get('steering_behavior', 'unknown')
        return df, None

    # Use stable cornering configs with real steering for calibration
    calib = df[
        (df.get('cornering_stable', True) == True) &
        (df.get('mean_abs_steer_cornering', 0) >= 0.15) &
        (df.get('mean_speed_kmh_cornering', 0) >= 5)
    ]

    if len(calib) < 5:
        # Fallback to global quantiles if too little stable data
        calib = df[df.get('mean_abs_steer_cornering', 0) >= 0.15]

    if len(calib) < 5:
        df['steering_behavior'] = df.get('steering_behavior', 'unknown')
        return df, None

    q_under = float(calib['yaw_response'].quantile(0.20))
    q_over = float(calib['yaw_response'].quantile(0.80))

    def classify(row):
        yr = row.get('yaw_response', np.nan)
        if pd.isna(yr):
            return 'unknown'
        if yr < q_under:
            return 'understeer'
        if yr > q_over:
            return 'oversteer'
        return 'normal'

    df['steering_behavior'] = df.apply(classify, axis=1)

    thresholds = {
        'yaw_response_q20_understeer': q_under,
        'yaw_response_q80_oversteer': q_over,
        'calibration_n': int(len(calib))
    }
    return df, thresholds


def load_results(results_dir='results/vehicle'):
    """Load results from CSV log files."""
    from pathlib import Path
    results_path = Path(results_dir)
    
    if not results_path.exists():
        print(f"Error: Directory not found: {results_dir}")
        print("Run vehicle dynamics tests first to generate results.")
        return None
    
    csv_files = list(results_path.glob('*.csv'))
    
    if not csv_files:
        print(f"Error: No CSV files found in {results_dir}")
        print("Run vehicle dynamics tests first to generate results.")
        return None
    
    # Load all CSV files and combine
    dfs = []
    for csv_file in csv_files:
        try:
            df = pd.read_csv(csv_file)
            # Extract parameters from filename if available
            filename = csv_file.stem
            parts = filename.split('_')
            for i, part in enumerate(parts):
                if part == 'mass' and i+1 < len(parts):
                    df['mass'] = float(parts[i+1])
                elif part == 'friction' and i+1 < len(parts):
                    df['tire_friction'] = float(parts[i+1])
                elif part == 'susp' and i+1 < len(parts):
                    df['suspension_stiffness'] = float(parts[i+1])
            dfs.append(df)
        except Exception as e:
            print(f"Warning: Could not load {csv_file.name}: {e}")
            continue
    
    if not dfs:
        return None
    
    combined_df = pd.concat(dfs, ignore_index=True)
    return combined_df


def compute_stability_metrics(df):
    """Compute stability metrics from vehicle state data.
    
    Note: Angular velocities in the data are in rad/s (converted from CARLA's deg/s).
    Reference yaw rate ranges:
      - Normal cornering: 0.2-0.5 rad/s (11-29 deg/s)
      - Aggressive cornering: 0.5-1.0 rad/s (29-57 deg/s)  
      - Loss of control: >1.5 rad/s (>86 deg/s)
    """
    results = []
    
    # Filter out summary rows that don't have time-series data
    # We identify time-series rows by the presence of 'timestamp' and 'location_x'
    # and summary rows might have different columns or just one row per config.
    
    # Group by configuration
    if 'mass' in df.columns:
        configs = df.groupby(['mass', 'tire_friction', 'suspension_stiffness'])
    else:
        # Single configuration
        configs = [(('default',), df)]
    
    for config, group in configs:
        # Remove rows that are just summary data (missing time-series columns)
        ts_group = group[group['rotation_roll'].notna()]
        
        if len(ts_group) < 5:  # Need at least some data points
            print(f"Warning: Configuration Mass={config[0]}kg, Friction={config[1]}, Susp={config[2]} has insufficient time-series data")
            result = {
                'mass': config[0] if isinstance(config[0], (int, float)) else 0,
                'tire_friction': config[1] if len(config) > 1 and isinstance(config[1], (int, float)) else 1.0,
                'suspension_stiffness': config[2] if len(config) > 2 and isinstance(config[2], (int, float)) else 10.0,
                'max_roll_braking': 0,
                'max_pitch_braking': 0,
                'max_roll_cornering': 0,
                'max_yaw_rate': 0,
                'mean_yaw_rate': 0,
                'braking_stable': False,
                'cornering_stable': False,
                'overall_stable': False,
                'steering_behavior': 'unknown'
            }
            results.append(result)
            continue

        # Braking stability (look at rows with brake applied)
        braking_data = ts_group[ts_group['brake'] > 0.1]
        if len(braking_data) == 0:
            # Fallback to first half if no brake info
            braking_data = ts_group.head(len(ts_group)//2)
        
        if len(braking_data) > 0:
            max_roll_braking = braking_data['rotation_roll'].abs().max()
            max_pitch_braking = braking_data['rotation_pitch'].abs().max()
            # Braking is unstable if excessive roll/pitch
            braking_stable = (max_roll_braking < 8) and (max_pitch_braking < 5)
        else:
            max_roll_braking = 0
            max_pitch_braking = 0
            braking_stable = True
        
        # Cornering stability (look at rows with steering applied)
        cornering_data = ts_group[ts_group['steer'].abs() > 0.1]
        if len(cornering_data) == 0:
            # Fallback to second half if no steer info
            cornering_data = ts_group.tail(len(ts_group)//2)
        
        if len(cornering_data) > 0:
            max_roll_cornering = cornering_data['rotation_roll'].abs().max()
            max_yaw_rate = cornering_data['angular_velocity_z'].abs().max()
            mean_yaw_rate = cornering_data['angular_velocity_z'].abs().mean()
            mean_abs_steer_cornering = cornering_data['steer'].abs().mean() if 'steer' in cornering_data.columns else np.nan
            mean_speed_kmh_cornering = cornering_data['speed_kmh'].mean() if 'speed_kmh' in cornering_data.columns else np.nan
            yaw_response = mean_yaw_rate / (mean_abs_steer_cornering + 1e-6) if not pd.isna(mean_abs_steer_cornering) else np.nan
            
            # STABILITY FIX: Include yaw rate in stability criteria
            # A car skidding/spinning out will have high yaw rate even if roll is low
            # Thresholds (with angular velocity now correctly in rad/s):
            #   - Normal cornering: 0.2-0.5 rad/s (11-29 deg/s)
            #   - Aggressive but controlled: 0.5-1.0 rad/s (29-57 deg/s)
            #   - Loss of control/skidding: >1.5 rad/s (>86 deg/s)
            cornering_stable = (max_roll_cornering < 20) and (max_yaw_rate < 1.5)
            # Steering behavior classification will be calibrated *after* we compute metrics for all configs
            steering_behavior = 'unknown'
        else:
            max_roll_cornering = 0
            max_yaw_rate = 0
            mean_yaw_rate = 0
            mean_abs_steer_cornering = np.nan
            mean_speed_kmh_cornering = np.nan
            yaw_response = np.nan
            cornering_stable = True
            steering_behavior = 'normal'
        
        result = {
            'mass': config[0] if isinstance(config[0], (int, float)) else 0,
            'tire_friction': config[1] if len(config) > 1 and isinstance(config[1], (int, float)) else 1.0,
            'suspension_stiffness': config[2] if len(config) > 2 and isinstance(config[2], (int, float)) else 10.0,
            'max_roll_braking': max_roll_braking,
            'max_pitch_braking': max_pitch_braking,
            'max_roll_cornering': max_roll_cornering,
            'max_yaw_rate': max_yaw_rate,
            'mean_yaw_rate': mean_yaw_rate,
            'mean_abs_steer_cornering': mean_abs_steer_cornering,
            'mean_speed_kmh_cornering': mean_speed_kmh_cornering,
            'yaw_response': yaw_response,
            'braking_stable': braking_stable,
            'cornering_stable': cornering_stable,
            'overall_stable': braking_stable and cornering_stable,
            'steering_behavior': steering_behavior
        }
        results.append(result)

    metrics_df = pd.DataFrame(results)
    metrics_df, thresholds = calibrate_steering_behavior(metrics_df)
    metrics_df.attrs['steering_thresholds'] = thresholds or {}
    return metrics_df


def print_summary_statistics(df):
    """Print summary statistics of vehicle dynamics results."""
    print("\n" + "="*70)
    print("VEHICLE DYNAMICS - SUMMARY STATISTICS")
    print("="*70)
    
    total_configs = len(df)
    stable_configs = df['overall_stable'].sum()
    unstable_configs = total_configs - stable_configs
    
    print(f"\nTotal Configurations Tested: {total_configs}")
    print(f"Stable: {stable_configs} ({100*stable_configs/total_configs:.1f}%)")
    print(f"Unstable: {unstable_configs} ({100*unstable_configs/total_configs:.1f}%)")
    
    print("\n" + "-"*70)
    print("PARAMETER RANGES TESTED")
    print("-"*70)
    print(f"Mass: {df['mass'].min():.0f}kg - {df['mass'].max():.0f}kg")
    print(f"Tire Friction: {df['tire_friction'].min():.2f} - {df['tire_friction'].max():.2f}")
    print(f"Suspension Stiffness: {df['suspension_stiffness'].min():.1f} - {df['suspension_stiffness'].max():.1f}")
    
    print("\n" + "-"*70)
    print("STABILITY METRICS")
    print("-"*70)
    print(f"Braking:")
    print(f"  Max Roll: {df['max_roll_braking'].max():.1f}°")
    print(f"  Max Pitch: {df['max_pitch_braking'].max():.1f}°")
    print(f"  Stable Configs: {df['braking_stable'].sum()}/{total_configs}")
    
    print(f"\nCornering:")
    print(f"  Max Roll: {df['max_roll_cornering'].max():.1f}°")
    print(f"  Max Yaw Rate: {df['max_yaw_rate'].max():.3f} rad/s")
    print(f"  Mean Yaw Rate: {df['mean_yaw_rate'].mean():.3f} rad/s")
    print(f"  Stable Configs: {df['cornering_stable'].sum()}/{total_configs}")
    
    print(f"\nSteering Behavior:")
    for behavior in ['normal', 'understeer', 'oversteer']:
        count = (df['steering_behavior'] == behavior).sum()
        print(f"  {behavior.capitalize()}: {count} ({100*count/total_configs:.1f}%)")

    thresholds = getattr(df, 'attrs', {}).get('steering_thresholds', {}) if hasattr(df, 'attrs') else {}
    if thresholds:
        print("\nSteering classification calibration (data-driven):")
        print(f"  yaw_response = mean_yaw_rate / mean_abs_steer")
        print(f"  Understeer if yaw_response < q20={thresholds.get('yaw_response_q20_understeer', float('nan')):.3g}")
        print(f"  Oversteer if yaw_response > q80={thresholds.get('yaw_response_q80_oversteer', float('nan')):.3g}")
        print(f"  Calibrated on n={thresholds.get('calibration_n', 0)} stable cornering configs")


def analyze_failure_patterns(df):
    """Identify parameter combinations that cause instability."""
    print("\n" + "="*70)
    print("INSTABILITY ANALYSIS")
    print("="*70)
    
    unstable = df[df['overall_stable'] == False]
    
    if len(unstable) == 0:
        print("\n✅ All configurations are stable!")
        return
    
    print(f"\nUnstable Configurations: {len(unstable)}/{len(df)}")
    
    print("\n" + "-"*70)
    print("FAILURE MODES")
    print("-"*70)
    
    braking_failures = df[df['braking_stable'] == False]
    cornering_failures = df[df['cornering_stable'] == False]
    
    print(f"Braking instability: {len(braking_failures)} configs")
    print(f"Cornering instability: {len(cornering_failures)} configs")
    
    print("\n" + "-"*70)
    print("CRITICAL PARAMETER RANGES")
    print("-"*70)
    
    if len(unstable) > 0:
        print("\nInstability-concentrated ranges (robust summaries; not full min–max):")
        print("  " + _quantile_summary(unstable['mass'], "Mass (kg)"))
        print("  " + _quantile_summary(unstable['tire_friction'], "Tire friction"))
        print("  " + _quantile_summary(unstable['suspension_stiffness'], "Suspension stiffness"))

        # Where instability concentrates (discrete sweep values)
        unstable_mask = (df['overall_stable'] == False)
        _print_instability_concentration_by_value(df, 'mass', unstable_mask)
        _print_instability_concentration_by_value(df, 'tire_friction', unstable_mask)
        _print_instability_concentration_by_value(df, 'suspension_stiffness', unstable_mask)

        if 'tire_friction' in df.columns and 'suspension_stiffness' in df.columns:
            combo = df[['tire_friction', 'suspension_stiffness']].copy()
            combo['unstable'] = unstable_mask.astype(int)
            combo = combo.dropna()
            if len(combo) > 0:
                g = combo.groupby(['tire_friction', 'suspension_stiffness']).agg(total=('unstable', 'size'), unstable=('unstable', 'sum'))
                g['unstable_rate'] = (g['unstable'] / g['total']) * 100.0
                g = g.sort_values(['unstable_rate', 'unstable', 'total'], ascending=False).head(5)
                print("\nTop friction×suspension combos by instability rate:")
                for (fr, su), row in g.iterrows():
                    print(f"  friction={fr}, susp={su}: {row['unstable']}/{row['total']} unstable ({row['unstable_rate']:.1f}%)")
        
        print("\n" + "-"*70)
        print("WORST CONFIGURATIONS")
        print("-"*70)

        # Clarify ranking criteria: severity score using normalized exceedance vs stability thresholds
        # Higher score => "worse" (more unstable / closer to loss of control).
        yaw_thresh = 1.5
        roll_corner_thresh = 20.0
        roll_brake_thresh = 8.0
        pitch_brake_thresh = 5.0

        unstable = unstable.copy()
        unstable['severity_score'] = (
            (unstable['max_yaw_rate'] / yaw_thresh) +
            (unstable['max_roll_cornering'] / roll_corner_thresh) +
            (unstable['max_roll_braking'] / roll_brake_thresh) +
            (unstable['max_pitch_braking'] / pitch_brake_thresh)
        )

        print("Ranking criteria:")
        print("  severity_score = (max_yaw_rate/1.5) + (max_roll_cornering/20) + (max_roll_braking/8) + (max_pitch_braking/5)")
        print("  (all angular terms in rad/s or degrees as shown; higher score is worse)")

        worst = unstable.sort_values(by=['severity_score', 'max_yaw_rate', 'max_roll_cornering'], ascending=False).head(3)
        for idx, row in worst.iterrows():
            print(f"\nMass={row['mass']:.0f}kg, Friction={row['tire_friction']:.2f}, Suspension={row['suspension_stiffness']:.1f}")
            print(f"  Severity score: {row['severity_score']:.2f}")
            print(f"  Cornering: max_yaw_rate={row['max_yaw_rate']:.3f} rad/s, max_roll={row['max_roll_cornering']:.1f}°")
            print(f"  Braking: max_roll={row['max_roll_braking']:.1f}°, max_pitch={row['max_pitch_braking']:.1f}°")
            print(f"  Steering behavior (yaw-response based): {row['steering_behavior']}")


def analyze_downstream_impact(df):
    """Analyze how vehicle dynamics affect autonomy performance."""
    print("\n" + "="*70)
    print("DOWNSTREAM IMPACT ON AUTONOMY")
    print("="*70)
    
    print("\nImpact on Controller:")
    unstable_count = (df['overall_stable'] == False).sum()
    print(f"  {unstable_count}/{len(df)} configs cause vehicle instability")
    print(f"  → Degrades controller tracking performance")
    print(f"  → May require reduced speed limits or conservative tuning")
    
    print("\nImpact on Planner:")
    understeer_count = (df['steering_behavior'] == 'understeer').sum()
    oversteer_count = (df['steering_behavior'] == 'oversteer').sum()
    
    if understeer_count > 0:
        print(f"  {understeer_count} configs exhibit understeer")
        print(f"  → Vehicle doesn't turn as expected")
        print(f"  → Planner must account for wider turn radius")
    
    if oversteer_count > 0:
        print(f"  {oversteer_count} configs exhibit oversteer")
        print(f"  → Vehicle turns more sharply than expected")
        print(f"  → Risk of spin-out in emergency maneuvers")
    
    print("\nBraking Performance:")
    high_roll_braking = df[df['max_roll_braking'] > 5]
    if len(high_roll_braking) > 0:
        print(f"  {len(high_roll_braking)} configs have excessive roll during braking")
        print(f"  → Affects passenger comfort and sensor stability")
    
    print("\n✅ Safe Operating Envelope:")
    safe = df[df['overall_stable'] == True]
    if len(safe) > 0:
        print(f"  {len(safe)}/{len(df)} configurations meet stability criteria")
        print(f"  Recommended mass: {safe['mass'].min():.0f} - {safe['mass'].max():.0f} kg")
        print(f"  Recommended friction: {safe['tire_friction'].min():.2f} - {safe['tire_friction'].max():.2f}")
        print(f"  Recommended suspension: {safe['suspension_stiffness'].min():.1f} - {safe['suspension_stiffness'].max():.1f}")


def plot_results(df, output_path='docs/assets/analysis/vehicle_stability_analysis.png'):
    """Plot stability boundaries and performance metrics."""
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("\nNote: matplotlib not installed. Skipping plot generation.")
        return
    
    print("\n" + "="*70)
    print("GENERATING STABILITY PLOTS")
    print("="*70)
    
    # Ensure output directory exists
    from pathlib import Path
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(14, 10))
    
    # Plot 1: Stability by Mass
    if len(df['mass'].unique()) > 1:
        stable_by_mass = df.groupby('mass')['overall_stable'].mean() * 100
        ax1.bar(range(len(stable_by_mass)), stable_by_mass.values, color='steelblue', alpha=0.7)
        ax1.set_xticks(range(len(stable_by_mass)))
        ax1.set_xticklabels([f'{int(m)}' for m in stable_by_mass.index])
        ax1.set_xlabel('Mass (kg)', fontsize=11)
        ax1.set_ylabel('Stability Rate (%)', fontsize=11)
        ax1.set_title('Stability vs Vehicle Mass', fontsize=12, fontweight='bold')
        ax1.axhline(y=80, color='r', linestyle='--', alpha=0.5)
        ax1.grid(True, alpha=0.3, axis='y')
    
    # Plot 2: Roll Angles
    stable = df[df['overall_stable'] == True]
    unstable = df[df['overall_stable'] == False]
    
    ax2.scatter(stable['max_roll_braking'], stable['max_roll_cornering'], 
                c='green', marker='o', s=100, alpha=0.6, label='Stable')
    ax2.scatter(unstable['max_roll_braking'], unstable['max_roll_cornering'],
                c='red', marker='x', s=100, alpha=0.8, label='Unstable')
    ax2.set_xlabel('Max Roll - Braking (°)', fontsize=11)
    ax2.set_ylabel('Max Roll - Cornering (°)', fontsize=11)
    ax2.set_title('Stability Map: Roll Angles', fontsize=12, fontweight='bold')
    ax2.axhline(y=25, color='orange', linestyle='--', alpha=0.5, label='Cornering limit')
    ax2.axvline(x=10, color='orange', linestyle='--', alpha=0.5, label='Braking limit')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    
    # Plot 3: Friction vs Suspension Heatmap
    if len(df['tire_friction'].unique()) > 1 and len(df['suspension_stiffness'].unique()) > 1:
        pivot = df.pivot_table(
            values='overall_stable',
            index='suspension_stiffness',
            columns='tire_friction',
            aggfunc='mean'
        ) * 100
        
        im = ax3.imshow(pivot.values, cmap='RdYlGn', aspect='auto', vmin=0, vmax=100)
        ax3.set_xticks(range(len(pivot.columns)))
        ax3.set_yticks(range(len(pivot.index)))
        ax3.set_xticklabels([f'{x:.2f}' for x in pivot.columns])
        ax3.set_yticklabels([f'{x:.1f}' for x in pivot.index])
        ax3.set_xlabel('Tire Friction', fontsize=11)
        ax3.set_ylabel('Suspension Stiffness', fontsize=11)
        ax3.set_title('Stability Heatmap', fontsize=12, fontweight='bold')
        plt.colorbar(im, ax=ax3, label='Stability Rate (%)')
    
    # Plot 4: Steering Behavior Distribution
    behavior_counts = df['steering_behavior'].value_counts()
    colors = {'normal': 'green', 'understeer': 'orange', 'oversteer': 'red'}
    ax4.pie(behavior_counts.values, labels=behavior_counts.index, autopct='%1.1f%%',
            colors=[colors.get(b, 'gray') for b in behavior_counts.index])
    ax4.set_title('Steering Behavior Distribution', fontsize=12, fontweight='bold')
    
    plt.tight_layout()
    plt.savefig(str(output_path), dpi=150, bbox_inches='tight')
    print(f"\n✅ Plots saved to: {output_path}")
    
    try:
        plt.show()
    except:
        pass


def main():
    parser = argparse.ArgumentParser(description='Analyze vehicle dynamics results')
    parser.add_argument('--results-dir', default='results/vehicle',
                       help='Directory containing results')
    parser.add_argument('--plot', action='store_true',
                       help='Generate stability plots')
    parser.add_argument('--output-plot', default='docs/assets/analysis/vehicle_stability_analysis.png',
                       help='Output path for plots')
    
    args = parser.parse_args()
    
    # Load raw data
    raw_df = load_results(args.results_dir)
    if raw_df is None:
        return
    
    # Compute stability metrics
    print("Computing stability metrics from vehicle state data...")
    metrics_df = compute_stability_metrics(raw_df)
    
    if len(metrics_df) == 0:
        print("Error: No valid configurations found in data")
        return
    
    # Print analysis
    print_summary_statistics(metrics_df)
    analyze_failure_patterns(metrics_df)
    analyze_downstream_impact(metrics_df)
    
    # Generate plots if requested
    if args.plot:
        plot_results(metrics_df, args.output_plot)
    else:
        print("\n" + "="*70)
        print("Tip: Use --plot to generate stability visualizations")
        print("="*70)
    
    print("\n" + "="*70)
    print("ANALYSIS COMPLETE")
    print("="*70)
    print(f"\nResults analyzed across {len(metrics_df)} vehicle configurations")
    print("Stability metrics quantified for V&V workflows")


if __name__ == '__main__':
    main()
