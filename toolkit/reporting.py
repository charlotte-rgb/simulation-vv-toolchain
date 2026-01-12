"""
Reporting and visualization utilities.
"""

import pandas as pd
from pathlib import Path


def load_results_csv(csv_path):
    """Load results from CSV file.
    
    Args:
        csv_path: Path to CSV file
    
    Returns:
        DataFrame with results
    """
    return pd.read_csv(csv_path)


def generate_summary_stats(df):
    """Generate summary statistics from results DataFrame.
    
    Args:
        df: DataFrame with results
    
    Returns:
        Dictionary with summary statistics
    """
    summary = {
        'total_runs': len(df),
        'columns': list(df.columns),
        'numeric_stats': {}
    }
    
    # Compute stats for numeric columns
    numeric_cols = df.select_dtypes(include=['number']).columns
    for col in numeric_cols:
        summary['numeric_stats'][col] = {
            'mean': float(df[col].mean()),
            'std': float(df[col].std()),
            'min': float(df[col].min()),
            'max': float(df[col].max())
        }
    
    return summary


def print_summary(summary):
    """Print summary statistics.
    
    Args:
        summary: Summary dictionary from generate_summary_stats
    """
    print(f"\nTotal Runs: {summary['total_runs']}")
    print("\nNumeric Statistics:")
    for col, stats in summary['numeric_stats'].items():
        print(f"  {col}:")
        print(f"    Mean: {stats['mean']:.3f}")
        print(f"    Std:  {stats['std']:.3f}")
        print(f"    Range: [{stats['min']:.3f}, {stats['max']:.3f}]")
