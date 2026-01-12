"""
Generic execution loop for simulation runs.

Handles config loading, parameter sweeps, and result collection.
"""

import yaml
import time
from pathlib import Path
from toolkit.logger import ResultLogger
from toolkit.metrics import MetricsCollector


class SimulationRunner:
    """Generic simulation runner."""
    
    def __init__(self, config_path, output_dir='results'):
        self.config = self.load_config(config_path)
        self.logger = ResultLogger(output_dir)
        self.metrics = MetricsCollector()
    
    @staticmethod
    def load_config(config_path):
        """Load YAML configuration file.
        
        Args:
            config_path: Path to YAML config file
        
        Returns:
            Dictionary with configuration
        """
        with open(config_path, 'r') as f:
            return yaml.safe_load(f)
    
    def run_single(self, project_func, **kwargs):
        """Run a single simulation.
        
        Args:
            project_func: Function to run (from project module)
            **kwargs: Additional arguments to pass to project function
        
        Returns:
            Results dictionary
        """
        # Merge config with kwargs
        run_config = {**self.config, **kwargs}
        
        # Run the project function
        results = project_func(run_config, self.metrics, self.logger)
        
        return results
    
    def run_sweep(self, project_func, sweep_params):
        """Run parameter sweep.
        
        Args:
            project_func: Function to run
            sweep_params: Dict of {param_name: [values]}
        
        Returns:
            List of results
        """
        results = []
        
        # Generate all combinations
        import itertools
        param_names = list(sweep_params.keys())
        param_values = list(sweep_params.values())
        
        total_runs = 1
        for values in param_values:
            total_runs *= len(values)
        
        print(f"Running parameter sweep: {total_runs} configurations")
        
        run_count = 0
        for combination in itertools.product(*param_values):
            run_count += 1
            sweep_config = dict(zip(param_names, combination))
            
            print(f"\n[{run_count}/{total_runs}] Testing: {sweep_config}")
            
            # Clear metrics for new run
            self.metrics.clear()
            
            # Run with sweep parameters
            result = self.run_single(project_func, **sweep_config)
            result.update(sweep_config)
            results.append(result)
            
            # Log result
            self.logger.append_csv(result, 'sweep_results.csv', 
                                 subdir=self.config.get('output_dir', ''))
        
        return results
    
    def evaluate_results(self, thresholds=None):
        """Evaluate results against thresholds.
        
        Args:
            thresholds: Optional dict of thresholds (uses config if not provided)
        
        Returns:
            Evaluation result
        """
        if thresholds is None:
            thresholds = {
                'lane_invasions': self.config.get('max_lane_invasions', 3),
                'collisions': self.config.get('max_collisions', 2)
            }
        
        return self.metrics.evaluate_pass_fail(thresholds)
