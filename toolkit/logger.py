"""
Centralized logging for simulation results.

Handles CSV and JSON output for all projects.
"""

import csv
import json
import os
import numpy as np
from datetime import datetime
from pathlib import Path


class NumpyEncoder(json.JSONEncoder):
    """Custom JSON encoder for NumPy types."""
    def default(self, obj):
        if isinstance(obj, (np.int_, np.intc, np.intp, np.int8,
                            np.int16, np.int32, np.int64, np.uint8,
                            np.uint16, np.uint32, np.uint64)):
            return int(obj)
        elif isinstance(obj, (np.float16, np.float32, np.float64)):
            return float(obj)
        elif isinstance(obj, (np.ndarray,)):
            return obj.tolist()
        elif isinstance(obj, (np.bool_)):
            return bool(obj)
        return super(NumpyEncoder, self).default(obj)


class ResultLogger:
    """Centralized result logging."""
    
    def __init__(self, output_dir='results'):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
    
    def save_json(self, data, filename, subdir=None):
        """Save data as JSON file.
        
        Args:
            data: Dictionary to save
            filename: Output filename
            subdir: Optional subdirectory
        """
        if subdir:
            output_path = self.output_dir / subdir
            output_path.mkdir(parents=True, exist_ok=True)
        else:
            output_path = self.output_dir
        
        filepath = output_path / filename
        with open(filepath, 'w') as f:
            json.dump(data, f, indent=2, cls=NumpyEncoder)
        
        return str(filepath)
    
    def append_csv(self, data, filename, subdir=None):
        """Append data to CSV log file.
        
        Args:
            data: Dictionary with data to log
            filename: CSV filename
            subdir: Optional subdirectory
        """
        if subdir:
            output_path = self.output_dir / subdir
            output_path.mkdir(parents=True, exist_ok=True)
        else:
            output_path = self.output_dir
        
        filepath = output_path / filename
        file_exists = filepath.exists()
        
        with open(filepath, 'a', newline='') as f:
            if data:
                fieldnames = data.keys()
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                if not file_exists:
                    writer.writeheader()
                writer.writerow(data)
        
        return str(filepath)
    
    def save_csv_batch(self, data_list, filename, subdir=None):
        """Save multiple rows to CSV.
        
        Args:
            data_list: List of dictionaries
            filename: CSV filename
            subdir: Optional subdirectory
        """
        if not data_list:
            return None
        
        if subdir:
            output_path = self.output_dir / subdir
            output_path.mkdir(parents=True, exist_ok=True)
        else:
            output_path = self.output_dir
        
        filepath = output_path / filename
        
        with open(filepath, 'w', newline='') as f:
            fieldnames = data_list[0].keys()
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(data_list)
        
        return str(filepath)
