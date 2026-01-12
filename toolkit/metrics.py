"""
Centralized metrics computation and pass/fail logic.
"""

from collections import defaultdict


class MetricsCollector:
    """Collects and evaluates metrics across simulation runs."""
    
    def __init__(self):
        self.metrics = defaultdict(list)
        self.events = []
    
    def record_event(self, event_type, data):
        """Record an event (collision, lane invasion, etc.).
        
        Args:
            event_type: Type of event (e.g., 'collision', 'lane_invasion')
            data: Event data dictionary
        """
        event = {
            'type': event_type,
            'timestamp': data.get('timestamp', 0),
            'data': data
        }
        self.events.append(event)
        self.metrics[event_type].append(data)
    
    def get_count(self, event_type):
        """Get count of events of a given type."""
        return len(self.metrics.get(event_type, []))
    
    def get_all_events(self, event_type):
        """Get all events of a given type."""
        return self.metrics.get(event_type, [])
    
    def evaluate_pass_fail(self, thresholds):
        """Evaluate pass/fail based on thresholds.
        
        Args:
            thresholds: Dict of {metric_name: max_value}
        
        Returns:
            dict with 'passed' bool and 'reasons' list
        """
        result = {
            'passed': True,
            'reasons': []
        }
        
        for metric, max_value in thresholds.items():
            count = self.get_count(metric)
            if count > max_value:
                result['passed'] = False
                result['reasons'].append(
                    f"{metric}: {count} exceeds threshold {max_value}"
                )
        
        return result
    
    def get_summary(self):
        """Get summary of all metrics."""
        summary = {}
        for event_type, events in self.metrics.items():
            summary[event_type] = len(events)
        return summary
    
    def clear(self):
        """Clear all collected metrics."""
        self.metrics.clear()
        self.events.clear()
