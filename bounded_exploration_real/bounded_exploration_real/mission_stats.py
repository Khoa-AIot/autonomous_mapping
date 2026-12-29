"""Mission statistics written next to the saved map (<map>_status.json).

Keeps every stuck event (when, where, which goal, how it was handled, result)
and goal counters, so a test run can be analysed afterwards even if the
mission ended early or crashed (the file is rewritten periodically).
"""

import json
import os
import time
from datetime import datetime, timezone


def _iso(ts):
    return datetime.fromtimestamp(ts, timezone.utc).isoformat(timespec='seconds')


class MissionStats:
    def __init__(self, clock=time.time):
        self.clock = clock
        self.started = clock()
        self.events = []
        self.current = None
        self.goals_sent = 0
        self.goal_results = {'succeeded': 0, 'aborted': 0, 'canceled': 0}
        self._seen_goal_ids = set()

    # ---- stuck events ---------------------------------------------------
    def start_event(self, pose=None, goal=None, gap=None):
        if self.current is not None:
            self.end_event('superseded')
        self.current = {
            'index': len(self.events) + 1,
            'start': _iso(self.clock()),
            '_t0': self.clock(),
            'pose': None if pose is None else [round(v, 3) for v in pose],
            'goal': None if goal is None else [round(v, 3) for v in goal],
            'gap_start_m': None if gap is None else round(gap, 3),
            'methods': [],
            'result': None,
            'duration_s': None,
        }
        return self.current['index']

    def add_method(self, method, outcome=None):
        if self.current is not None:
            self.current['methods'].append(method if outcome is None else f'{method}:{outcome}')

    def end_event(self, result, gap=None):
        if self.current is None:
            return
        event = self.current
        event['result'] = result
        event['duration_s'] = round(self.clock() - event.pop('_t0'), 1)
        if gap is not None:
            event['gap_end_m'] = round(gap, 3)
        self.events.append(event)
        self.current = None

    # ---- goals ----------------------------------------------------------
    def goal_sent(self):
        self.goals_sent += 1

    def goal_finished(self, goal_id, status_name):
        if goal_id in self._seen_goal_ids or status_name not in self.goal_results:
            return
        self._seen_goal_ids.add(goal_id)
        self.goal_results[status_name] += 1

    # ---- output ---------------------------------------------------------
    def summary(self, mission_id, state, detail, path_length_m=None):
        results = {}
        for event in self.events:
            results[event['result']] = results.get(event['result'], 0) + 1
        open_event = None
        if self.current is not None:
            open_event = {k: v for k, v in self.current.items() if k != '_t0'}
        return {
            'mission_id': mission_id,
            'start': _iso(self.started),
            'updated': _iso(self.clock()),
            'elapsed_s': round(self.clock() - self.started, 1),
            'state': state,
            'detail': detail,
            'path_length_m': None if path_length_m is None else round(path_length_m, 1),
            'stuck_events': len(self.events) + (1 if open_event else 0),
            'stuck_results': results,
            'goals': {'sent': self.goals_sent, **self.goal_results},
            'events': self.events + ([open_event] if open_event else []),
        }

    def write(self, path, mission_id, state, detail, path_length_m=None):
        """Atomic write (tmp + rename) so a crash never leaves half a file."""
        data = self.summary(mission_id, state, detail, path_length_m)
        tmp = f'{path}.tmp'
        with open(tmp, 'w', encoding='utf-8') as stream:
            json.dump(data, stream, ensure_ascii=False, indent=2)
        os.replace(tmp, path)
        return data
