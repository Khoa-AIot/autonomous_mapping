import json

from bounded_exploration_real.mission_stats import MissionStats


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def test_events_and_counters(tmp_path):
    clock = Clock()
    st = MissionStats(clock)
    st.goal_sent()
    st.goal_sent()
    st.goal_finished(b'a', 'succeeded')
    st.goal_finished(b'a', 'succeeded')       # same goal id counted once
    st.goal_finished(b'b', 'aborted')
    st.start_event((1.0, 2.0, 0.5), (3.0, 4.0), 0.07)
    st.add_method('skip_pivot')
    st.add_method('escape')
    clock.t += 8.5
    st.end_event('escape_free', 0.2)
    st.start_event((5.0, 5.0, 0.0), None, None)      # still open when written
    path = tmp_path / 'm_status.json'
    st.write(str(path), 'abc', 'exploring', '', path_length_m=12.34)
    data = json.loads(path.read_text())
    assert data['mission_id'] == 'abc' and data['state'] == 'exploring'
    assert data['goals'] == {'sent': 2, 'succeeded': 1, 'aborted': 1, 'canceled': 0}
    assert data['stuck_events'] == 2
    assert data['stuck_results'] == {'escape_free': 1}
    first = data['events'][0]
    assert first['methods'] == ['skip_pivot', 'escape'] and first['duration_s'] == 8.5
    assert first['gap_start_m'] == 0.07 and first['gap_end_m'] == 0.2
    assert data['events'][1]['result'] is None and data['path_length_m'] == 12.3
    assert not (tmp_path / 'm_status.json.tmp').exists()
