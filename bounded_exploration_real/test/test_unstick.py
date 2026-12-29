import time
from types import SimpleNamespace

from action_msgs.msg import GoalStatus

from bounded_exploration_real.mission import ExplorationMission


def fake(stage, result):
    calls = []
    m = SimpleNamespace(
        unstick_stage=stage, spin_result=result, spin_goal=None,
        spin_started_at=time.monotonic(),
        get_parameter=lambda name: SimpleNamespace(value=False if name == 'escape_enabled' else 60.0),
        start_escape=lambda: calls.append('escape'),
        get_logger=lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None),
        send_unstick_action=lambda kind: calls.append(kind),
        finish_unstick=lambda: calls.append('finish'),
        stats=SimpleNamespace(add_method=lambda *a: None, end_event=lambda *a: None),
        stuck_spins_done=1)
    return m, calls


def run(stage, result):
    m, calls = fake(stage, result)
    ExplorationMission.tick_unsticking(m)
    return m.unstick_stage, calls


def test_spin_ok_rearms():
    assert run('spin', GoalStatus.STATUS_SUCCEEDED) == ('spin', ['finish'])


def test_spin_aborted_backs_up_then_spins_again_then_rearms():
    assert run('spin', GoalStatus.STATUS_ABORTED) == ('backup', ['backup'])
    assert run('backup', GoalStatus.STATUS_SUCCEEDED) == ('spin_again', ['spin'])
    assert run('backup', GoalStatus.STATUS_ABORTED) == ('spin_again', ['spin'])
    assert run('spin_again', GoalStatus.STATUS_ABORTED) == ('spin_again', ['finish'])


def test_spin_aborted_with_escape_enabled_starts_escape():
    m, calls = fake('spin', GoalStatus.STATUS_ABORTED)
    m.get_parameter = lambda name: SimpleNamespace(value=True if name == 'escape_enabled' else 60.0)
    ExplorationMission.tick_unsticking(m)
    assert calls == ['escape']


def test_waits_while_running():
    assert run('spin', None) == ('spin', [])


def test_escape_failure_continues_when_not_stopping():
    calls = []
    m = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=False),
        get_logger=lambda: SimpleNamespace(warning=lambda *_: None, error=lambda *_: None),
        block_last_goal=lambda: calls.append('block'),
        stats=SimpleNamespace(end_event=lambda r: calls.append(r)),
        finish_unstick=lambda: calls.append('rearm'),
        stop_navigation=lambda: calls.append('stop'),
        report=lambda *a: calls.append('report'))
    ExplorationMission.escape_failed(m, 'escape_timeout', 'time limit reached')
    assert calls == ['block', 'escape_timeout', 'rearm']
