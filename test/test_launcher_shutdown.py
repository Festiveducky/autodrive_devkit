"""Repeated Stop requests must not interrupt reaping or lose child ownership."""
import signal
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from autodrive_roboracer import racing_manager


@pytest.mark.parametrize('cleanup_wait', [False, True])
def test_manager_forwards_stop_only_once_even_during_cleanup(tmp_path, monkeypatch, cleanup_wait):
    state = tmp_path/'diagnostics/launcher_state.json'
    monkeypatch.setattr(racing_manager, 'STATE', state)
    monkeypatch.setattr(racing_manager, 'BASE', tmp_path)
    monkeypatch.setattr(racing_manager, 'active', lambda: None)
    monkeypatch.setattr(racing_manager, 'command', lambda *a, **kw: ['test_child'])
    monkeypatch.setattr(racing_manager, 'token', lambda pid: 'test')
    monkeypatch.setattr('sys.argv', ['racing_manager', 'plan'])
    handlers = {}
    monkeypatch.setattr(signal, 'signal', lambda name, callback: handlers.update({name: callback}))
    child = Mock()
    child.poll.return_value = None
    waits = []

    def wait(**kwargs):
        waits.append(kwargs)
        if len(waits) == 1:
            handlers[signal.SIGINT](signal.SIGINT, None)
            handlers[signal.SIGINT](signal.SIGINT, None)
            if cleanup_wait:
                raise RuntimeError('simulated wait interruption')
        child.poll.return_value = -2
        return -2

    child.wait.side_effect = wait
    monkeypatch.setattr(racing_manager.subprocess, 'Popen', lambda *a, **kw: child)
    if cleanup_wait:
        with pytest.raises(RuntimeError, match='simulated wait interruption'):
            racing_manager.main()
    else:
        racing_manager.main()
    child.send_signal.assert_called_once_with(signal.SIGINT)
    assert not state.exists() and not state.with_suffix('.lock').exists()


def test_interrupted_stop_retains_child_handle_until_reaped():
    from autodrive_roboracer.race_session_node import RaceSession
    child, log = Mock(), Mock()
    child.pid = 123456
    child.poll.return_value = None
    child.wait.side_effect = KeyboardInterrupt
    node = SimpleNamespace(children=dict(bridge=(child, log)))
    with patch('autodrive_roboracer.race_session_node.os.killpg'):
        with pytest.raises(KeyboardInterrupt):
            RaceSession.stop(node, 'bridge')
        assert 'bridge' in node.children
        log.close.assert_not_called()

        def exit_child(**kwargs):
            child.poll.return_value = 0
            return 0

        child.wait.side_effect = exit_child
        RaceSession.stop(node, 'bridge')
    assert not node.children
    log.close.assert_called_once()


def test_close_attempts_all_children_after_one_cleanup_error():
    from autodrive_roboracer.race_session_node import RaceSession
    order = []

    def stop(key):
        order.append(key)
        if key == 'frontend':
            raise RuntimeError('synthetic cleanup failure')

    node = SimpleNamespace(children=dict(bridge=(), frontend=()), stop=stop, events=Mock(), evaluation=Mock())
    with pytest.raises(RuntimeError, match='Child cleanup failed'):
        RaceSession.close(node)
    assert order == ['frontend', 'bridge']
    node.events.close.assert_called_once()
    node.evaluation.close.assert_called_once()
