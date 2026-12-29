"""Graph saving on platforms that spawn the editor process."""

from multiprocessing.reduction import ForkingPickler
from types import SimpleNamespace
from unittest import mock


def test_save_does_not_pickle_log_handle(mavexplorer, monkeypatch, tmp_path):
    mx = mavexplorer
    graph = mx.GraphDefinition('Roll', 'ATT.Roll', '', ['ATT.Roll'], None)
    with (tmp_path / 'flight.log').open('w') as log:
        state = SimpleNamespace(last_graph=graph, child_pipe_send_console=None, child_pipe_send_graph=None,
                                status=SimpleNamespace(msgs={'__MAV__': SimpleNamespace(filehandle=log)}))
        monkeypatch.setattr(mx, 'mestate', state, raising=False)
        with mock.patch.object(mx.multiproc, 'Process') as process:
            mx.cmd_save([])
            process.return_value.start.assert_called_once_with()
            ForkingPickler.dumps(process.call_args.kwargs['args'])


def test_editor_tests_expressions_against_parent_log(mavexplorer, monkeypatch):
    mx = mavexplorer
    state = mx.MEState.__new__(mx.MEState)
    state.status = SimpleNamespace(msgs={'ATT': SimpleNamespace(Roll=1.5)})
    state.input_queue = mock.Mock()
    state.console = mock.Mock()
    state.parent_pipe_recv_graph = mock.Mock()
    sender = mock.Mock()
    monkeypatch.setattr(mx, 'pipe_graph_input', sender, raising=False)
    graph = SimpleNamespace(expressions=[None, 'BAD.Roll', 'ATT.Roll', 'ATT.Roll:2'])
    mx.save_callback('test', graph)
    sender.send.assert_called_once_with(graph.expressions)
    state.parent_pipe_recv_graph.recv.side_effect = [graph.expressions, ['BAD.Roll'], EOFError()]
    state.pipeRecvGraph()
    state.input_queue.put.assert_called_once_with('graph ATT.Roll')
    state.console.writeln.assert_called_once_with('Invalid graph expressions')
