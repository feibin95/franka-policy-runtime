"""Test the actual RPent Toolkit boundary without a model, ROS, or robot."""

from tempfile import TemporaryDirectory
from unittest.mock import Mock

from rpent.dashboard.events import NullDashboardEventSink
from rpent.utils.logging import init_output_dir

from rpent_planner import AxisToolkit


def main():
    with TemporaryDirectory() as directory:
        init_output_dir(directory)
        events = NullDashboardEventSink()
        for value in [float('nan'), float('inf'), float('-inf'), -0.001, 10.001, True, '3']:
            execute = Mock()
            toolkit = AxisToolkit(events, execute, Mock())
            assert {t.name for t in toolkit.list_tools()} == {'move_to', 'finish'}
            result = toolkit.execute_tool('move_to', {'position_m': value})
            assert result.is_error, value
            execute.assert_not_called()
        execute = Mock(return_value={'status': 'failed', 'reason': 'execution unknown'})
        toolkit = AxisToolkit(events, execute, Mock())
        assert toolkit.execute_tool('move_to', {'position_m': 1}).is_error
        assert toolkit.execute_tool('move_to', {'position_m': 2}).is_error
        execute.assert_called_once_with(1.0)
        print('PASS real RPent dispatch, invalid arguments and failed-move latch')


if __name__ == '__main__':
    main()
