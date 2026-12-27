#!/usr/bin/env python3
"""Replay a fixed route for regression testing without RPent or a model account."""

from functools import partial
from math import isfinite

from run_demo import demo_parser, run_demo


def replay(node, goals):
    for index, target in enumerate(goals, 1):
        result = node.move_to(target, timeout_s=90.0)
        if result['status'] != 'succeeded':
            print(f"子任务 {index} 失败，{result['reason']}", flush=True)
            return 1
        actual = result['actual_m']
        measured = f'{actual:.5f} m' if actual is not None else '未知'
        print(f"子任务 {index} 完成，目标 {target:g} m，实测 {measured}，"
              f"执行目标 {result['goal_id']}", flush=True)
    return 0 if node.finish_task() else 1


def main():
    parser = demo_parser(__doc__)
    parser.set_defaults(system0='ros2_control')
    parser.add_argument('--goals', type=float, nargs='+', required=True, metavar='METRES',
                        help='Ordered absolute positions for this regression run')
    args = parser.parse_args()
    if not all(isfinite(target) for target in args.goals):
        parser.error('goals must be finite')
    return run_demo(parser, args, partial(replay, goals=args.goals))


if __name__ == '__main__':
    raise SystemExit(main())
