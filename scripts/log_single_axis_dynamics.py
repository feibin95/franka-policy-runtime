"""Log a 1 kg mass as it accelerates, coasts, slows down and reverses."""

from pathlib import Path

from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics


def main():
    model = SingleAxisDynamics()
    output = Path(__file__).resolve().parents[1] / 'artifacts' / 'single-axis-dynamics.log'
    output.parent.mkdir(exist_ok=True)
    step_count = 0
    with output.open('w', encoding='utf-8') as trace:
        trace.write('sim_time_s force_N position_m velocity_m_per_s\n')
        trace.write('0.00 0.0 0.0000 0.0000\n')
        for force, steps in [(1.0, 100), (0.0, 50), (-1.0, 200)]:
            model.set_force(force)
            for _ in range(steps):
                model.step()
                step_count += 1
                position, velocity = model.get_state()
                trace.write(f'{step_count * model.DT_SECONDS:.2f} {model.force:.1f} '
                            f'{position:.4f} {velocity:.4f}\n')
    print(output)


if __name__ == '__main__':
    main()
