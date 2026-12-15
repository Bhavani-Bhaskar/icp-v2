"""Animate bundled or custom ICP trajectories at a requested speed."""

import argparse
import csv
from pathlib import Path
import sys

import numpy as np

from .paths import bundled_trajectory


def load_trajectory(csv_path):
    """Load timestamps and XY positions from a LocBench trajectory CSV."""
    with Path(csv_path).open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f'No trajectory samples found in {csv_path}')
    return (
        np.asarray([float(row['stamp']) for row in rows]),
        np.asarray([float(row['x']) for row in rows]),
        np.asarray([float(row['y']) for row in rows]),
    )


def view_file(csv_path, speed=1.0, interval_ms=50, gif=None):
    """Draw a saved ICP path progressively using recorded timestamps."""
    if speed <= 0:
        raise ValueError('Playback speed must be positive')
    if gif:
        import matplotlib

        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    stamps, x_positions, y_positions = load_trajectory(csv_path)
    figure, axes = plt.subplots(figsize=(15, 8.5))
    trajectory_line, = axes.plot([], [], color='tab:blue', linewidth=2)
    axes.set(
        xlabel='x (m)',
        ylabel='y (m)',
        title='ICP trajectory playback',
    )
    axes.set_aspect('equal', adjustable='box')
    axes.grid(True)

    margin = max(2.0, 0.06 * max(np.ptp(x_positions), np.ptp(y_positions)))
    axes.set_xlim(float(x_positions.min() - margin), float(x_positions.max() + margin))
    axes.set_ylim(float(y_positions.min() - margin), float(y_positions.max() + margin))
    figure.tight_layout()

    if not gif:
        try:
            window = plt.get_current_fig_manager().window
            if hasattr(window, 'showMaximized'):
                window.showMaximized()
            elif hasattr(window, 'attributes'):
                window.attributes('-zoomed', True)
        except Exception:
            pass

    start = stamps[0]

    def update(frame):
        elapsed = frame * interval_ms * 0.001 * speed
        count = min(
            len(stamps),
            int(np.searchsorted(stamps, start + elapsed, side='right')),
        )
        trajectory_line.set_data(x_positions[:count], y_positions[:count])
        axes.set_title(
            f'ICP trajectory | {elapsed:.1f}s | '
            f'{count}/{len(stamps)} points | {speed:g}x'
        )
        return trajectory_line,

    frame_count = max(
        1,
        int(np.ceil((stamps[-1] - start) / (interval_ms * 0.001 * speed))) + 1,
    )
    animation = FuncAnimation(
        figure,
        update,
        frames=frame_count if gif else None,
        interval=interval_ms,
        cache_frame_data=False,
    )
    if gif:
        animation.save(gif, writer=PillowWriter(fps=1000 / interval_ms))
        plt.close(figure)
    else:
        plt.show()
    return animation


def main(argv=None):
    """Parse playback arguments while safely ignoring appended ROS arguments."""
    argv = sys.argv[1:] if argv is None else argv
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]

    parser = argparse.ArgumentParser(description='Growing 2D ICP trajectory viewer')
    parser.add_argument('--dataset', choices=('1', '2'), default='1')
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--trajectory', help='Optional custom trajectory.csv')
    parser.add_argument('--gif', help='Save a GIF instead of opening a window')
    args = parser.parse_args(argv)
    if args.speed <= 0:
        parser.error('--speed must be positive')
    trajectory = Path(args.trajectory) if args.trajectory else bundled_trajectory(args.dataset)
    if not trajectory.is_file():
        parser.error(f'Trajectory file is missing: {trajectory}')
    view_file(trajectory, speed=args.speed, gif=args.gif)


if __name__ == '__main__':
    main()
