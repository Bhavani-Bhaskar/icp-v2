"""Animate saved ICP and reference trajectories with XY error."""

import argparse
import csv
from pathlib import Path
import sys

import numpy as np

from .paths import bundled_reference, bundled_trajectory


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


def view_file(csv_path, reference_path, speed=1.0, interval_ms=50, gif=None):
    """Draw ICP/reference paths and XY error progressively."""
    if speed <= 0:
        raise ValueError('Playback speed must be positive')
    if gif:
        import matplotlib

        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    stamps, x_positions, y_positions = load_trajectory(csv_path)
    reference_stamps, reference_x, reference_y = load_trajectory(reference_path)
    figure, (trajectory_axes, error_axes) = plt.subplots(
        1, 2, figsize=(18, 8.5), gridspec_kw={'width_ratios': [1.25, 1]}
    )
    trajectory_line, = trajectory_axes.plot(
        [], [], color='tab:blue', linewidth=2, label='ICP odom'
    )
    reference_line, = trajectory_axes.plot(
        [], [], color='tab:orange', linewidth=2, label='Reference /odom'
    )
    error_line, = error_axes.plot(
        [], [], color='tab:red', linewidth=2, label='XY error'
    )
    trajectory_axes.set(xlabel='x (m)', ylabel='y (m)',
                        title='ICP and reference trajectory')
    trajectory_axes.set_aspect('equal', adjustable='box')
    trajectory_axes.grid(True)
    trajectory_axes.legend(loc='best')

    all_x = np.concatenate((x_positions, reference_x))
    all_y = np.concatenate((y_positions, reference_y))
    margin = max(2.0, 0.06 * max(np.ptp(all_x), np.ptp(all_y)))
    trajectory_axes.set_xlim(
        float(all_x.min() - margin), float(all_x.max() + margin)
    )
    trajectory_axes.set_ylim(
        float(all_y.min() - margin), float(all_y.max() + margin)
    )

    start = max(stamps[0], reference_stamps[0])
    playback_end = max(stamps[-1], reference_stamps[-1])
    overlap_end = min(stamps[-1], reference_stamps[-1])
    if overlap_end <= start:
        raise ValueError('ICP and reference trajectories have no overlapping time')
    predicted_start = int(np.searchsorted(stamps, start, side='left'))
    reference_start = int(
        np.searchsorted(reference_stamps, start, side='left')
    )

    reference_x_at_icp = np.interp(stamps, reference_stamps, reference_x)
    reference_y_at_icp = np.interp(stamps, reference_stamps, reference_y)
    error_valid = (stamps >= reference_stamps[0]) & (
        stamps <= reference_stamps[-1]
    )
    error_stamps = stamps[error_valid]
    error_values = np.hypot(
        x_positions[error_valid] - reference_x_at_icp[error_valid],
        y_positions[error_valid] - reference_y_at_icp[error_valid],
    )
    elapsed_error = error_stamps - start
    max_error = max(1.0, float(error_values.max()) * 1.1)
    error_axes.set(
        xlabel='Elapsed time (s)', ylabel='XY error (m)',
        title='ICP odom - reference odom',
        xlim=(0.0, max(0.1, float(overlap_end - start))),
        ylim=(0.0, max_error),
    )
    error_axes.grid(True)
    error_axes.legend(loc='best')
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

    def update(frame):
        elapsed = frame * interval_ms * 0.001 * speed
        current_time = start + elapsed
        predicted_end = min(
            len(stamps),
            int(np.searchsorted(stamps, current_time, side='right')),
        )
        reference_end = min(
            len(reference_stamps),
            int(np.searchsorted(reference_stamps, current_time, side='right')),
        )
        error_count = int(np.searchsorted(elapsed_error, elapsed, side='right'))
        trajectory_line.set_data(
            x_positions[predicted_start:predicted_end],
            y_positions[predicted_start:predicted_end],
        )
        reference_line.set_data(
            reference_x[reference_start:reference_end],
            reference_y[reference_start:reference_end],
        )
        error_line.set_data(
            elapsed_error[:error_count], error_values[:error_count]
        )
        trajectory_axes.set_title(
            f'ICP and reference trajectory | {elapsed:.1f}s | '
            f'{max(0, predicted_end - predicted_start)}/'
            f'{len(stamps) - predicted_start} ICP points | {speed:g}x'
        )
        return trajectory_line, reference_line, error_line

    frame_count = max(
        1,
        int(np.ceil((playback_end - start) /
                    (interval_ms * 0.001 * speed))) + 1,
    )
    animation = FuncAnimation(
        figure, update, frames=frame_count if gif else None,
        interval=interval_ms, cache_frame_data=False,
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
    parser.add_argument(
        '--reference', default='auto',
        help='Optional reference /odom CSV; defaults to the selected dataset',
    )
    parser.add_argument('--gif', help='Save a GIF instead of opening a window')
    args = parser.parse_args(argv)
    if args.speed <= 0:
        parser.error('--speed must be positive')
    trajectory = (
        Path(args.trajectory)
        if args.trajectory
        else bundled_trajectory(args.dataset)
    )
    reference = (
        bundled_reference(args.dataset)
        if args.reference in (None, '', 'auto')
        else Path(args.reference)
    )
    if not trajectory.is_file():
        parser.error(f'Trajectory file is missing: {trajectory}')
    if not reference.is_file():
        parser.error(f'Reference trajectory is missing: {reference}')
    view_file(trajectory, reference, speed=args.speed, gif=args.gif)


if __name__ == '__main__':
    main()
