"""Plot the HW5 sweep or a recorded run and report full-floor coverage."""

import argparse
import json
from pathlib import Path

from robot_control.hw4.course import numbers
from robot_control.hw5.course import from_mapping, read_survey
from robot_control.hw5.coverage import FloorGrid


def read_run(path):
    lines = Path(path).read_text(encoding='utf-8').splitlines()
    rows = []
    for index, line in enumerate(lines):
        if not line.strip():
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            if index != len(lines) - 1:
                raise
            # A power loss can leave the last record incomplete.
    if not rows or rows[0].get('event') != 'config' or rows[0].get('schema_version') != 1:
        raise ValueError('Expected an HW5 schema 1 run log')
    config = rows[0]
    survey = dict(config['survey'])
    survey['landmarks_m'] = {int(tag): point for tag, point in survey['landmarks_m'].items()}
    course = from_mapping(survey)
    lanes = tuple((numbers(a, 2), numbers(b, 2)) for a, b in config['lanes_m'])
    if not lanes or any(a[1] != b[1] or a[0] == b[0] or not course.geometry.feasible(a, b) for a, b in lanes):
        raise ValueError('Run log has invalid planned lanes')
    pulses = [(numbers(row['start_pose'], 3), numbers(row['end_pose'], 3))
              for row in rows if row['event'] == 'pulse_end']
    completed = [row['lane'] for row in rows if row['event'] == 'lane_complete']
    if completed != list(range(len(completed))) or len(completed) > len(lanes):
        raise ValueError('Run log has inconsistent completed lanes')
    outcome = next((row for row in rows if row['event'] in ('complete', 'incomplete', 'fault')), {})
    if outcome.get('event') == 'complete' and len(completed) != len(lanes):
        raise ValueError('Complete run log is missing lane completion events')
    status = outcome.get('event', 'incomplete') if config['drive'] else 'dry_run'
    return course, dict(lanes=lanes, pulses=pulses, completed=len(completed), status=status,
                        reason=outcome.get('reason'), run_s=outcome.get('run_s'),
                        recoveries=sum(row['event'] == 'recovery' for row in rows),
                        software_version=config['software_version'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--course', help='Preview an HW5 course YAML')
    source.add_argument('--log', help='Analyze a recorded HW5 JSONL run')
    parser.add_argument('--tracking-error-bound-m', type=float,
                        help='External error bound covering lateral drift and endpoint shortfall')
    parser.add_argument('--resolution-m', type=float, default=.02)
    parser.add_argument('--output', default='hw5_coverage.png', help='Plot file, with a companion JSON summary')
    parser.add_argument('--overwrite', action='store_true')
    args = parser.parse_args(argv)
    output = Path(args.output)
    summary = output.with_suffix('.json')
    if output.suffix.lower() not in ('.png', '.svg', '.pdf'):
        parser.error('Output must be PNG, SVG or PDF')
    if not args.overwrite and (output.exists() or summary.exists()):
        parser.error('Output exists; use a new name or --overwrite')

    try:
        course, run = read_run(args.log) if args.log else (read_survey(args.course)[1], None)
        grid = FloorGrid(course.geometry.bounds, args.resolution_m)
        lanes = course.lanes if run is None else run['lanes']
        bound_lanes = lanes if run is None else lanes[:run['completed']]
        pulses = [] if run is None else run['pulses']
        estimate = grid.estimated(course.footprint, pulses) if pulses else None
        bound = (grid.guaranteed(bound_lanes, course.footprint.inscribed_radius, args.tracking_error_bound_m)
                 if args.tracking_error_bound_m is not None else None)
    except (KeyError, OSError, TypeError, ValueError) as error:
        parser.error(str(error))

    estimated_fraction = None if estimate is None else float(estimate.mean())
    bound_fraction = None if bound is None else float(bound.mean())
    width = course.geometry.bounds[2] - course.geometry.bounds[0]
    height = course.geometry.bounds[3] - course.geometry.bounds[1]
    results = dict(status='preview' if run is None else run['status'], surveyed=course.surveyed,
                   planned_lanes=len(lanes), completed_lanes=0 if run is None else run['completed'],
                   floor_area_m2=width * height, cell_size_m=[grid.dx, grid.dy],
                   coverage_radius_m=course.footprint.inscribed_radius,
                   enclosing_radius_m=course.footprint.enclosing_radius,
                   tracking_error_bound_m=args.tracking_error_bound_m,
                   estimated_full_floor_fraction=estimated_fraction,
                   conditional_full_floor_lower_bound=bound_fraction,
                   conditional_bound_reaches_90_percent=None if bound is None else bound_fraction >= .90)
    if run:
        results.update({key: run[key] for key in ('reason', 'run_s', 'recoveries', 'software_version')})

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.colors import ListedColormap

    figure, ax = plt.subplots(figsize=(7.5, 7), layout='constrained')
    for coverage, color, label in ((estimate, '#609fa8', 'Estimated swept footprint'),
                                   (bound, '#db873c', 'Conditional lower bound')):
        if coverage is not None:
            ax.pcolormesh(grid.x_edges, grid.y_edges, coverage.astype(int),
                          cmap=ListedColormap(['none', color]), vmin=0, vmax=1, alpha=.4)
            ax.scatter([], [], color=color, marker='s', alpha=.5, label=label)
    planned_path = (course.geometry.start, *(point for lane in lanes for point in lane))
    ax.plot(*zip(*planned_path), color='#154963', linestyle='--', lw=.9, label='Planned sweep')
    if pulses:
        ax.add_collection(LineCollection([(a[:2], b[:2]) for a, b in pulses], colors='#202b38',
                                         linewidths=1.4, label='Estimated motion'))
    landmarks = course.geometry.landmarks
    ax.scatter(*zip(*landmarks.values()), color='#202b38', marker='s', s=14, label='AprilTags')
    for tag, point in landmarks.items():
        ax.annotate(str(tag), point, xytext=(5, 5), textcoords='offset points', fontsize=8)
    ax.scatter(*course.geometry.start, color='#326b42', s=20, label='Start')
    ax.set(xlim=(grid.x_edges[0], grid.x_edges[-1]), ylim=(grid.y_edges[0], grid.y_edges[-1]),
           aspect='equal', xlabel='x (m)', ylabel='y (m)', title=f"HW5 coverage | {results['status']}")
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.10), ncol=2, frameon=False)
    figure.savefig(output, dpi=180)
    plt.close(figure)
    serialized = json.dumps(results, indent=2, allow_nan=False)
    summary.write_text(serialized + '\n', encoding='utf-8')
    print(serialized)


if __name__ == '__main__':
    main()
