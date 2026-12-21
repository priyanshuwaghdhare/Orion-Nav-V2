"""Offline timing report and deterministic LiDAR replay. No networking imports."""
import argparse
import json
import math
from collections import Counter
from pathlib import Path
from lidar import LidarProcessor


def read_events(path):
    with Path(path).open(encoding='utf-8') as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                event = json.loads(line)
            except ValueError as exc:
                raise ValueError(f'Invalid/truncated recording at line {line_number}') from exc
            if not isinstance(event, dict) or 'type' not in event:
                raise ValueError(f'Invalid event at line {line_number}')
            yield event


def replay_scans(path):
    """Rebuild accepted revolutions using captured timestamps, without sleeping.

    Skips packets recorded before clock synchronization; it never substitutes
    today's clock for a missing recorded measurement timestamp.
    """
    processor = LidarProcessor()
    last_id = 0
    for event in read_events(path):
        if event['type'] != 'lidar':
            continue
        stamp = event.get('synchronized_time')
        if stamp is None or not math.isfinite(stamp):
            continue
        processor.parse_packet(event['packet'].encode('ascii'),
                               synchronized_receive_time=stamp)
        scan = processor.get_completed_scan()
        if scan is not None and scan.scan_id != last_id:
            last_id = scan.scan_id
            yield scan


def summarize(path):
    counts = Counter()
    odom_times, command_times, receive_times = [], [], []
    commands, ui_times = [], []
    footer = None
    header = None
    unsynchronized = 0
    maximum_history_gap = 0.0
    live_unbracketed = 0
    for event in read_events(path):
        kind = event['type']
        counts[kind] += 1
        if kind == 'header':
            header = event
        elif kind == 'footer':
            footer = event
        elif kind == 'odom':
            odom_times.append(event['timestamp'])
        elif kind == 'command' and event['command'].startswith('V '):
            command_times.append(event['at'])
            commands.append(event)
        elif kind == 'ui_cycle':
            ui_times.append(event['elapsed_ms'])
        elif kind == 'telemetry':
            receive_times.append(event['receive_time'])
        elif kind == 'lidar' and event.get('synchronized_time') is None:
            unsynchronized += 1
        elif kind == 'scan_observed' and not event['pose_history_brackets_scan']:
            live_unbracketed += 1
    if header is None or header.get('version') != 1:
        raise ValueError('Missing header or unsupported recording version')
    if any(b <= a for a, b in zip(odom_times, odom_times[1:])):
        raise ValueError('Applied odometry timestamps are not strictly increasing')
    gaps = [b-a for a,b in zip(odom_times,odom_times[1:])]
    maximum_history_gap = max(gaps, default=0.0)
    scans, bracketed, coverage = 0, 0, []
    for scan in replay_scans(path):
        scans += 1
        coverage.append(scan.coverage_percent)
        # Full recording bounds, not the live five-second pose history.
        if odom_times and odom_times[0] <= scan.start_time <= scan.end_time <= odom_times[-1]:
            bracketed += 1
    command_gaps = [b-a for a,b in zip(command_times,command_times[1:])]
    def moving(event):
        try:
            fields = event['command'].split()
            return len(fields) == 3 and any(float(value) != 0 for value in fields[1:])
        except (ValueError, KeyError):
            return False
    moving_gaps = [(b['at']-a['at'])*1000 for a,b in zip(commands, commands[1:])
                   if moving(a) and moving(b)]
    return dict(
        moving_command_pairs=len(moving_gaps),
        max_moving_command_gap_ms=round(max(moving_gaps, default=0), 3),
        moving_command_gaps_over_250ms=sum(gap > 250 for gap in moving_gaps),
        max_ui_update_work_ms=round(max(ui_times, default=0), 3),
        format_version=1, events=dict(counts),
        cleanly_closed=footer is not None and counts['footer'] == 1,
        dropped_events=None if footer is None else footer['dropped'],
        writer_count_matches=None if footer is None else footer['written'] == sum(counts.values())-2,
        unsynchronized_lidar_packets=unsynchronized,
        replayed_complete_scans=scans,
        scans_bracketed_by_recorded_odometry=bracketed,
        live_scans_outside_pose_history=live_unbracketed,
        minimum_scan_coverage_percent=min(coverage,default=None),
        max_applied_odometry_gap_ms=round(maximum_history_gap*1000,3),
        max_telemetry_arrival_gap_ms=round(max((b-a for a,b in zip(receive_times,receive_times[1:])),default=0)*1000,3),
        max_velocity_command_gap_ms=round(max(command_gaps,default=0)*1000,3),
        notes=[
            'Command gaps include intentional idle periods; they do not prove control starvation.',
            'Pose bracketing alone does not establish timing accuracy or map accuracy.',
            'Replay preserves recorded packet-level timing; individual beams share packet timestamps.',
            'No robot connection or motor commands are used by this report.',
        ],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        report = summarize(args.recording)
        text = json.dumps(report, indent=2)
        if args.output:
            if args.output.resolve() == args.recording.resolve():
                parser.error('Output must not overwrite the recording')
            args.output.write_text(text+'\n', encoding='utf-8')
        print(text)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f'Recording report failed: {exc}\n')


if __name__ == '__main__':
    main()
