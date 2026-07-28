#!/usr/bin/env python3

import csv
import os
import numpy as np

LOG_PATH = os.path.expanduser('~/metrics_log.csv')


def load_csv(path):
    rows = []
    with open(path, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(row)
    return rows


def parse_float(val):
    try:
        return float(val)
    except (ValueError, TypeError):
        return None


def analyze(rows):
    perception_latencies = []
    tracking_latencies = []
    clearances = []
    goal_reached_count = 0
    total_rows = len(rows)

    for row in rows:
        p = parse_float(row.get('perception_latency_ms'))
        t = parse_float(row.get('tracking_latency_ms'))
        c = parse_float(row.get('clearance_m'))
        g = row.get('goal_reached', 'False')

        if p is not None:
            perception_latencies.append(p)
        if t is not None:
            tracking_latencies.append(t)
        if c is not None:
            clearances.append(c)
        if g == 'True':
            goal_reached_count += 1

    return {
        'total_rows': total_rows,
        'perception_latency_ms': perception_latencies,
        'tracking_latency_ms': tracking_latencies,
        'clearance_m': clearances,
        'goal_reached_count': goal_reached_count,
    }


def print_stat(label, data, unit=''):
    if not data:
        print(f'  {label}: no data')
        return
    arr = np.array(data)
    print(f'  {label}:')
    print(f'    mean:   {arr.mean():.2f}{unit}')
    print(f'    std:    {arr.std():.2f}{unit}')
    print(f'    min:    {arr.min():.2f}{unit}')
    print(f'    max:    {arr.max():.2f}{unit}')
    print(f'    median: {np.median(arr):.2f}{unit}')


def print_table(data, goal_attempts):
    """Print a markdown table for the README."""
    p = data['perception_latency_ms']
    t = data['tracking_latency_ms']
    c = data['clearance_m']
    g = data['goal_reached_count']

    print('\n--- README Metrics Table ---\n')
    print('| Metric | Value |')
    print('|---|---|')

    if p:
        arr = np.array(p)
        print(f'| Perception latency (mean) | {arr.mean():.1f}ms |')
        print(f'| Perception latency (std)  | ±{arr.std():.1f}ms |')
        fps = 1000 / arr.mean()
        print(f'| Perception throughput     | {fps:.1f} FPS |')

    if t:
        arr = np.array(t)
        print(f'| Tracking latency (mean)   | {arr.mean():.1f}ms |')

    if c:
        arr = np.array(c)
        print(f'| Min pedestrian clearance  | {arr.min():.2f}m |')
        print(f'| Mean clearance            | {arr.mean():.2f}m |')

    if goal_attempts > 0:
        rate = (g / goal_attempts) * 100
        print(f'| Goal reach rate           | {rate:.0f}% ({g}/{goal_attempts}) |')

    print(f'| Total data points         | {data["total_rows"]} |')


def main():
    if not os.path.exists(LOG_PATH):
        print(f'No metrics file found at {LOG_PATH}')
        print('Run the sim or realsense pipeline with metrics_logger active first.')
        return

    print(f'Loading {LOG_PATH}...')
    rows = load_csv(LOG_PATH)
    print(f'Loaded {len(rows)} rows\n')

    data = analyze(rows)

    print('=== Detailed Statistics ===\n')
    print_stat('Perception latency', data['perception_latency_ms'], 'ms')
    print_stat('Tracking latency', data['tracking_latency_ms'], 'ms')
    print_stat('Pedestrian clearance', data['clearance_m'], 'm')

    # goal reach rate — ask user for goal_attempts since logger only tracks successes
    goal_attempts = data['goal_reached_count']
    if goal_attempts > 0:
        print(f'\n  Goals reached: {data["goal_reached_count"]}')
        try:
            total = int(input('  Enter total goal attempts (or press Enter to skip): '))
            goal_attempts = total
        except (ValueError, EOFError):
            goal_attempts = data['goal_reached_count']

    print_table(data, goal_attempts)


if __name__ == '__main__':
    main()