#!/usr/bin/env python3
"""汇总同场地、同路线和同参数的多次计时。"""
import argparse
import csv
import math
import statistics
from pathlib import Path


def summarize(files):
    times, offsets, detours, gaps = [], [], [], []
    for path in files:
        with path.open(newline='') as f:
            rows = list(csv.DictReader(f))
        if not rows or rows[-1]['event'] != '完成':
            reason = rows[-1]['event'] if rows else ''
            print(path.name, reason or '任务中断或没有结束记录')
            continue
        times.append(float(rows[-1]['elapsed_s']))
        for row in rows:
            if row['state'] == 'following':
                offsets.append(float(row['error_m']))
            elif row['state'] == 'detour':
                detours.append(float(row['error_m']))
            gap = float(row['clearance_m'])
            if math.isfinite(gap):
                gaps.append(gap)

    print(f'成功 {len(times)}/{len(files)}')
    if times:
        print(f'用时中位数 {statistics.median(times):.2f} s')
    if offsets:
        p95 = sorted(offsets)[math.ceil(.95*len(offsets))-1]
        print(f'跟踪误差 P95 {p95*100:.1f} cm')
    if detours:
        print(f'绕行最大偏离 {max(detours)*100:.1f} cm')
    if gaps:
        print(f'近场最小观测净距 {min(gaps)*100:.1f} cm')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files', nargs='+', type=Path)
    summarize(parser.parse_args().files)
