"""Build complete, matched B4 recordings from live.py runs, leaving raw bags intact."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import sys

import numpy as np
import rosbag2_py as rb

sys.path.insert(0, str(Path(__file__).parent/'b4'))
from gazebo_motion import capture_check, live_identification, live_replay


def export(src, dst):
    dst.mkdir()
    shutil.copy(src/'gazebo_perception.yaml',dst)
    meta = json.loads((src/'metadata.json').read_text())
    meta.update(start_ns=500_000_000, source=str(src))
    (dst/'metadata.json').write_text(json.dumps(meta,indent=2))
    # Exclude DDS discovery and initial drop to the floor, retain calibration and all commands.
    shutil.copy(src/'truth.csv', dst)
    shutil.copy(src/'images.csv', dst)
    reader, writer = rb.SequentialReader(), rb.SequentialWriter()
    reader.open(rb.StorageOptions(uri=str(src/'bag')), rb.ConverterOptions('cdr','cdr'))
    writer.open(rb.StorageOptions(uri=str(dst/'bag'),storage_id='mcap'),rb.ConverterOptions('cdr','cdr'))
    for topic in reader.get_all_topics_and_types():
        writer.create_topic(topic)
    stamps = {'/joint_states':[], '/imu/data':[], '/odom':[]}
    with (src/'delivery.csv').open() as f, (dst/'delivery.csv').open('w',newline='') as out:
        rows = csv.reader(f)
        table = csv.writer(out)
        table.writerow(next(rows))
        for row in rows:
            name, data, t = reader.read_next()
            if name != row[0] or t != int(row[3]):
                raise RuntimeError('Bag and delivery index disagree')
            stamp = int(row[1])
            if stamp < meta['start_ns']:
                continue
            if name in stamps:
                stamps[name].append(stamp)
            writer.write(name,data,t)
            table.writerow(row)
    writer.close()
    for topic, times in stamps.items():
        step = 10_000_000 if topic == '/imu/data' else 20_000_000
        if not len(times) or np.any(np.diff(times)!=step):
            raise RuntimeError(f'{dst}: missing or repeated {topic} acquisition')
    check = capture_check(dst)
    r = check['readiness']
    if not (r['ready'] and r['odometry_imu_bracket_pct']==100 and
            r['matched_odometry']==len(stamps['/odom']) and check['truth_matched_wheels']==len(stamps['/joint_states'])
            and not any(check[k] for k in ['replay_discontinuities','replay_rejected_wheels','replay_rejected_imu'])):
        raise RuntimeError(check)
    (dst/'check.json').write_text(json.dumps(check,indent=2))
    print(dst, check['truth_matched_wheels'], 'matched', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination',type=Path)
    parser.add_argument('runs',nargs='+',type=Path)
    args=parser.parse_args()
    root=args.destination
    root.mkdir(parents=True)
    for src in args.runs:
        export(src,root/src.name)
    live_identification(sorted(root.glob('straight-44?-*')),root/'pilot')
    live_replay([root/'straight-901-disturbed'],root/'heldout',root/'pilot/fit.json')


if __name__=='__main__':
    main()
