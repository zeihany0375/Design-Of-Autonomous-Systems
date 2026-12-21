"""Verify the locally packaged demo evidence without starting Gazebo."""
import csv
import hashlib
import json
import re
from pathlib import Path
import tarfile
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT/'evidence'


def require(test, what):
    if not test:
        raise ValueError(what)


def courses():
    for task in ('task1','task2'):
        for graphic in ('rqt','tf'):
            path = EVIDENCE/f'{task}-{graphic}.svg'
            require(ET.parse(path).getroot().tag.endswith('svg'), path)
        topics = json.loads((EVIDENCE/f'{task}-topics.json').read_text())
        for topic in ('/odom','/clock','/scan','/imu/data','/camera/camera_info','/joint_states',
                      '/camera/image_raw','/cmd_vel'):
            require(len(topics[topic]['publishers']) == 1, f'{task} publisher count on {topic}')
        require(topics['/odom']['publishers']==['state_estimation'], 'M2 ownership')
        for profile in ('baseline','nominal'):
            label = f'{task}-{profile}'
            row = json.loads((EVIDENCE/f'{label}.json').read_text())
            require(row['finished'] and row['truth_x_m']>=10 and row['final_zero'],label+' finish')
            require(row['stopped_drift_m']<.001 and not row['queue_overflow'],label+' stop or overflow')
            require(row['motion_full_pose_invalid']==0 and row['readiness']['ready'],label+' M2')
            require(row['paired_images']==row['rates']['/camera/image_raw']['samples'],label+' calibration')
            for name,hz in (('/joint_states',50),('/imu/data',100),('/scan',10),
                            ('/camera/image_raw',30),('/odom',50)):
                stream = row['rates'][name]
                require(abs(stream['sim_hz']/hz - 1)<.05 and not stream['non_increasing'],label+' '+name)
            if task=='task2':
                require(row['camera_confirmations']==2 and len(row['trigger_m'])==2,label+' switches')
                require(all(.85<=d<=1.01 for d in row['trigger_m']) and min(row['box_gap_m'])>0,label+' gaps')
            with (EVIDENCE/f'{label}.csv').open() as f:
                require(sum(1 for _ in csv.DictReader(f))>2,label+' trajectory')
            print(label, 'verified')


def motion():
    with tarfile.open(EVIDENCE/'recordings/MCT443s-motion.tar.gz') as bundle:
        # Read in archive order so decompressing the MCAP files takes a single pass.
        hashes = {}
        records = {}
        for entry in bundle:
            if entry.isfile():
                payload = bundle.extractfile(entry).read()
                hashes[entry.name] = hashlib.sha256(payload).hexdigest()
                if entry.name.endswith(('/check.json', '/fit.json', '/comparison.csv', 'SHA256SUMS')):
                    records[entry.name] = payload
        read = records.__getitem__
        for line in read('SHA256SUMS').decode().splitlines():
            checksum,name=line.split('  ',1)
            require(hashes[name.removeprefix('./')]==checksum,name)
        runs=[name for name in bundle.getnames() if name.endswith('/check.json')]
        expected = {f'handover/{motion}-{seed}-{condition}/check.json'
                    for motion, seeds in [('straight', range(443,449)),('curve',[443]),('rotation',[443])]
                    for seed in seeds for condition in ('disturbed','reference')}
        expected.add('handover/straight-901-disturbed/check.json')
        expected.update(f'handover/patches/straight-{seed}-{condition}/check.json'
                        for seed in range(443, 452) for condition in ('reference', 'disturbed'))
        expected.update(f'handover/patches/straight-{seed}-disturbed/check.json' for seed in range(902,905))
        require(set(runs)==expected,'missing motion data')
        require(sorted(json.loads(read('handover/pilot/fit.json'))['identification_seeds'])==list(range(443,449)),
                'unexpected calibration seeds')
        fit=json.loads(read('handover/patches/fit/fit.json'))
        require(fit['identification_seeds']==list(range(443,452)) and fit['paired_bootstrap_95_m'][0]>0,
                'random-contact fit')
        config=(ROOT/'src/mct443s_simulation/config/gazebo_perception.yaml').read_text()
        configured=float(re.search(r'motion_noise_per_m:\s*([0-9.eE+-]+)',config).group(1))
        require(configured==fit['coefficient_m'],'live coefficient must match recorded fit')
        comparison=list(csv.DictReader(read('handover/patches/heldout/comparison.csv').decode().splitlines()))
        base, calibrated=[next(row for row in comparison if row['method']=='M2' and row['model']==model)
                          for model in ('original','extended')]
        require(float(calibrated['mean_nees_3'])<float(base['mean_nees_3']) and
                float(calibrated['valid_pct'])==100 and int(calibrated['trials'])==3, 'held-out motion replay')
        for task in ('task1','task2'):
            trial=json.loads((EVIDENCE/f'{task}-stress-final.json').read_text())
            require(trial['finished'] and trial['truth_x_m']>=10 and trial['final_zero'],task+' stress completion')
            require(trial['motion_noise_per_m']==configured and trial['profile']=='stress',task+' final settings')
            require(trial['motion_full_pose_invalid']==0 and not trial['queue_overflow'],task+' stress estimator')
            if task == 'task2':
                require(trial['camera_confirmations']==2 and len(trial['trigger_m'])==2 and
                        min(trial['box_gap_m'])>0,task+' stress switches')
            print(task+'-stress-final','verified')
        matched=0
        for name in runs:
            check=json.loads(read(name))
            state=check['readiness']
            require(state['ready'] and state['odometry_imu_bracket_pct']==100,name)
            require(check['truth_matched_wheels']==state['streams']['/joint_states']['samples'],name)
            require(state['matched_odometry']==state['streams']['/odom']['samples'],name)
            require(not any(check[k] for k in ('replay_discontinuities','replay_rejected_imu',
                                               'replay_rejected_wheels')),name)
            matched+=check['truth_matched_wheels']
        print(len(runs),'verified motion recordings,',matched,'wheel samples matched to truth')


if __name__=='__main__':
    courses()
    stock = json.loads((EVIDENCE/'stationary-stress.json').read_text())
    comparison = json.loads((EVIDENCE/'stress-zero-bias.json').read_text())
    sweep=json.loads((EVIDENCE/'stress-calibration-seeds.json').read_text())
    require(sweep['revised']['calibrated']==sweep['revised']['total']==64, 'calibration sweep')
    require(not stock['final_diagnostic']['bias_valid'] and comparison['final_diagnostic']['bias_valid'],
            'stress calibration comparison')
    require('Gazebo time reset during a course' in (EVIDENCE/'rollback.log').read_text(), 'rollback guard')
    require('Following the detected lane.' in (EVIDENCE/'relaunch.log').read_text(), 'restart')
    require('Stopping.' in (EVIDENCE/'gui-tools.log').read_text(), 'instrumented GUI finish')
    motion()
