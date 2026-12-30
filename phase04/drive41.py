"""Offline Phase 4.1 stationary check for a 60 s candump -L can0 capture."""
import csv
import re
import struct
import sys
import tempfile
from collections import Counter, defaultdict
from decimal import Decimal
from pathlib import Path

path = Path(sys.argv[1]) if len(sys.argv)>1 else Path.home() / 'SHERLOCK_RADO_DEV/runs/phase04_calibration/steering_baseline_20261230_133932.log'
if not path.is_file():
    sys.exit(f'Log missing: {path}. Supply the log path as argument 1.')
out = Path(tempfile.mkdtemp(prefix='drive41_', dir=path.parent))
wheels = dict(zip(('200','201','202','203'),('FL','FR','RL','RR')))
samples = defaultdict(list)
snapshots = defaultdict(list)
heartbeat = []
statuses = Counter()
overruns = []
issues = Counter()
times = []
with path.open() as source:
    for line in source:
        parts = line.split()
        if not parts:
            continue
        if len(parts)!=3 or not re.fullmatch(r'\(\d+\.\d+\)',parts[0]):
            issues['Malformed lines'] += 1
            continue
        if parts[1]!='can0':
            continue
        t = int(Decimal(parts[0][1:-1])*1000000)
        if times and t<times[-1]:
            issues['Host clock reversed']+=1
        times.append(t)
        cid,_,payload = parts[2].partition('#')
        if cid not in wheels and cid not in ('210','220'):
            continue
        if not re.fullmatch('[0-9a-fA-F]{16}',payload):
            issues['Malformed '+cid]+=1
            continue
        data=bytes.fromhex(payload)
        if cid=='220':
            if data[0]==1:
                heartbeat.append(t)
            else:
                issues['Invalid heartbeat']+=1
        elif cid=='210':
            mode,fail,over=struct.unpack_from('<BBH',data)
            statuses[mode,fail]+=1
            overruns.append(over)
            if mode>2 or fail>1:
                issues['Unknown status field']+=1
        else:
            count,seq,ms=struct.unpack('<iHH',data)
            wheel=wheels[cid]
            samples[wheel].append((t,seq,ms,count))
            snapshots[seq].append((wheel,ms))

report=[f'Phase 4.1 stationary 60 s baseline | {path.name}']
complete=0
for group in snapshots.values():
    if len(group)==4 and len({w for w,m in group})==4 and len({m for w,m in group})==1:
        complete+=1
    else:
        issues['Incomplete, duplicate or time-mismatched snapshot']+=1
report.append(f'Aligned snapshots {complete}/{len(snapshots)} distinct sequences')
with (out/'drive.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['wheel','host_us','seq','mcu_ms','count','delta_count','delta_seq','delta_ms','rpm'])
    for wheel in wheels.values():
        rows=samples[wheel]
        if len(rows)!=3000:
            issues[wheel+' count differs from 3000']+=1
        if not rows:
            continue
        steps=Counter()
        changes=net=0
        for i,(t,seq,ms,count) in enumerate(rows):
            dc=ds=dt=rpm=''
            if i:
                _,prev_seq,prev_ms,prev_count=rows[i-1]
                ds=(seq-prev_seq)%65536
                dt=(ms-prev_ms+32768)%65536-32768
                dc=(count-prev_count+2**31)%2**32-2**31
                steps[dt]+=1
                changes+=int(dc!=0)
                net+=dc
                if ds!=1:
                    issues[wheel+' sequence discontinuities']+=1
                if dt!=20:
                    issues[wheel+' intervals differing from 20 ms']+=1
                if ds==1 and 0<dt<300:
                    rpm=round(dc*60000/(9412*dt),5)
            writer.writerow([wheel,t,seq,ms,count,dc,ds,dt,rpm])
        if changes:
            issues[wheel+' stationary count changes']=changes
        report.append(f'{wheel} frames {len(rows)}, first/last counts {rows[0][3]}/{rows[-1][3]}, net {net}, changes {changes}, MCU ms histogram {dict(steps)}')
if len(heartbeat)!=600 or len(overruns)!=600:
    issues['Heartbeat or status total differs from 600']+=1
if times:
    span=(times[-1]-times[0])/1e6
    report.append(f'Observed span {span:.6f} s')
    if abs(span-60)>0.1:
        issues['Check capture duration']+=1
    edges=[times[0],*heartbeat,times[-1]]
    gaps=[b-a for a,b in zip(edges,edges[1:])]
    report.append(f'Valid heartbeats {len(heartbeat)}, max gap including edges {max(gaps)/1000:.3f} ms')
    if max(gaps)>=300000:
        issues['Heartbeat gaps >=300 ms']=sum(g>=300000 for g in gaps)
report.append('Status counts (mode, failsafe): '+str(dict(statuses)))
report.append('Modes 0 stopped, 1 RC, 2 Jetson. Failsafe 1 means stopped.')
if overruns:
    report.append(f'Telemetry overrun counter range {min(overruns)} to {max(overruns)}')
    if max(overruns)!=min(overruns):
        issues['Overrun counter changed']+=1
report.append('Review: '+str(dict(issues)) if issues else 'Stationary counts and timing checks passed.')
report.append('Review controller mode separately. Physical direction and 9412 counts/revolution require independent measurement.')
(out/'report.txt').write_text('\n'.join(report)+'\n')
print(*report,out,sep='\n')
