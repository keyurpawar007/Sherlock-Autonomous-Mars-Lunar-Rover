"""Offline review of Phase 4.6 samples.jsonl. No ROS or CAN required."""
from collections import Counter, deque
from pathlib import Path
import json, sys, time

def review(rows):
    history=deque(maxlen=8)
    flags, wheels, missing = Counter(),Counter(),Counter()
    n=ok=run=longest=duration=peak=0
    for row in rows:
        if 'health' in row:
            history.append(row['health'])
            continue
        d=row['drive_counts']
        t=d['rx_unix_ms']
        n+=1
        if n>1:
            if 'velocity' in row:
                ok+=1
                run=duration=0
            else:
                run+=1
                duration+=t-prev
                longest=max(longest,run)
                peak=max(peak,duration)
                h=min(history,key=lambda x:abs(x['unix_ms']-t),default=None)
                if not h or abs(h['unix_ms']-t)>15:
                    flags['missing or misaligned health']+=1
                else:
                    failed=[k for k in ('heartbeat','drive_fresh','steering_stream','three_valid') if not h[k]]
                    flags.update(failed or ['other rejection'])
                    if h['zero']!=1: flags['zero missing']+=1
                    absent=[]
                    for bit,w in [(0,'FL'),(1,'FR'),(3,'RR')]:
                        if h['steering_deg'][w] is not None: continue
                        absent.append(w)
                        mask=h['online_mask']
                        ages=h['reported_age_ms']
                        if mask is None: reason='no status'
                        elif not mask&(1<<bit): reason='offline bit'
                        elif ages[w]>60: reason='reported age over 60 ms'
                        else: reason='filtered or unknown'
                        wheels[w+' '+reason]+=1
                    if absent: missing['+'.join(absent)]+=1
        prev=t
    if n<2: raise ValueError('Need at least two drive snapshots')
    return dict(snapshots=n,accepted=ok,rejected=n-1-ok,longest_rejected_run=longest,
                longest_rejected_interval_ms=round(peak,2),failed_checks_overlap=flags,
                missing_steering_combinations=missing,wheel_indicators=wheels)

if __name__=='__main__':
    if len(sys.argv)>1: path=Path(sys.argv[1])
    else:
        files=list(Path('runs/phase04_odometry').glob('*/samples.jsonl'))
        if not files: sys.exit('No samples.jsonl found. Run from SHERLOCK_RADO_DEV.')
        path=max(files,key=lambda f:f.stat().st_mtime_ns)
    print(path)
    with path.open() as f: report=review(json.loads(line) for line in f if line.strip())
    output=path.with_name('review_'+str(time.time_ns())+'.json')
    text=json.dumps(report,indent=2)
    with output.open('x') as f: print(text,file=f)
    print(text,output,sep='\n')
