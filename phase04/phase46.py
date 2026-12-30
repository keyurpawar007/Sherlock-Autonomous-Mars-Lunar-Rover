"""Passive ROS 2 stationary odometry check. No publishers or CAN access."""
import json,time,struct,sys
from pathlib import Path
from collections import Counter,deque
from odometry_three import estimate
W=('FL','FR','RR')
G=dict(FL=(.6,.375,.3,1),FR=(.6,-.375,.3,1),RR=(-.6,-.375,.3,1))

def check(a,b,h,now):
    t=b['rx_unix_ms']
    skew=abs(h['unix_ms']-t)
    if not (0<=now-t<=60 and 0<=now-h['unix_ms']<=60 and skew<=15):
        raise ValueError('timing')
    if not (h['heartbeat'] and h['drive_fresh'] and h['steering_stream'] and h['three_valid']):
        raise ValueError('feedback unavailable')
    if not b['continuous'] or not 15<=(b['mcu_ms']-a['mcu_ms'])%65536<=25:
        raise ValueError('drive gap')
    def snap(d):
        return d['seq'],d['mcu_ms'],[d['counts'][k] for k in ('FL','FR','RL','RR')]
    x,y,z=[round(h['steering_deg'][k]*100) for k in W]
    angles=struct.pack('<4h',x,y,32767,z)
    f,r,s=[h['reported_age_ms'][k] for k in W]
    status=bytes([0,h['online_mask'],h['zero'],f,r,255,s,0])
    return estimate(snap(a),snap(b),angles,status,G,frame_age_ms=max(now-t,now-h['unix_ms']),max_residual_mps=.05)

def test():
    a=dict(seq=65535,mcu_ms=65530,counts=dict.fromkeys((*W,'RL'),0))
    b=dict(a,seq=0,mcu_ms=14,continuous=True,rx_unix_ms=100)
    h=dict(unix_ms=100,heartbeat=True,drive_fresh=True,steering_stream=True,three_valid=True,
           online_mask=11,zero=1,reported_age_ms=dict.fromkeys(W,5),steering_deg=dict.fromkeys(W,0))
    assert check(a,b,h,105)['vx_mps']==0
    b['counts']=dict.fromkeys(W,10, ) | {'RL':-500}
    assert .049<check(a,b,h,105)['vx_mps']<.051
    for bad in (dict(h,zero=0),dict(h,online_mask=3),dict(h,unix_ms=70),dict(h,reported_age_ms=dict.fromkeys(W,255))):
        try: check(a,b,bad,105)
        except ValueError: continue
        raise AssertionError
    print('PASS stationary, rollover, straight, RL exclusion and rejection checks')

def main():
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node=rclpy.create_node('phase46_stationary')
    folder=Path('runs/phase04_odometry')/str(time.time_ns())
    folder.mkdir(parents=True)
    stats=Counter()
    history=deque(maxlen=8)
    prev=None
    peaks=Counter()
    print('Keep wheels still for 60 seconds.',folder,flush=True)
    with (folder/'samples.jsonl').open('w') as log:
        def receive(topic,msg):
            nonlocal prev
            d=json.loads(msg.data)
            stats[topic]+=1
            record={topic:d}
            if topic=='health':
                history.append(d)
            else:
                a,prev=prev,d
                if a:
                    for wheel,count in d['counts'].items():
                        if count!=a['counts'][wheel]:
                            stats[wheel+'_changed']+=1
                    if history:
                        h=min(history,key=lambda x:abs(x['unix_ms']-d['rx_unix_ms']))
                        try:
                            v=check(a,d,h,time.time()*1000)
                            record['velocity']=v
                            stats['accepted']+=1
                            for k,x in v.items(): peaks[k]=max(peaks[k],abs(x))
                        except ValueError as e:
                            stats[str(e)]+=1
                    else: stats['no health']+=1
            print(json.dumps(record),file=log)
        for name in ('health','drive_counts'):
            node.create_subscription(String,'/sherlock/'+name,lambda msg,k=name:receive(k,msg),50)
        start=time.monotonic()
        while time.monotonic()-start<60:
            rclpy.spin_once(node,timeout_sec=.1)
    result=dict(seconds=time.monotonic()-start,events=stats,peak_absolute=peaks,
                accepted_percent=round(100*stats['accepted']/max(1,stats['drive_counts']-1),2))
    report=json.dumps(result,indent=2)
    (folder/'summary.json').write_text(report)
    print(report)
    node.destroy_node()
    rclpy.shutdown()
if __name__=='__main__':
    test() if '--self-test' in sys.argv else main()
