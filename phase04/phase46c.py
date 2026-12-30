"""SHERLOCK bench only. ROS 2 in/out, no CAN, commands, TF or EKF."""
import json, math, sys, time
from collections import Counter, deque
from pathlib import Path
from phase46 import check, test, W

class Bench:
    def __init__(self):
        self.history=deque(maxlen=8)
        self.queue=deque()
        self.waited=0
        self.prev=None
        self.x=self.y=self.yaw=self.distance=0.
        self.bad=Counter()
        self.accepted=0
        self.last=None
        self.state='waiting'
        self.partial=False

    def push(self,d,now):
        t=d['rx_unix_ms']
        wait=not any(abs(h['unix_ms']-t)<=15 for h in self.history)
        self.queue.append((d,wait))

    def drain(self,now):
        while self.queue:
            d,wait=self.queue[0]
            t=d['rx_unix_ms']
            matched=any(abs(h['unix_ms']-t)<=15 for h in self.history)
            if not matched and 0<=now-t<25 and len(self.queue)<8:
                break
            self.queue.popleft()
            if matched and wait:
                self.waited+=1
            v=self.update(d,now)
            if v is not None:
                yield v

    def update(self,d,now):
        a=self.prev
        self.prev=d
        if a is None:
            self.state='initializing'
            return
        try:
            t=d['rx_unix_ms']
            if not 0<t-a['rx_unix_ms']<=60:
                raise ValueError('drive time gap')
            if not self.history:
                raise ValueError('no health')
            h=min(self.history,key=lambda v:abs(v['unix_ms']-t))
            if t>now or h['unix_ms']>now:
                raise ValueError('future timestamp')
            if now-t>60:
                raise ValueError('drive older than 60ms')
            if abs(h['unix_ms']-t)>15:
                raise ValueError('health skew over 15ms')
            if now-h['unix_ms']>60:
                raise ValueError('health older than 60ms')
            v=check(a,d,h,now)
            dt=((d['mcu_ms']-a['mcu_ms'])%65536)/1000
            vx,vy,w=v['vx_mps'],v['vy_mps'],v['yaw_rad_s']
            if math.hypot(vx,vy)>2 or abs(w)>4:
                raise ValueError('implausible speed')
        except (ValueError,TypeError,KeyError,OverflowError) as e:
            self.state=str(e)
            self.bad[self.state]+=1
            if not d.get('continuous') or any(a['counts'][k]!=d['counts'][k] for k in W):
                self.partial=True
            return
        mid=self.yaw+w*dt/2
        self.x+=dt*(vx*math.cos(mid)-vy*math.sin(mid))
        self.y+=dt*(vx*math.sin(mid)+vy*math.cos(mid))
        self.yaw+=w*dt
        self.distance+=dt*math.hypot(vx,vy)
        self.accepted+=1
        self.last=t
        self.state='accepted'
        return vx,vy,w

    def summary(self,now):
        return dict(matched_after_wait=self.waited,pending=len(self.queue),bench_only=True,state=self.state if self.prev and
                    0<=now-self.prev['rx_unix_ms']<100 else 'drive timeout',
                    accepted=self.accepted,rejected=self.bad,partial_pose=self.partial,
                    last_accepted_ms=self.last,x_m=self.x,y_m=self.y,yaw_rad=self.yaw,
                    accepted_distance_m=self.distance)

def fill(m,b,v):
    ns=round(b.last*1e6)
    m.header.stamp.sec,m.header.stamp.nanosec=divmod(ns,10**9)
    m.header.frame_id='odom'
    m.child_frame_id='base_link'
    p=m.pose.pose
    p.position.x,p.position.y=b.x,b.y
    p.orientation.z,p.orientation.w=math.sin(b.yaw/2),math.cos(b.yaw/2)
    u=m.twist.twist
    u.linear.x,u.linear.y,u.angular.z=v
    # Provisional bench variances. Never treat as calibrated noise.
    variance=1e6 if b.partial else .01+.01*b.distance
    for i in range(6):
        m.pose.covariance[7*i]=variance if i in (0,1,5) else 1e6
        m.twist.covariance[7*i]=.04 if i in (0,1,5) else 1e6
    return m

def run():
    import rclpy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rclpy.init()
    node=rclpy.create_node('sherlock_bench_odometry')
    pub=node.create_publisher(Odometry,'/wheel/odometry',10)
    diag=node.create_publisher(String,'/sherlock/odom_quality',10)
    b=Bench()
    folder=Path('runs/phase04_odometry')/('bench_'+str(time.time_ns()))
    folder.mkdir(parents=True)
    print('Bench only. Quality log',folder,flush=True)
    with (folder/'quality.jsonl').open('x') as log:
        def flush():
            for v in b.drain(time.time()*1000):
                pub.publish(fill(Odometry(),b,v))
        def drive(msg):
            b.push(json.loads(msg.data),time.time()*1000)
            flush()
        def health(msg):
            b.history.append(json.loads(msg.data))
            flush()
        node.create_timer(.003,flush)
        def report():
            s=json.dumps(b.summary(time.time()*1000))
            print(s,file=log,flush=True)
            diag.publish(String(data=s))
        node.create_subscription(String,'/sherlock/health',health,20)
        node.create_subscription(String,'/sherlock/drive_counts',drive,20)
        node.create_timer(1.,report)
        try: rclpy.spin(node)
        except KeyboardInterrupt: pass
        finally:
            print(json.dumps(b.summary(time.time()*1000)),file=log)
            node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()

def verify():
    test()
    b=Bench()
    def tick(i,n,ok=True):
        t=1000+i*20
        b.history.append(dict(unix_ms=t,heartbeat=True,drive_fresh=True,steering_stream=True,
            three_valid=ok,online_mask=11,zero=1,reported_age_ms=dict.fromkeys(W,5),
            steering_deg=dict.fromkeys(W,0)))
        return b.update(dict(rx_unix_ms=t,continuous=True,seq=i,mcu_ms=i*20,
            counts=dict.fromkeys(W,n)|{'RL':123*i}),t+1)
    assert tick(0,0) is None
    assert tick(1,0)==(0,0,0)
    assert tick(2,10)[0]>0
    x=b.x
    assert tick(3,20,False) is None and b.partial
    assert tick(4,20)==(0,0,0) and b.x==x
    assert tick(5,10)[0]<0 and abs(b.x)<1e-10
    assert b.summary(1500)['state']=='drive timeout'
    print('PASS pose integration, reverse, gap rejection, recovery and timeout')


    b=Bench()
    for i in range(101):
        t=2000+i*20
        d=dict(rx_unix_ms=t,continuous=True,seq=i,mcu_ms=i*20,counts=dict.fromkeys((*W,'RL'),0))
        b.push(d,t)
        assert not list(b.drain(t))
        b.history.append(dict(unix_ms=t+3,heartbeat=True,drive_fresh=True,steering_stream=True,
            three_valid=True,online_mask=11,zero=1,reported_age_ms=dict.fromkeys(W,5),
            steering_deg=dict.fromkeys(W,0)))
        list(b.drain(t+5))
    assert b.accepted==100 and b.waited==101
    for i,delay in [(101,26),(102,65)]:
        b.push(dict(d,rx_unix_ms=t+20,seq=i,mcu_ms=i*20),t+20)
        t+=20
        assert not list(b.drain(t+delay))
    assert b.bad['health skew over 15ms']==1 and b.bad['drive older than 60ms']==1
    print('PASS delayed health, skew and stale drive rejection')

if __name__=='__main__':
    if '--self-test' in sys.argv: verify()
    else: run()
