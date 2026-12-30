"""Receive-only SHERLOCK v1.5 / Steering_CAN_v4_5 ROS 2 telemetry."""
import json, struct, sys, time

W = ('FL','FR','RL','RR')
IDS = (*range(0x200,0x204),0x210,0x220,0x302,0x304,0x305,0x306)

class Decoder:
    def __init__(self):
        self.frames = {}
        self.pending = {}
        self.last = None
        self.incomplete = self.breaks = self.invalid = 0

    def feed(self, ident, data, t):
        if ident not in IDS:
            return
        if len(data)!=8 or (ident==0x220 and data[0]!=1):
            self.invalid += 1
            return
        if ident>=0x210:
            self.frames[ident] = (t,data)
            return
        count,seq,ms = struct.unpack('<iHH',data)
        for key in list(self.pending):
            if t-self.pending[key][0]>60:
                del self.pending[key]
                self.incomplete += 1
        key = seq,ms
        first,counts = self.pending.setdefault(key,(t,[None]*4))
        counts[ident-0x200] = count
        if None in counts:
            return
        del self.pending[key]
        continuous = False
        if self.last:
            prev,old,stamp = self.last
            continuous = ((seq-prev)%65536==1 and 0<(ms-old)%65536<300
                          and 0<=t-stamp<300)
            if not continuous:
                self.breaks += 1
        self.last = seq,ms,t
        return dict(rx_unix_ms=t,seq=seq,mcu_ms=ms,counts=dict(zip(W,counts)),
                    continuous=continuous,assembly_ms=t-first)

    def health(self,now):
        def recent(i,limit):
            stamp,data = self.frames.get(i,(-1e15,None))
            return data if 0<=now-stamp<limit else None
        a,s = recent(0x302,61),recent(0x306,61)
        angles = dict.fromkeys(W)
        raw = dict.fromkeys(W)
        if a and s and s[0]==s[7]==0 and s[2]==1:
            for i,v in enumerate(struct.unpack('<4h',a)):
                r = 0x304+i//2
                pair = recent(r,61)
                if i==2 or not pair or not s[1]&(1<<i):
                    continue
                stamps = [self.frames[k][0] for k in (0x302,0x306,r)]
                val = struct.unpack('<ii',pair)[i%2]
                if (max(stamps)-min(stamps)<=10 and s[3+i]+now-min(stamps)<=60
                        and v!=32767 and val!=2147483647):
                    angles[W[i]],raw[W[i]] = v/100,val
        status = recent(0x210,300)
        return dict(unix_ms=now, heartbeat=recent(0x220,300) is not None,
                    steering_stream=recent(0x302,300) is not None,
                    drive_fresh=self.last is not None and 0<=now-self.last[2]<=60,
                    drive_status=dict(zip(('mode','failsafe','overruns'),
                        struct.unpack('<BBH4x',status))) if status else None,
                    online_mask=s[1] if s else None,zero=s[2] if s else None,
                    reported_age_ms=dict(zip(W,s[3:7])) if s else None,
                    steering_deg=angles,steering_raw=raw,
                    three_valid=all(angles[w] is not None for w in ('FL','FR','RR')),
                    incomplete=self.incomplete,discontinuities=self.breaks,invalid=self.invalid)

def test():
    d=Decoder()
    p=struct.pack
    for seq,ms in [(65535,65530),(0,14)]:
        for i in range(4):
            out=d.feed(512+i,p('<iHH',-i,seq,ms),1000+20*(seq==0))
    assert out['continuous'] and out['counts']['RL']==-2
    for i in range(4):
        assert d.feed(512+i,p('<iHH',0,1,34+(i==3)),1040) is None
    d.feed(0x220,bytes([1])+bytes(7),1000)
    d.feed(0x302,p('<4h',100,-100,500,0),1020)
    d.feed(0x304,bytes(8),1021)
    d.feed(0x305,p('<ii',2147483647,0),1022)
    d.feed(0x306,bytes([0,15,1,10,10,255,10,0]),1023)
    h=d.health(1030)
    assert h['three_valid'] and h['steering_deg']==dict(FL=1,FR=-1,RL=None,RR=0)
    assert not d.health(1071)['three_valid'] and not d.health(1300)['heartbeat']
    d.feed(0x302,p('<4h',32767,0,0,0),1024)
    assert d.health(1025)['steering_deg']['FL'] is None
    d.feed(0x306,bytes(8),1026)
    assert not d.health(1027)['three_valid']
    print('PASS offline decoder checks')

def main():
    import can, rclpy
    from std_msgs.msg import String
    rclpy.init()
    node=rclpy.create_node('sherlock_can_rx')
    drive,health=[node.create_publisher(String,'/sherlock/'+name,10)
                  for name in ('drive_counts','health')]
    d=Decoder()
    try:
        with can.Bus(interface='socketcan',channel='can0',ignore_config=True,
                      can_filters=[dict(can_id=i,can_mask=2047,extended=False) for i in IDS]) as bus:
            def poll():
                for _ in range(128):
                    m=bus.recv(0)
                    if m is None:
                        break
                    if m.is_extended_id or m.is_error_frame or m.is_remote_frame or m.is_fd:
                        continue
                    row=d.feed(m.arbitration_id,bytes(m.data),m.timestamp*1000)
                    if row:
                        drive.publish(String(data=json.dumps(row)))
            def report():
                health.publish(String(data=json.dumps(d.health(time.time()*1000))))
            node.create_timer(.005,poll)
            node.create_timer(.02,report)
            print('Listening on can0. Ctrl+C to exit.',flush=True)
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    if sys.argv[1:]==['--self-test']:
        test()
    else:
        main()
