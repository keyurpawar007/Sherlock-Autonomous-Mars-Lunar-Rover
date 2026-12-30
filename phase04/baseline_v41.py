"""Receive-only SHERLOCK RADO baseline for Steering_CAN_v4_1."""
import csv
import re
import shutil
import struct
import subprocess
import tempfile
import time
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path

WHEELS = ('FL','FR','RL','RR')
RATES = {i:50 for i in (0x200,0x201,0x202,0x203,0x302,0x304,0x305,0x306)}
RATES.update({0x210:10,0x220:10})
SECONDS = 300

def utc():
    return datetime.now(timezone.utc).isoformat()

def status():
    return subprocess.check_output(['ip','-details','-statistics','link','show','can0'],text=True)

def analyze(folder, start, end):
    times = defaultdict(list)
    ages = [[] for _ in WHEELS]
    online = Counter()
    invalid_angle = Counter()
    offline_raw = Counter()
    flags = Counter()
    bad = Counter()
    with (folder/'ages.csv').open('w',newline='') as f, (folder/'frames.log').open() as log:
        writer = csv.writer(f)
        writer.writerow(['unix_s','online_mask_hex','zero_captured',*[w+'_age_ms_capped' for w in WHEELS]])
        for line in log:
            stamp,_,frame = line.split()
            code,_,payload = frame.partition('#')
            if len(code)!=3:
                continue
            cid = int(code,16)
            if cid not in RATES:
                continue
            data = bytes.fromhex(payload)
            if len(data)!=8 or (cid==0x220 and data[0]!=1):
                bad[code]+=1
                continue
            times[cid].append(float(stamp[1:-1]))
            if cid==0x306:
                reserved,mask,zero = data[:3]
                flags[reserved,mask,zero]+=1
                writer.writerow([stamp[1:-1],f'{mask:02X}',zero,*data[3:7]])
                for i,age in enumerate(data[3:7]):
                    ages[i].append(age)
                    online[i]+=bool(mask & (1<<i))
            elif cid==0x302:
                for i,v in enumerate(struct.unpack('<4h',data)):
                    invalid_angle[i]+=v==32767
            elif cid in (0x304,0x305):
                for i,v in enumerate(struct.unpack('<2i',data),0 if cid==0x304 else 2):
                    offline_raw[i]+=v==2147483647
    lines=['Steering_CAN_v4_1 | 300 s | CAN publication rates',
           'ID  frames  expected  mean_Hz  max_gap_ms_including_edges']
    for cid in sorted(RATES):
        ts=times[cid]
        stamps=[start,*ts,end]
        gap=max(b-a for a,b in zip(stamps,stamps[1:]))
        lines.append(f'{cid:03X} {len(ts):7} {RATES[cid]*SECONDS:9} {len(ts)/SECONDS:8.2f} {gap*1000:9.2f}')
        if cid in (0x220,0x302) and gap>=0.3-1e-6:
            lines.append(f'WARNING {cid:03X} timeout observed')
    lines.append(f'Invalid DLC or heartbeat counts {dict(bad)}')
    for key,n in sorted(flags.items()):
        lines.append(f'306 bytes 0-2 {bytes(key).hex().upper()} x {n}')
    if any(k[0] for k in flags):
        lines.append('WARNING byte 0 nonzero. Verify firmware before interpreting ages.')
    lines.append('Age 255 means >=255 ms or never read. True polling Hz requires ESP32 statistics.')
    for i,w in enumerate(WHEELS):
        a=sorted(ages[i])
        if not a:
            lines.append(w+' missing 306 status')
            continue
        n=len(a)
        raw_n=len(times[0x304+i//2])
        lines.append(f'{w} online {online[i]}/{n} ({100*online[i]/n:.2f}%) age p95/max {a[(95*n-1)//100]}/{a[-1]} ms, age255 {a.count(255)}, unknown angle {invalid_angle[i]}/{len(times[0x302])}, offline raw {offline_raw[i]}/{raw_n}')
    lines.append('Exclude RL steering. Keep all four drive channels. Verify independent reference positions before calibration.')
    if online[2] or ages[2].count(255)!=len(ages[2]) or invalid_angle[2]!=len(times[0x302]) or offline_raw[2]!=len(times[0x305]):
        lines.append('WARNING RL differs from reported offline state.')
    report='\n'.join(lines)
    (folder/'report.txt').write_text(report+'\n')
    print(report)

def main():
    import can
    before=status()
    if not re.search(r'\bbitrate 500000\b',before) or 'state UP' not in before or 'BUS-OFF' in before:
        raise SystemExit(before+'Check can0 settings with electronics team.')
    root=Path.home()/'SHERLOCK_RADO_DEV/runs/phase04_calibration'
    root.mkdir(parents=True,exist_ok=True)
    folder=Path(tempfile.mkdtemp(prefix=time.strftime('v41_%Y%m%d_%H%M%S_'),dir=root))
    (folder/'before.txt').write_text(before)
    print(folder)
    input('Stationary bench, actuation disabled. Press Enter with ESP32 team ready. ')
    with (folder/'window.txt').open('w') as window, (folder/'frames.log').open('w') as log, can.Bus(interface='socketcan',channel='can0',ignore_config=True) as bus:
        start=time.time()
        deadline=time.monotonic()+SECONDS
        print('START ESP32 stats',utc(),flush=True)
        print('START',start,utc(),file=window,flush=True)
        count=0
        progress=30
        while True:
            left=deadline-time.monotonic()
            if left<=0:
                break
            if SECONDS-left>=progress:
                print(progress,'seconds elapsed, frames',count,flush=True)
                log.flush()
                progress+=30
            msg=bus.recv(timeout=min(left,0.25))
            if msg is None or not msg.is_rx or msg.is_error_frame or msg.is_remote_frame:
                continue
            code=format(msg.arbitration_id,'08X' if msg.is_extended_id else '03X')
            log.write(f'({msg.timestamp:.6f}) can0 {code}#{msg.data.hex().upper()}\n')
            count+=1
        end=time.time()
        print('END — save ESP32 statistics now',utc(),flush=True)
        print('END',end,utc(),file=window)
    try:
        after=status()
    except subprocess.CalledProcessError:
        after='Interface unavailable at end'
    (folder/'after.txt').write_text(after)
    analyze(folder,start,end)
    print('Upload',shutil.make_archive(str(folder),'zip',folder))

if __name__=='__main__':
    main()
