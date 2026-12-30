"""SHERLOCK RADO passive Classic CAN diagnostics. Run from project root."""
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
import re
import socket
import struct
import subprocess
import time

NET = Path('/sys/class/net')
CAN = NET / 'can0'
EXPECTED = {'200','201','202','203','302'}

def snapshot(folder, label):
    result = subprocess.run(['ip','-details','-statistics','link','show','can0'],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (folder / (label+'.txt')).write_text(result.stdout)
    if result.returncode:
        raise RuntimeError(result.stdout)
    stats = {name:int((CAN/'statistics'/name).read_text())
             for name in ('rx_packets','rx_errors','rx_dropped','rx_missed_errors','tx_packets')}
    return result.stdout, stats

def capture(bus, log, seconds=60):
    counts = Counter()
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        bus.settimeout(max(0.000001,end-time.monotonic()))
        try:
            raw, _, flags, _ = bus.recvmsg(72)
        except socket.timeout:
            break
        if flags & socket.MSG_DONTROUTE:
            continue
        ident, size, data = struct.unpack('=IB3x8s',raw)
        if ident & 0x20000000:
            continue
        key = format(ident & 0x1fffffff,'08X' if ident & 0x80000000 else '03X')
        remote = bool(ident & 0x40000000)
        payload = 'R'+str(size) if remote else data[:size].hex().upper()
        log.write(f'({time.time():.6f}) can0 {key}#{payload}\n')
        counts[key,remote] += 1
    return counts

def run(folder, report):
    if not CAN.exists():
        raise RuntimeError('can0 absent. Available interfaces: '+', '.join(sorted(p.name for p in NET.iterdir())))
    before, first = snapshot(folder,'before')
    report.append(before)
    if not int((CAN/'flags').read_text(),16)&1 or 'BUS-OFF' in before:
        raise RuntimeError('can0 is down or bus-off. Check controller status.')
    if not re.search(r'\bbitrate\s+500000\b',before) or int((CAN/'mtu').read_text())!=16:
        raise RuntimeError('Expected Classic CAN at 500000 bit/s. Verify controller settings.')
    print('Listening for 60 seconds in',folder,flush=True)
    with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
        bus.bind(('can0',))
        with (folder/'frames.log').open('x') as log:
            counts = capture(bus,log)
    report.append('60 s capture complete. External frames by hex ID, type, count and mean Hz')
    for key,remote in sorted(set(counts)|{(k,False) for k in EXPECTED}):
        n = counts[key,remote]
        report.append(f"0x{key} {'RTR' if remote else 'data'} {n} {n/60:.4f} Hz")
    missing = sorted(k for k in EXPECTED if not counts[k,False])
    report.append('Expected standard data IDs missing: '+(', '.join(missing) or 'none'))
    after,last = snapshot(folder,'after')
    delta = {k:last[k]-first[k] for k in first}
    report.extend(['Interface counter changes: '+str(delta),after])
    if any(delta[k] for k in ('rx_errors','rx_dropped','rx_missed_errors')) or 'BUS-OFF' in after:
        report.append('Reception impaired. Check bus errors, timing, termination and receiver load.')
    if not counts:
        report.append('No external frames observed. Verify broadcasting with an independent analyzer, then check transceiver enable, RX pinmux and wiring.')
    elif missing:
        report.append('Check sender ID mapping, standard vs extended format and broadcast settings.')
    else:
        report.append('All five expected IDs observed. Payload mapping still requires verification.')

if __name__=='__main__':
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder = Path.cwd()/'runs'/'phase04_can'/stamp
    folder.mkdir(parents=True)
    report = ['SHERLOCK RADO Phase 4.1 '+stamp]
    try:
        run(folder,report)
    except (OSError,RuntimeError,KeyboardInterrupt) as error:
        report.append('Diagnostic incomplete: '+str(error))
        if not CAN.exists():
            report.append('Capture did not start. IDs, rates, current bus state and RX counters unmeasured. Run on the Jetson with can0.')
        raise SystemExit(1)
    finally:
        output = folder/'report.txt'
        output.write_text('\n'.join(report)+'\n')
        print(output.read_text(),output)
