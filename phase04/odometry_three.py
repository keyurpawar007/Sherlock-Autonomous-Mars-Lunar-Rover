"""Offline body velocity for SHERLOCK v1.5 and Steering_CAN_v4_5.
Use synchronized snapshots and measured effective contact points in base_link
(x forward, y left, metres). No CAN I/O or motor commands.
"""
from math import cos, sin, radians, pi, hypot, isfinite

def estimate(previous, current, angles, status, geometry, *, frame_age_ms,
             max_residual_mps, max_age_ms=60):
    """Drive snapshots are (seq, mcu_ms, [FL, FR, RL, RR] counts).
    angles and status are 8-byte 302 and 306 payloads for current snapshot.
    Caller verifies frame alignment, supplies worst frame age including skew.
    geometry[wheel] = (x, y, rolling_diameter_m, verified_ccw_sign).
    Raises ValueError on unusable data. Do not publish a zero on failure.
    """
    import struct
    seq0, time0, counts0 = previous
    seq1, time1, counts1 = current
    dt = (time1-time0) % 65536
    if (seq1-seq0)%65536 != 1 or not 0 < dt < 300:
        raise ValueError('Drive discontinuity')
    if len(angles)!=8 or len(status)!=8 or len(counts0)!=4 or len(counts1)!=4:
        raise ValueError('Incomplete snapshot')
    if status[0] or status[7] or status[2]!=1:
        raise ValueError('Check v4.5 status and zero capture')
    if not (0 <= frame_age_ms <= max_age_ms < 255 and
            isfinite(max_residual_mps) and max_residual_mps > 0):
        raise ValueError('Stale frames or invalid limits')
    values = struct.unpack('<4h',angles)
    points=[]
    for i,name in [(0,'FL'),(1,'FR'),(3,'RR')]:
        if not status[1] & (1<<i) or status[3+i]+frame_age_ms>max_age_ms or values[i]==32767:
            raise ValueError(name+' steering unavailable')
        x,y,diameter,sign=geometry[name]
        if not all(map(isfinite,(x,y,diameter))) or diameter<=0 or sign not in (-1,1):
            raise ValueError('Invalid geometry or sign')
        delta=(counts1[i]-counts0[i]+2**31)%2**32-2**31
        speed=delta*pi*diameter*1000/(9412*dt)
        angle=radians(values[i]*sign/100)
        points.append((x,y,speed*cos(angle),speed*sin(angle)))
    # Least squares under the no-slip, fixed contact point approximation.
    cx,cy,cu,cv=[sum(col)/3 for col in zip(*points)]
    spread=sum((x-cx)**2+(y-cy)**2 for x,y,u,v in points)
    if spread<1e-9:
        raise ValueError('Degenerate geometry')
    yaw=sum((x-cx)*(v-cv)-(y-cy)*(u-cu) for x,y,u,v in points)/spread
    vx,vy=cu+yaw*cy,cv-yaw*cx
    residual=max(hypot(u-vx+yaw*y,v-vy-yaw*x) for x,y,u,v in points)
    if not isfinite(residual) or residual>max_residual_mps:
        raise ValueError('Wheel velocities disagree')
    return dict(vx_mps=vx,vy_mps=vy,yaw_rad_s=yaw,max_residual_mps=residual)

def load_geometry(path):
    """Read straight-ahead contact centres in base_link and convert mm to m."""
    import csv
    geometry = {}
    with open(path, newline='', encoding='utf-8-sig') as source:
        for row in csv.DictReader(source):
            wheel = row['wheel']
            if wheel not in ('FL', 'FR', 'RR') or wheel in geometry:
                raise ValueError('Unexpected or duplicate wheel')
            x, y, diameter = (float(row[field])/1000 for field in
                              ('x_mm', 'y_mm', 'rolling_diameter_mm'))
            sign = int(row['ccw_sign'])
            if sign not in (-1, 1) or diameter <= 0 or not all(map(isfinite, (x,y,diameter))):
                raise ValueError('Invalid geometry for '+wheel)
            geometry[wheel] = (x, y, diameter, sign)
    if len(geometry)!=3 or geometry['FL'][1]<=geometry['FR'][1] or geometry['FR'][0]<=geometry['RR'][0]:
        raise ValueError('Check wheel positions and base_link axes')
    return geometry
