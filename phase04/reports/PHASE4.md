# SHERLOCK RADO Phase 4 CAN bench record

## Current decision · 30 December 2026, 22:30 IST

Team update supersedes the historical notes below. STM32 v1.5, Steering_CAN_v4_5, Modbus FL/FR/RL/RR = 1/2/3/4. Discard per-wheel results from before 20:28 IST due to crossed FL/RL. Drive calibration retained at 9412 counts per output turn, all polarities +1.

FL, FR, RR bench calibration complete to visual precision ±1°. Physical ±0.5° target unverified. Raw-derived tracking within 0.012° of command. Use steering_calibration_20261230_220536.csv excluding RR trial 1 step 2. Reject 203346 and 215523 runs. RL motion-only 222326 does not provide encoder feedback.

Phase 4.3 offline estimator uses synchronized FL, FR, RR only. Log RL drive counts separately. No RL proxy. Reject missing, stale, unzeroed or inconsistent inputs. Skip invalid wheel updates and flag degraded state. Proposed 60 ms age limit requires validation. Confirm mounted steering signs, wheel coordinates, effective diameters and pivot offsets before physical use.

## Phase 4.4 · Nominal geometry recorded

All dimensions in mm. Wheelbase 1200, both tracks 750, outside tyre diameter 300, overall length 1500, width 900. Ground to underside of chassis is 475 mm (0.475 m). Wheel centre assumed 10 mm outward from steering axis on each side, with zero longitudinal offset assumed. Pivot Y = ±365 mm, spacing 730 mm. Keep offsets out of straight wheel centre measurements.

Assume a centred base_link between axle midpoints, X forward and Y left. Straight wheel centres FL (+600,+375), FR (+600,−375), RL (−600,+375), RR (−600,−375). RL excluded from estimator. Nominal travel 942.48 mm/rev. Fill blank rolling diameters from loaded travel divided by turns and pi. Set each mounted ccw_sign to +1 if positive feedback means counterclockwise viewed from above, otherwise −1. Verify actual base_link and account for pivot movement before turning tests.

 In parallel, obtain a v4.5 five-minute baseline and ESP32 stats. Measure joint usable coverage and longest interruption. Individual availability reported near 80%. IMU mounting/specs and safety checks remain pending.

## Phase 4.5 · Receive-only ROS 2 bridge

phase45.py publishes JSON std_msgs/String on /sherlock/drive_counts per complete seq and MCU time, and /sherlock/health at 50 Hz. Health repeats latest data. Three_valid checks FL, FR, RR steering only. RL steering stays null. Proposed 10 ms steering frame alignment and 60 ms age limits need bench validation. Timestamps use Jetson Unix milliseconds. Topics are asynchronous and require alignment before fusion. No odometry or motor control. Offline checks only. Next verify topics against a stationary v4.5 recording and ESP32 statistics.

## Historical notes only


## 30 December 2026 · Current handover for Jetson Codex

Electronics reports Phase 4.1 drive bench mapping and calibration complete on STM32 SHERLOCK v1.5. Apply these settings in the Jetson project. The cloud record uses the team summary. Source CSV verification and deployment remain pending.

| Wheel | CAN | Encoder sign | Mean counts/output turn |
|---|---|---:|---:|
| FL | 0x200 | +1 | 9400.1 |
| FR | 0x201 | +1 | 9392.0 |
| RL | 0x202 | +1 | 9413.5 |
| RR | 0x203 | +1 | 9397.9 |

All channels independent, forward positive, reverse negative. Positive 0x110 RPM means forward on every wheel. Use encoder deltas for odometry because open-loop speed varies up to about 20% between motors. Decode little-endian int32 counts, uint16 sequence and uint16 MCU milliseconds together every 20 ms. Handle sequence and time rollover (65.536 s for time).

Keep **9,412 counts per output turn**. The bench test used 10 turns × 3 trials × 2 directions × 4 wheels. Mean 9,400.9 (−0.12%), largest wheel mean deviation 0.21%, worst trial 0.56%. Team attributes variation to manual timing. Motors were off the rover. Keep rolling diameter configurable until measured.

Use only these files under ~/SHERLOCK_RADO_DEV/runs/phase04_drive_calibration/ for this run:

- drive_calibration_20261230_162319.csv
- can_drive_log_20261230_162319.csv
- mapping_direction_20261230_162209.csv
- drive_calibration_summary.csv

Ignore mapping files dated 20261230 with times 151627, 160057, 160737, 161525 and 161855.

**Phase 4.2** — Capture the five-minute Steering_CAN_v4_1 stationary baseline with synchronized ESP32 statistics, then calibrate FL, FR and RR. Exclude RL steering from calibration and odometry. Never substitute RR. RL reports 0x7FFF in 302, 0x7FFFFFFF in 305 and bit 2 clear in the 306 online mask. Firmware handles swapped Modbus addresses 1 and 3. Preserve physical CAN order. Byte 7 of 306 is zero. Decode 302 in 0.01° CCW positive. Angle in degrees = −(raw − raw_zero) × 360 / 20000.

Passive reception only unless the operator explicitly authorizes motion in that session. drive_calibration_can_v2.py actuates motors. Keep it and all motion commands including 0x110, 0x131 and 0x132 disabled.

## Historical stationary baseline

**CAN frame counts passed. Four-wheel calibration remains open.** RL steering was estimated in every sample. Exclude it from calibration and odometry tuning. FL, FR and RR were simultaneously online for 2,776 of 3,000 samples (92.53%). At least one additional channel was offline for 224 samples (7.47%).

Source: Jetson terminal screenshots for the 60-second capture at `~/SHERLOCK_RADO_DEV/runs/phase04_calibration/steering_baseline_20261230_133932.log` (1.2 MB displayed). The earlier `live_20261230_132213.log` (728 KB) is separate. Raw logs remain on the Jetson. Counts support average rates only. Timing gaps and outage durations require timestamp analysis.

The later interface snapshot confirmed recovery at 500 kbit/s, UP, ERROR-ACTIVE, restart 100 ms. Cumulative RX was 567,552 packets and 4,540,416 bytes with zero reported errors, drops, missed packets and bus-off events. TX was zero.

### CAN totals · 25,200 frames

| Hex IDs | Feedback | Frames per ID | Mean Hz per ID |
|---|---|---:|---:|
| 200, 201, 202, 203 | Drive FL, FR, RL, RR | 3,000 | 50 |
| 210, 220 | Drive status, heartbeat | 600 | 10 |
| 302 | Steering angles | 3,000 | 50 |
| 304, 305 | Front and rear raw counts | 3,000 | 50 |
| 306 | Steering validity | 3,000 | 50 |

### Steering validity · 0x306

Bytes 0–2 indicate estimated channels, online channels and zero capture. Remaining bytes were zero. All 3,000 samples flagged RL estimated and zero captured.

| Hex bytes | Samples | Online |
|---|---:|---|
| 04 03 01 | 87 | FL, FR |
| 04 08 01 | 1 | RR |
| 04 09 01 | 46 | FL, RR |
| 04 0A 01 | 90 | FR, RR |
| 04 0B 01 | 2776 | FL, FR, RR |

| Wheel | Online | Offline | Availability |
|---|---:|---:|---:|
| FL | 2909 | 91 | 96.97% |
| FR | 2953 | 47 | 98.43% |
| RL | 0 | 3000 | 0.00% |
| RR | 2913 | 87 | 97.10% |

### Stationary payload counts

| ID | Little-endian payload | Frames |
|---|---|---:|
| 302 | 0000000000000000 | 2,776 |
| 302 | 000000000000FF7F | 87 |
| 302 | 0000FF7F00000000 | 46 |
| 302 | FF7F000000000000 | 90 |
| 302 | FF7FFF7F00000000 | 1 |
| 304 | 0000000000000000 | 2,863 |
| 304 | 00000000FFFFFF7F | 46 |
| 304 | FFFFFF7F00000000 | 90 |
| 304 | FFFFFF7FFFFFFF7F | 1 |
| 305 | FFFFFF7F00000000 | 2,913 |
| 305 | FFFFFF7FFFFFFF7F | 87 |

All available measured channels stayed at zero in the reported distributions. Unknown angles (0x7FFF) and offline raw counts (0x7FFFFFFF) match the FL, FR and RR offline totals. RL remained estimated at zero with offline raw counts throughout. These aggregate counts cannot establish frame-by-frame alignment.

A live sample showed 0° on all four channels, raw FL/FR/RR zero and RL 0x7FFFFFFF. RL's displayed zero was a command estimate. Physical straight-ahead alignment remains unverified.

## Remaining work in order

- [ ] Inspect time-ordered 302/304/305/306 values for drift, unknowns and consecutive offline periods. Reject stale, offline or estimated samples. Check 220 and 302 for gaps of 300 ms or longer.
- [ ] Electronics team to repair RL address 3 and investigate FL/FR/RR polling, timeouts and CRC counters. Repeat baseline and confirm stable 00 0F 01 with valid raw counts.
- [ ] Check drive snapshot sequences, MCU timestamps, rollover and wheel signs. Verify 9,412 counts per wheel revolution independently.
- [ ] Verify steering offsets, direction and repeatability against measured 0°, ±15°, ±30°, ±45° and return to zero. Nominal scale is 20,000 counts per pivot revolution. Verify updated test script safeguards and physical power cutoff before powered testing.
- [ ] Measure rolling radii, track widths, wheelbase, pivot offsets and sensor transforms. Integrate valid feedback into ROS 2 wheel odometry.
- [ ] Validate IMU units, axes, gaps and clock synchronization. Check EKF localization against measured motion, then LiDAR mapping, costmaps and supervised Nav2 validation.

## Earlier observations before recovery

- STM32 heartbeat 0x220 showed 01 00 00 00 00 00 00 00 at approximately 10 Hz. Visible timestamps ran from 1798562427.754726 to 1798562432.854341. This observation predates the outage.
- Steering 0x302 repeatedly showed FF 7F FF 7F FF 7F FF 7F. All four angles were unknown. Exclude from odometry.

## Steering_CAN_v4_1 · pending five-minute capture

Electronics reports v4_1 installed. The previous mask distribution belongs to older firmware. Byte 0 of 306 is now reserved zero. Byte 1 is the online mask, byte 2 is zero-captured, bytes 3–6 are FL/FR/RL/RR ages in ms (255 = at least 255 ms or never read). RL steering remains excluded, offline with age 255 and unknown angle and raw count. Firmware retries RL once per second. All four drive encoders remain in scope.

Run baseline_v41.py on Jetson with the team taking aligned serial statistics. Compare FL/FR/RR availability and ages against the earlier availability figures. Use serial statistics for actual polling rates, errors and latency. Drive bench results are recorded above. CAN replaces the USB log.
