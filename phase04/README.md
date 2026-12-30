# SHERLOCK RADO Phase 4.6C bench checkpoint

Standalone cloud files only. Jetson project history and live logs remain separate. Latest bench results from operator screenshots supersede the earlier reports. The two incomplete cloud diagnostics had no can0.

ROS 2 Humble bench workflow uses phase45.py and phase46c.pyz in separate terminals. Earlier versions are retained for comparison. Run each with --self-test for offline checks. Keep actuation disabled. No EKF or navigation deployment.

Stationary publication reached 39.678 Hz with a 179 ms maximum observed interval. Quality snapshot showed 3400 accepted, 950 rejected, zero position and a drive timeout. Investigate recurring gaps before motion validation. FL, FR and RR steering only. RL steering excluded. Nominal tyre diameter 300 mm, wheelbase 1200 mm and tracks 750 mm. Confirm loaded diameter, steering signs and pivot geometry. Covariance is provisional.
