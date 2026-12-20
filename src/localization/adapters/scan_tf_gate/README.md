# scan_tf_gate

Owns the LaserScan/TF timing adapter. Input /scan_raw, output /scan.
Waits for odom -> scan-frame TF at the original scan stamp; never restamps scans.
Launch: ros2 launch scan_tf_gate scan_tf_gate.launch.py use_sim_time:=true
