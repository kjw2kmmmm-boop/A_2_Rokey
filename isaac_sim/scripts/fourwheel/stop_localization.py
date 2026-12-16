"""Fresh stationary AMCL evidence gate; no ROS/Isaac imports."""
import math

def settled_evidence(scan, cutoff_ns, clock_ns, amcl_ns, frame, amcl_pose, covariance):
    if frame!='map' or not cutoff_ns<amcl_ns<=clock_ns+100_000_000:return None
    if not 0<=clock_ns-amcl_ns<=3_000_000_000:return None
    # AMCL's team transform_tolerance=1s future-dates map->odom.
    if scan['stamp_ns']<amcl_ns+1_000_000_000:return None
    if not -100_000_000<=clock_ns-scan['stamp_ns']<=750_000_000:return None
    if not all(map(math.isfinite,(*amcl_pose,*covariance,*scan['position_xy_m'],scan['map_yaw_rad']))):return None
    if any(c<0 for c in covariance):return None
    delta=math.dist(amcl_pose[:2],scan['position_xy_m'])
    a=amcl_pose[2]-scan['map_yaw_rad'];dh=abs(math.atan2(math.sin(a),math.cos(a)))
    if delta>.025 or dh>math.radians(2):return None
    # Corrections consume actual post-stop AMCL pose, not just an extrapolated TF.
    return {**scan,'position_xy_m':list(amcl_pose[:2]),'map_yaw_rad':amcl_pose[2],
            'amcl_stamp_ns':amcl_ns,'amcl_covariance_diag':list(covariance),
            'amcl_tf_position_delta_m':delta,'amcl_tf_yaw_delta_rad':dh}
