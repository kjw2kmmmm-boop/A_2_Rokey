"""실행 중인 시연 GUI에서 지도 기준을 연결한다."""
import builtins
from pathlib import Path

import omni.usd
from geometry_msgs.msg import TransformStamped
from pxr import Sdf
from tf2_ros import StaticTransformBroadcaster


stage = omni.usd.get_context().get_stage()
_, _, _, _, node, _, _ = builtins._staged_n1_runtime
directory = Path.cwd()
assert (directory / 'delivery_gui.py').is_file()  # run from this folder
assert Path(stage.GetRootLayer().realPath).resolve() == (directory.parents[2] / 'isaac_sim/scenes/forklift_navigation_review.usda').resolve()
nav_source = directory.parents[2] / 'scenes/ridgeback_m0609_navigation.usda'
authored = Sdf.Layer.FindOrOpen(str(nav_source))
origin = authored.GetAttributeAtPath('/ridgeback.xformOp:translate').default
rotation = authored.GetAttributeAtPath('/ridgeback.xformOp:orient').default
transform = TransformStamped()
transform.header.stamp = node.get_clock().now().to_msg()
transform.header.frame_id = 'map'
transform.child_frame_id = 'odom'
transform.transform.translation.x = float(origin[0])
transform.transform.translation.y = float(origin[1])
(transform.transform.rotation.x, transform.transform.rotation.y,
 transform.transform.rotation.z) = map(float, rotation.GetImaginary())
transform.transform.rotation.w = float(rotation.GetReal())
broadcaster = StaticTransformBroadcaster(node)
broadcaster.sendTransform(transform)
builtins._rehearsal_map_odom_broadcaster = broadcaster

with (directory / 'rehearsal.log').open('a') as log:
    log.write(f'REHEARSAL_MAP_ODOM {float(origin[0])} {float(origin[1])}\n')
