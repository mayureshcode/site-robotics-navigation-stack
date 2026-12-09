"""Shared PointCloud2 message construction utility."""
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

def _make_pointcloud2(points_xyz: np.ndarray, frame_id: str, stamp) -> PointCloud2:
    """Create a PointCloud2 from an Nx3 float32 array."""
    msg = PointCloud2()
    msg.header = Header()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp

    msg.height = 1
    msg.width = len(points_xyz)
    msg.is_dense = True
    msg.is_bigendian = False
    msg.point_step = 12  # 3 × float32
    msg.row_step = msg.point_step * msg.width

    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]

    msg.data = points_xyz.astype(np.float32).tobytes()
    return msg
