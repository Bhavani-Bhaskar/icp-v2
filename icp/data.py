"""MCAP extraction. Sensor cache and evaluation reference are separate artifacts."""
from pathlib import Path
import json
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2, NavSatFix
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from sensor_msgs_py import point_cloud2
from scipy.spatial.transform import Rotation
from .geometry import pose

LIDAR = '/point_cloud_raw'
IMU = '/zed2i/zed_node/imu/data_raw'


def stamp(m):
    """Convert a ROS message header timestamp to seconds."""
    return m.header.stamp.sec + m.header.stamp.nanosec*1e-9


def messages(path, topics):
    """Yield selected serialized messages from an MCAP ROS bag."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while reader.has_next():
        yield reader.read_next()


def extract(path, output):
    """Extract sensor events and keep references in a separate artifact."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    imu, indices, refs, gps, events = [], [], [], [], []
    edges = {}
    frame_names = {}
    count = 0
    with (output/'points.bin').open('wb') as stream:
        for topic, raw, received in messages(path, [LIDAR, IMU, '/odom', '/gps/filtered', '/tf_static']):
            arrival = received*1e-9
            if topic == LIDAR:
                m = deserialize_message(raw, PointCloud2)
                names = [f.name for f in m.fields]
                if 'time' not in names:
                    raise ValueError('No per-point time field')
                a = point_cloud2.read_points(m, field_names=['x', 'y', 'z', 'time'], skip_nans=False)
                a = np.column_stack([a[x].reshape(-1) for x in ['x', 'y', 'z', 'time']]).astype('<f4')
                stream.write(a.tobytes())
                indices.append([stamp(m), arrival, count, len(a)])
                events.append([arrival, 1, len(indices)-1])
                count += len(a)
                frame_names['lidar'] = m.header.frame_id
                if len(indices) % 1000 == 0:
                    print('extracted scans', len(indices), flush=True)
            elif topic == IMU:
                m = deserialize_message(raw, Imu)
                imu.append([stamp(m), arrival, m.angular_velocity.x, m.angular_velocity.y,
                            m.angular_velocity.z, m.linear_acceleration.x,
                            m.linear_acceleration.y, m.linear_acceleration.z])
                events.append([arrival, 0, len(imu)-1])
                frame_names['imu'] = m.header.frame_id
            elif topic == '/odom':
                m = deserialize_message(raw, Odometry)
                p, q = m.pose.pose.position, m.pose.pose.orientation
                refs.append([stamp(m), arrival, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
                frame_names['reference'] = [m.header.frame_id, m.child_frame_id]
            elif topic == '/gps/filtered':
                m = deserialize_message(raw, NavSatFix)
                gps.append([stamp(m), arrival, m.latitude, m.longitude, m.altitude, m.status.status])
            else:
                for t in deserialize_message(raw, TFMessage).transforms:
                    # Whitelist mounting edges; no map, odom, ECEF or GPS-derived transforms.
                    if (t.header.frame_id, t.child_frame_id) in [('base_link','laser_link'), ('base_footprint','base_link')]:
                        v, q = t.transform.translation, t.transform.rotation
                        key = 'base_lidar' if t.child_frame_id == 'laser_link' else 'footprint_base'
                        edges[key] = pose(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(), [v.x,v.y,v.z]).tolist()
    np.savez(output/'sensors.npz', imu=np.array(imu), scans=np.array(indices), events=np.array(events))
    np.savez(output/'references.npz', odom=np.array(refs), gps=np.array(gps))
    # Clock estimate uses only the first 20 messages, never future pose information.
    offsets = {name: float(np.median(np.array(rows)[:20, 1]-np.array(rows)[:20, 0]))
               for name, rows in [('imu', imu), ('lidar', indices)]}
    meta = dict(source=str(Path(path).resolve()), frames=frame_names, mounting=edges,
                clock_offsets_s=offsets, clock_policy='first 20 receipt-minus-header samples; assumes approximately constant transport delay',
                point_time_policy='relative seconds; header end convention assumed from arrival timing; deskew disabled by default pending driver verification',
                imu_extrinsic='missing in recorded TF; sensor-only rotation calibration, no translation claim')
    (output/'metadata.json').write_text(json.dumps(meta, indent=2))
    print('extraction complete', output, flush=True)
