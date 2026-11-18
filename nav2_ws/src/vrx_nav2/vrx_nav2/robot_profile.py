"""Local navigation camera-rate profile; never edits installed VRX source."""
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory


def set_camera_rate(urdf, rate):
    if not math.isfinite(rate) or rate <= 0 or rate > 30:
        raise ValueError('camera_rate must be greater than 0 and at most 30 Hz')
    root = ET.fromstring(urdf)
    cameras = [s for s in root.iter('sensor') if s.get('type') == 'camera']
    if not cameras:
        raise ValueError('No camera sensors found in the installed VRX model')
    for sensor in cameras:
        update = sensor.find('update_rate')
        if update is None:
            raise ValueError('Camera lacks explicit update_rate: '+sensor.get('name', ''))
        update.text = str(rate)
    return ET.tostring(root, encoding='unicode')


def prepare_robot(directory, rate):
    xacro = Path(get_package_share_directory('wamv_gazebo'))/'urdf/wamv_gazebo.urdf.xacro'
    # Same arguments used by the installed VRX model generator.
    generated = subprocess.run(['xacro', str(xacro), 'namespace:=wamv', 'locked:=true',
        'vrx_sensors_enabled:=true', 'thruster_config:=H'], check=True, capture_output=True, text=True)
    target = Path(directory)/'navigation_robot.urdf'
    target.write_text(set_camera_rate(generated.stdout, rate))
    return str(target)


def navigation_sensor_specs(sdf_text):
    """Read calibrated sensor geometry from converted SDF, never model pose data."""
    model = ET.fromstring(sdf_text).find('model')
    specs = {}
    kinds = {'imu': 'imu', 'navsat': 'gps', 'gpu_ray': 'lidar', 'gpu_lidar': 'lidar'}
    for link in model.findall('link'):
        for sensor in link.findall('sensor'):
            kind = kinds.get(sensor.get('type'))
            if kind is None:
                continue
            if kind in specs:
                raise ValueError('Expected one navigation sensor of type '+kind)
            pose = sensor.find('pose')
            if pose is not None and pose.get('relative_to'):
                raise ValueError('Sensor pose must be resolved relative to its link')
            values = [float(v) for v in (sensor.findtext('pose') or '0 0 0 0 0 0').split()]
            if len(values) != 6 or not all(math.isfinite(v) for v in values):
                raise ValueError('Invalid sensor mounting pose')
            link_name, name = link.get('name'), sensor.get('name')
            specs[kind] = {'parent': 'wamv/'+link_name, 'child': 'wamv/'+link_name+'/'+name,
                           'pose': values, 'topic': '/world/sydney_regatta/model/wamv/link/'+link_name+'/sensor/'+name}
    if set(specs) != {'imu', 'gps', 'lidar'}:
        raise ValueError('IMU, GPS and GPU LiDAR must all be present')
    return specs
