import rclpy
from rclpy.node import Node
import numpy as np
import glob
import re
import laspy
from scipy.spatial.transform import Rotation

from photon_flight_database_3D.gps_utils import gps_offsets_per_scan

# credit and learning https://electronic-python.readthedocs.io/en/latest/vpython/yaw_pitch_roll.html

class ConversionNode(Node):

    COLUMN_T, COLUMN_ANGLE, COLUMN_RANGE = 8, 0, 1
    COLUMN_QUATER, COLUMN_GPS = np.s_[2:5], np.s_[7:9]
    BIAS_SECONDS = 3.0
    TIMESTAMP_JITTER_SECONDS = 0.05
    MAX_GYRO_INTEGRATION_GAP = 0.5
    GRAVITY = 9.80665
    ACCEL_GRAVITY_TOLERANCE = 0.2
    ATTITUDE_CORRECTION_TAU = 2.0
    STATIONARY_GYRO_THRESHOLD = 0.1
    ANGLE_SIGN = 1.0

    def __init__(self):
        super().__init__('Conversion_node')
        self.loaded_matrix = None
        self.timestamp_gaps = []
        self.scan_coverage_degrees = None
        
    def latest_flight_matrix(self, directory='.'):
        pattern = re.compile(r"2D_Flight_Matrix_(\d+)\.npy$")
        best_num, best_path = -1, None

        for path in glob.glob(f"{directory}/2D_Flight_Matrix_*.npy"):
            match = pattern.search(path)
            if match and int(match.group(1)) > best_num:
                best_num, best_path = int(match.group(1)), path

        return best_path

    def load_matrix(self, best_path=None):
        if best_path is None:
            best_path = self.latest_flight_matrix()
        if best_path is None:
            raise FileNotFoundError('No 2D_Flight_Matrix_*.npy file found')
        self.loaded_matrix = np.load(best_path)

    ''' def calculate_pitch_roll_yaw(self):
        if self.loaded_matrix is None:
            raise RuntimeError('Load a flight matrix before calculating orientation')
        m = self.loaded_matrix
        quaternions = m[:, self.COLUMN_QUATER] 
        norms = np.linalg.norm(quaternions, axis=1)
        quaternions_normalized = quaternions / norms[:, np.newaxis]
        x, y, z, w = quaternions_normalized.T
        
        roll = np.arctan2(2 * (w * x), 1 - (2 * (x * x + y * y)))
        pitch = np.arcsin(2 * (w * y - z* w))
        yaw = np.arctan2(2 * (  w * z + w * y), 1 - 2(y * y + z * z))
        return roll, pitch, yaw'''
    
    def convertXYZ(self):
        if self.loaded_matrix is None:
            raise RuntimeError('Load a flight matrix before calculating orientation')
        m = self.loaded_matrix
        theta = m[:, self.COLUMN_ANGLE]
        r = m[:, self.COLUMN_RANGE]
        phi = self.ANGLE_SIGN * (theta - np.radians(5.0)) #lidars down angle
        
        # sphereical conversion (height is calulated later with gps)
        # inverse of normal conversion since the lidar unit is oriented vertically 
        points_body = np.column_stack((
            np.zeros_like(r),
            r * np.sin(phi),
            -r * np.cos(phi),
        ))
        
        points_world = Rotation.from_quat(m[:, 2:6]).apply(points_body)
        # since each scan wraps around if the difference is negative then we know that is a start to a new scan
        starts = np.flatnonzero(np.r_[True, np.diff(theta) < 0])
        ends = np.r_[starts[1:], len(m)]
        # gets us the index for each new scan start
        scan_index = np.searchsorted(starts, np.arange(len(m)), side='right') - 1
        
        gps_xyz = gps_offsets_per_scan(
            m, starts, gps_position_start=7, imu_timestamp_column=6)
        
        altitude = np.array([ #filter by most frequent altitude reading replace nonvalid readings with nan
          np.nanmedian(m[a:b, 9]) if np.isfinite(m[a:b, 9]).any() else np.nan
          for a,b in zip(starts,ends)  
        ])
        valid = np.isfinite(altitude)
        if not valid.any():
            raise RuntimeError('No valid GPS altitude readings')
        
        # interpolate scans with NaN values (better than dropping since we can save more scans)
        altitude = np.interp(np.arange(len(starts)), np.flatnonzero(valid), altitude[valid])
        # make each altitude relative to the first scan (since each altitude is raw)
        gps_xyz[:, 2] = altitude - altitude[0]
        # set gps offset for each point 
        points_world += gps_xyz[scan_index]
        
        x, y, z =  points_world[:, 0], points_world[:, 1], points_world[:, 2]
        return x, y, z
        
    def save_las(self, x, y, z, output_path='3D_Flight_PointCloud.las'):
        if self.loaded_matrix is None:
            raise RuntimeError('Load a flight matrix before creating a LAS file')
        if not all(
                np.isfinite(coordinates).all()
                for coordinates in (x, y, z)):
            raise RuntimeError(
                'Point coordinates contain non-finite values; refusing to '
                'write an invalid LAS file')

        header = laspy.LasHeader(point_format=3, version='1.3')
        header.offset = [np.floor(minimum) for minimum in (x.min(), y.min(), z.min())]
        header.scale = [0.001, 0.001, 0.001]
        cloud = laspy.LasData(header)
        cloud.x = x
        cloud.y = y
        cloud.z = z
        cloud.write(output_path)
        return output_path, len(cloud.points)


def main(args=None):
    rclpy.init(args=args)
    node = ConversionNode()
    node.load_matrix()
    x, y, z = node.convertXYZ() 
    try:
        output_path, point_count = node.save_las(x,y,z)
        node.get_logger().info(
            f"Saved {point_count} points to {output_path}")
    except RuntimeError as error:
        node.get_logger().error(str(error))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()