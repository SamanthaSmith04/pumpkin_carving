#!/usr/bin/env python3

import time
import math
import numpy as np
from robodk import robolink, robomath
from robodk.robomath import Mat

from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseArray, Pose, Point, Quaternion
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sensor_msgs.msg import JointState

from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
import rclpy

import tf2_ros
from geometry_msgs.msg import TransformStamped

from pumpkin_msgs.srv import PlanMotion

class RoboDKPlanner(Node):

    def __init__(self, pumpkin_face_frame=None, joint_states=None):
        super().__init__("RoboDKPlanner")
    
        self.RDK = robolink.Robolink(robodk_path="/home/smith.15485/RoboDK/RoboDK-Start.sh")
        self.robot = self.RDK.AddFile("/home/smith.15485/aims_pumpkin_carving/pumpkin_ws/src/pumpkin_carving/aims_pumpkin/scripts/Yaskawa-Motoman-GP180-120.robot")
        self.robot.setParam("PostProcessor", "Motoman")
        print("Creating motion plan for robot:", self.robot.Name())

        self.pumpkin_face_frame = pumpkin_face_frame

        self.service = self.create_service(
            srv_type=PlanMotion,
            srv_name="/plan_motion_robodk",
            callback=self.plan
        )

        self.joint_state_subscriber = self.create_subscription(
            msg_type=JointState,
            topic="/phantom/joint_states",
            callback=self.joint_state_callback,
            qos_profile=10
        )
        self.joint_states = JointState()
        self.joint_states.position = [0.0] * 6

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.timer_tcp = self.create_timer(1.0, self.get_transforms_callback_tcp)
        self.timer_pumpkin_face = self.create_timer(1.0, self.get_transforms_callback_pumpkin_face)


    def get_transforms_callback_pumpkin_face(self):
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                'world',         # target frame
                'pumpkin_face',  # source frame
                Time(),          # latest available (equivalent to tf2::TimePointZero)
                timeout=Duration(seconds=1.0)
            )
            self.pumpkin_face_frame = tf_stamped.transform
            # self.get_logger().info(f"Pumpkin face transform received: {self.pumpkin_face_frame}")
            # self.timer_pumpkin_face.cancel()  # Stop timer once successful

        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f'Waiting for pumpkin_face transform... {e}')

    def get_transforms_callback_tcp(self):
        try:
            # 1. Lookup world -> base_link (or check root frame)
            # 2. Lookup tool0 -> router_tcp
            self.get_logger().info("Attempting to lookup TCP transform...")
            tf_stamped = self.tf_buffer.lookup_transform(
                'tool0',        # URDF flange frame
                'router_tcp',   # TCP frame
                rclpy.time.Time(),
                timeout=Duration(seconds=2.0)
            )
            
            self.get_logger().info(f"TCP transform received successfully: {tf_stamped.transform}")
            self.initialized = True
            self.tcp_frame = tf_stamped.transform
            tcp_translation = self.tcp_frame.translation
            tcp_rotation = self.tcp_frame.rotation
            tcp_rot_matrix = R.from_quat([
                tcp_rotation.x, tcp_rotation.y, tcp_rotation.z, tcp_rotation.w
            ]).as_matrix()
            self.tcp_pose = Mat([
                [tcp_rot_matrix[0][0], tcp_rot_matrix[0][1], tcp_rot_matrix[0][2], tcp_translation.x * 1000.0],
                [tcp_rot_matrix[1][0], tcp_rot_matrix[1][1], tcp_rot_matrix[1][2], tcp_translation.y * 1000.0],
                [tcp_rot_matrix[2][0], tcp_rot_matrix[2][1], tcp_rot_matrix[2][2], tcp_translation.z * 1000.0],
                [0, 0, 0, 1]
            ])
            self.robot.setTool(self.tcp_pose)
            # self.get_logger().info(f"TCP frame transform received: {self.tcp_frame}")
            self.timer_tcp.cancel() #C Stop timer once successful


        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f'Waiting for transforms... {e}')

    def joint_state_callback(self, msg):
        # self.get_logger().info(f"Received joint states with {len(msg.position)} positions")
        self.joint_states = msg

        

    def plan(self, request, response):
        pose_list = request.path
        self.get_logger().info(f"Received request to plan motion for {len(pose_list)} segments.")
        if not pose_list:
            self.get_logger().warn("Received empty pose list. Returning empty trajectory.")
            return response
        joint_plan = self.create_motion_plan(pose_list)

        for step in joint_plan:
            print(step)
        joint_trajectory_msg = self.convert_to_joint_trajectory_msg(joint_plan)

        response.trajectory = joint_trajectory_msg
        print(joint_trajectory_msg)
        self.get_logger().info(f"Motion plan created with {len(joint_trajectory_msg.points)} trajectory points.")
        response.success = True
        return response
    
    def create_motion_plan(self, pose_list):
        """
        Create a motion plan for the robot to follow a list of poses.
        Incoming: meters (positions), quaternions (orientations).
        RoboDK internal: millimeters (translation), degrees (joint angles from SolveIK).
        Outgoing: radians (flat joint list).
        """
        joint_plan = []
        
        # Get current joints from RoboDK using .list() for RoboDK Mat objects
        joints_in_deg = [math.degrees(pos) for pos in self.joint_states.position]
        self.robot.setJoints(joints_in_deg)
        current_joints_mat = self.robot.Joints()
        current_joints_deg = current_joints_mat.list() if hasattr(current_joints_mat, 'list') else list(current_joints_mat)
        print("Current robot position (deg):", current_joints_deg)

        if self.pumpkin_face_frame is not None:
            pumpkin_face_position = [self.pumpkin_face_frame.translation.x * 1000, 
                                    self.pumpkin_face_frame.translation.y * 1000, 
                                    self.pumpkin_face_frame.translation.z * 1000]  

            pumpkin_face_rot_matrix = R.from_quat([self.pumpkin_face_frame.rotation.x, 
                                                    self.pumpkin_face_frame.rotation.y, 
                                                    self.pumpkin_face_frame.rotation.z, 
                                                    self.pumpkin_face_frame.rotation.w]).as_matrix()
        else:
            pumpkin_face_position = [0.0, 0.0, 0.0]
            pumpkin_face_rot_matrix = np.identity(3)
            print("Using default identity pumpkin face location")

        pumpkin_face_frame = self.RDK.AddFrame("pumpkin_face")
        pumpkin_mat = Mat([
                    [pumpkin_face_rot_matrix[0][0], pumpkin_face_rot_matrix[0][1], pumpkin_face_rot_matrix[0][2], pumpkin_face_position[0]],
                    [pumpkin_face_rot_matrix[1][0], pumpkin_face_rot_matrix[1][1], pumpkin_face_rot_matrix[1][2], pumpkin_face_position[1]],
                    [pumpkin_face_rot_matrix[2][0], pumpkin_face_rot_matrix[2][1], pumpkin_face_rot_matrix[2][2], pumpkin_face_position[2]],
                    [0, 0, 0, 1]
                    ])
        pumpkin_face_frame.setPose(pumpkin_mat)
        self.RDK.Render(True)

        idx = 0
        for pose_array in pose_list:
            for pose in pose_array.poses:
                path_frame = self.RDK.AddFrame(f"path{idx}")
                idx+=1
                # 1. Convert meters -> millimeters for RoboDK
                robodk_position = [x * 1000.0 for x in [pose.position.x, pose.position.y, pose.position.z]]  

                # 2. Convert ROS Quaternion -> Rotation Matrix
                rot_matrix = R.from_quat([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]).as_matrix()

                # 3. Apply pumpkin_face frame transformation if available (in millimeters)
                robodk_position = [
                    pumpkin_face_rot_matrix[0][0] * robodk_position[0] + pumpkin_face_rot_matrix[0][1] * robodk_position[1] + pumpkin_face_rot_matrix[0][2] * robodk_position[2] + pumpkin_face_position[0],
                    pumpkin_face_rot_matrix[1][0] * robodk_position[0] + pumpkin_face_rot_matrix[1][1] * robodk_position[1] + pumpkin_face_rot_matrix[1][2] * robodk_position[2] + pumpkin_face_position[1],
                    pumpkin_face_rot_matrix[2][0] * robodk_position[0] + pumpkin_face_rot_matrix[2][1] * robodk_position[1] + pumpkin_face_rot_matrix[2][2] * robodk_position[2] + pumpkin_face_position[2]
                ]

                rdk_matrix = Mat([
                    [rot_matrix[0][0], rot_matrix[0][1], rot_matrix[0][2], robodk_position[0]],
                    [rot_matrix[1][0], rot_matrix[1][1], rot_matrix[1][2], robodk_position[1]],
                    [rot_matrix[2][0], rot_matrix[2][1], rot_matrix[2][2], robodk_position[2]],
                    [0, 0, 0, 1]
                ]) 

                path_frame.setPose(rdk_matrix)

                # SolveIK returns joint angles in DEGREES as a RoboDK Mat object
                new_robot_joints_deg = self.robot.SolveIK(pose=rdk_matrix, tool=self.tcp_pose)
                
                # Robustly extract all joint values into a flat list using .list() or numpy
                if hasattr(new_robot_joints_deg, 'list'):
                    joints_list = new_robot_joints_deg.list()
                else:
                    joints_list = np.array(new_robot_joints_deg).flatten().tolist()
                    
                # Flatten and convert RoboDK DEGREES -> ROS RADIANS
                flat_joints_rad = [math.radians(float(x)) for x in np.atleast_1d(joints_list).flatten()]
                # print(flat_joints_rad)
                
                joint_plan.append(flat_joints_rad)
            
        return joint_plan
        
    def convert_to_joint_trajectory_msg(self, joint_plan):
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        trajectory_msg = JointTrajectory()
        trajectory_msg.joint_names = ["joint_1_s", "joint_2_l", "joint_3_u", "joint_4_r", "joint_5_b", "joint_6_t"]

        time_parameterization = ConstantTCPSpeedTimeParameterization(
            robot=self.robot,
            tcp_name="router_tcp",
            max_translational_vel=0.5,  # m/s
            max_rotational_vel=1.0,     # rad/s
            max_translational_acc=0.5,  # m/s^2
            max_rotational_acc=1.0      # rad/s^2
        )

        time_param_result = time_parameterization.compute(joint_plan)
        if not time_param_result:
            return trajectory_msg

        times = time_param_result["times"]
        velocities = time_param_result["velocities"]
        accelerations = time_param_result["accelerations"]

        for idx, joint_config in enumerate(joint_plan):
            point = JointTrajectoryPoint()
            
            flat_config = [float(j) for j in np.atleast_1d(joint_config).flatten()]
            point.positions = flat_config
            point.velocities = [float(v) for v in np.atleast_1d(velocities[idx]).flatten()]
            point.accelerations = [float(a) for a in np.atleast_1d(accelerations[idx]).flatten()]
            
            t = times[idx]
            point.time_from_start.sec = int(t)
            point.time_from_start.nanosec = int((t % 1) * 1e9)
            
            trajectory_msg.points.append(point)

        return trajectory_msg


class ConstantTCPSpeedTimeParameterization:
    def __init__(self, robot, tcp_name, max_translational_vel, max_rotational_vel, 
                 max_translational_acc, max_rotational_acc):
        self.robot = robot
        self.tcp_name = tcp_name
        self.max_translational_vel = max_translational_vel
        self.max_rotational_vel = max_rotational_vel
        self.max_translational_acc = max_translational_acc
        self.max_rotational_acc = max_rotational_acc
        
        self.eq_radius = max(
            max_translational_vel / max_rotational_vel if max_rotational_vel > 0 else 1.0,
            max_translational_acc / max_rotational_acc if max_rotational_acc > 0 else 1.0
        )

    def _calc_cartesian_distance(self, pose1, pose2):
        pos1 = pose1[:3, 3]
        pos2 = pose2[:3, 3]
        trans_dist = np.linalg.norm(pos2 - pos1)
        
        R1 = pose1[:3, :3]
        R2 = pose2[:3, :3]
        rot_diff = R.from_matrix(R1.T @ R2)
        rot_dist = np.linalg.norm(rot_diff.as_rotvec())
        
        return trans_dist + self.eq_radius * rot_dist

    def compute(self, trajectory_positions, max_velocity_scaling_factor = 1.0, 
                max_acceleration_scaling_factor = 1.0):
        print("Computing time parameterization for trajectory with", len(trajectory_positions), "points.")
        n_points = len(trajectory_positions)
        if n_points == 0:
            print("no points!")
            return None

        max_vel = max_velocity_scaling_factor * self.max_translational_vel
        max_acc = max_acceleration_scaling_factor * self.max_translational_acc

        cartesian_poses = []
        segment_lengths = [0.0]
        total_path_length = 0.0

        for joints in trajectory_positions:
            # Convert radians back to degrees for RoboDK FK
            joints_deg_list = [math.degrees(float(j)) for j in np.atleast_1d(joints).flatten()]
            fk_mat = np.array(self.robot.SolveFK(joints_deg_list), dtype=float)
            fk_mat[:3, 3] /= 1000.0
            cartesian_poses.append(fk_mat)

        for i in range(1, n_points):
            dist = self._calc_cartesian_distance(cartesian_poses[i-1], cartesian_poses[i])
            segment_lengths.append(dist)
            total_path_length += dist

        if total_path_length == 0:
            total_path_length = 1e-6

        acc_dist = (max_vel ** 2) / max_acc if max_acc > 0 else 0
        
        times = [0.0]
        cumulative_dist = 0.0
        
        t_acc = max_vel / max_acc if max_acc > 0 else 0.0
        t_total = ((total_path_length - 2 * acc_dist) / max_vel + 2 * t_acc) if max_vel > 0 else 0.0

        for i in range(1, n_points):
            cumulative_dist += segment_lengths[i]
            if total_path_length >= acc_dist * 2:
                if cumulative_dist <= acc_dist:
                    t = np.sqrt(2 * cumulative_dist / max_acc)
                elif cumulative_dist >= total_path_length - acc_dist:
                    rem = max(0.0, total_path_length - cumulative_dist)
                    t = t_total - np.sqrt(2 * rem / max_acc)
                else:
                    t = t_acc + (cumulative_dist - acc_dist) / max_vel
            else:
                peak_dist = total_path_length / 2.0
                if cumulative_dist <= peak_dist:
                    t = np.sqrt(2 * cumulative_dist / max_acc)
                else:
                    rem = max(0.0, total_path_length - cumulative_dist)
                    t = 2 * np.sqrt(peak_dist / max_acc) - np.sqrt(2 * rem / max_acc)

            times.append(max(t, times[-1] + 0.001))

        joint_velocities = []
        joint_accelerations = []

        for i in range(n_points):
            q_curr = np.array(trajectory_positions[i])
            dof = len(q_curr)
            
            if i == 0:
                dt_next = times[1] - times[0]
                q_next = np.array(trajectory_positions[1])
                vel = (q_next - q_curr) / dt_next
                joint_velocities.append(vel)
                joint_accelerations.append(np.zeros(dof))
            elif i == n_points - 1:
                dt_prev = times[i] - times[i-1]
                q_prev = np.array(trajectory_positions[i-1])
                vel = (q_curr - q_prev) / dt_prev
                joint_velocities.append(vel)
                dt_curr = times[i] - times[i-1]
                acc = (joint_velocities[i] - joint_velocities[i-1]) / dt_curr
                joint_accelerations.append(acc)
            else:
                dt_prev = times[i] - times[i-1]
                dt_next = times[i+1] - times[i]
                q_prev = np.array(trajectory_positions[i-1])
                q_next = np.array(trajectory_positions[i+1])
                
                vel = (q_next - q_prev) / (dt_prev + dt_next)
                joint_velocities.append(vel)
                
                acc = (joint_velocities[i] - joint_velocities[i-1]) / dt_prev
                joint_accelerations.append(acc)

        return {
            "times": times,
            "positions": trajectory_positions,
            "velocities": joint_velocities,
            "accelerations": joint_accelerations
        }

def _plan_motion(pose_list, joint_states=None, pumpkin_face_frame=None):
    motion_planner_node = RoboDKPlanner(pumpkin_face_frame=pumpkin_face_frame, joint_states=joint_states)
    joint_plan = motion_planner_node.create_motion_plan(pose_list)
    joint_trajectory_msg = motion_planner_node.convert_to_joint_trajectory_msg(joint_plan)

    return joint_trajectory_msg


def main():
    rclpy.init()
    motion_planner_node = RoboDKPlanner()
    rclpy.spin(motion_planner_node)
    motion_planner_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()