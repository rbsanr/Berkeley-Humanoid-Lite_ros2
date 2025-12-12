import time
import numpy as np
import threading

# from loop_rate_limiters import RateLimiter
import recoil as recoil
# from recoil.core import DataFrame

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .Gripper import Gripper



deg2rad = lambda degree : degree * (np.pi*15) / 180
rad2deg = lambda val : val * 180 / (np.pi*15)


class ARM:
    def __init__(self, can='can0', origin=[0, 0, 0, 0, 0], gripper_id=None):
        self.args = recoil.util.get_args()
        self.bus = recoil.Bus(channel=can, bitrate=1000000)

        self.kp = 0.3
        self.kd = 0.01
        self.ki = 0.000

        self.frequency = 1.0
        self.torque = 1.0
        self.velocity = 1.0
        self.gripper_id = gripper_id

        # self.rate = RateLimiter(frequency=10.0)

        self.origin = origin
        if self.gripper_id is not None:
            self.origin.append(0)
        self.curr_pos = [0, 0, 0, 0, 0]
        if self.gripper_id is not None:
            self.curr_pos.append(0)
        #12bit encoder
        self.limit_angle = [[-np.pi     , np.pi     ],
                            [-np.pi / 12   , np.pi     ],
                            [-np.pi     , np.pi     ],
                            [-np.pi , np.pi ],
                            [-np.pi     , np.pi     ]]
        

        if self.gripper_id is not None:
            self.gripper = Gripper(port_name='/dev/ttyUSB1', baudrate=1000000, limit_angle=[0, 1330], dxl_id=self.gripper_id)
        else:
            self.gripper = None

        self._stop_event = threading.Event()
        self._worker = None


        self._start_worker()

    def _start_worker(self):
        if self._worker is not None and self._worker.is_alive():
            return
        self._stop_event.clear()
        self._worker = threading.Thread(target=self._worker_loop, name=f"ARMWorker-{id(self)}", daemon=True)
        self._worker.start()

    def _worker_loop(self):
        while not self._stop_event.is_set():
            try:
                for device_id in range(1, 6):
                    self.bus.feed(device_id)
            except Exception as e:
                pass
            time.sleep(0.01)

    def stop_worker(self, timeout=2.0):
        if self._worker is None:
            return
        self._stop_event.set()
        self._worker.join(timeout=timeout)
        self._worker = None

    def feed(self):
        for device_id in range(1, 6):
            self.bus.feed(device_id)

    def calibration(self):
        for device_id in range(5):
            self.bus.set_mode(device_id+1, recoil.Mode.CALIBRATION)
            time.sleep(20)
    
    def set_parameter(self):
        sleep_time = 0.02
        for device_id in range(5):
            self.curr_pos[device_id] = self.bus.read_position_measured(device_id+1)
            if self.curr_pos[device_id] is not None:
                self.bus.write_position_target(device_id+1, self.curr_pos[device_id])
            self.bus.write_position_kp(device_id+1, self.kp)
            time.sleep(sleep_time)
            self.bus.write_position_kd(device_id+1, self.kd)
            time.sleep(sleep_time)
            self.bus.write_position_ki(device_id+1, self.ki)
            time.sleep(sleep_time)
            self.bus.write_torque_limit(device_id+1, self.torque)
            time.sleep(sleep_time)
            self.bus.write_velocity_limit(device_id+1, self.velocity)
            time.sleep(sleep_time)
            self.bus.set_mode(device_id+1, recoil.Mode.POSITION)
            time.sleep(sleep_time)
            self.feed()
    
    def set_IDLE(self):
        for device_id in range(5):
            self.bus.set_mode(device_id+1, recoil.Mode.IDLE)
            time.sleep(0.01)

    def set_DAMPING(self):
        for device_id in range(5):
            self.bus.set_mode(device_id+1, recoil.Mode.DAMPING)
            time.sleep(0.01)

    def read_pos(self, _print=False):
        for device_id in range(5):
            self.curr_pos[device_id] = self.bus.read_position_measured(device_id+1)
            # pos[device_id] = self.curr_pos[device_id] if self.curr_pos[device_id] is not None else 0.0
            
        if self.gripper_id is not None:
            self.curr_pos[-1] = self.gripper.read_pos()

        for device_id in range(5):
            if _print is True: print(f"device_id : {device_id+1}, position : {rad2deg(self.curr_pos[device_id] - self.origin[device_id])}")
        if _print is True: print("\n\n\r///////////////////////////////////")


    def send_target_pos(self, pos=[0, 0, 0, 0, 0, 0], tracker_mode=False):
        # print(pos)
        for i in range(5):
            if tracker_mode: pos[i] = pos[i]*-1

            if pos[i] < self.limit_angle[i][0]:
                pos[i] = self.limit_angle[i][0] 
                # print(f"axis[{i}] : ({pos[i]}) smaller then limit : ({self.limit_angle[i][0]})")
                # return False
            if pos[i] > self.limit_angle[i][1]: 
                # print(f"axis[{i}] : ({pos[i]}) smaller then limit : ({self.limit_angle[i][0]})")
                # return False
                pos[i] = self.limit_angle[i][1]
            
            pos[i] = pos[i]*15

        # self.read_pos()
        # print(pos)
        for device_id in range(5):
            # self.curr_pos[device_id] = (self.curr_pos[device_id]*0.8) + ((pos[device_id] + self.origin[device_id])*0.2)
            print('curr_pos', self.curr_pos[device_id], pos[device_id] - self.curr_pos[device_id], pos[device_id])
            self.curr_pos[device_id] = self.curr_pos[device_id] + (3 if (pos[device_id] - self.curr_pos[device_id]) >= 0 else -3)
            print('new pos', self.curr_pos[device_id])
            self.bus.write_position_target(device_id+1, self.curr_pos[device_id])
            
        self.bus.feed(device_id+1)

        if self.gripper_id is not None:
            gripper_position = np.clip(pos[-1], 0, 3.14)
            self.gripper.write_pos(gripper_position)
            # print(f"gripper pos : {gripper_position}")
            time.sleep(0.01)

        return True
    
    
    def send_trajectory(self, pos=[0, 0, 0, 0, 0], div_traj = 1000, tick = 0.1, tracker_mode = False):
        for i in range(5):
            if tracker_mode: pos[i] = pos[i]*-1
            if pos[i] < self.limit_angle[i][0]: return False
            if pos[i] > self.limit_angle[i][1]: return False
            pos[i] = pos[i]*15
        self.read_pos()
        
        for i in range(div_traj):
            for device_id in range(5):
                next_pos = (((pos[device_id] + self.origin[device_id])-self.curr_pos[device_id])*(i+1)/div_traj)+self.curr_pos[device_id]
                self.bus.write_position_target(device_id+1, next_pos)
            time.sleep(tick)
        self.read_pos()

        if self.gripper_id is not None:
            gripper_position = np.clip(pos[-1], 0, 3.14)
            self.gripper.write_pos(gripper_position)
            time.sleep(0.01)

        return True  

    def stop(self):
        self.bus.stop()

class Subscriber(Node):
    def __init__(self):
        self.right_joint_names = [
            'arm_right_shoulder_pitch_joint','arm_right_shoulder_roll_joint','arm_right_shoulder_yaw_joint','arm_right_elbow_pitch_joint','arm_right_elbow_roll_joint', 'gripper_right'
        ]
        self.left_joint_names = [
            'arm_left_shoulder_pitch_joint','arm_left_shoulder_roll_joint','arm_left_shoulder_yaw_joint','arm_left_elbow_pitch_joint','arm_left_elbow_roll_joint', 'gripper_left'
        ]


        super().__init__('Robot_Operator')

        right_origin = [4.94248628616333, 3.58475780487 + np.pi, 3.327204465866089, 4.275204658508301, 4.1873011589050293]
        left_origin = [1.8637866973876953, 2.5372042655944824 + np.pi, 1.1581555604934692, 1.6643692255020142, 2.164602518081665]

        self.right_arm = ARM('can0', right_origin, gripper_id=1)
        self.left_arm = ARM('can1', left_origin, gripper_id=2)

        self.tracker_mode = True
        # self.right_arm.calibration()
        # self.left_arm.calibration()

        self.right_arm.set_parameter()
        self.left_arm.set_parameter()

        print(self.right_arm.read_pos(True))
        print(self.left_arm.read_pos(True))

        self.right_arm.send_trajectory([0, 0, 0, 0, 0, 0], 100, 0.03)
        self.left_arm.send_trajectory([0, 0, 0, 0, 0, 0], 100, 0.03)
        

        
        # self.arm_R_subscription = self.create_subscription(
        #     JointState,
        #     '/arm_R/cmd',
        #     self.arm_R_callback,
        #     10)

        # self.arm_L_subscription = self.create_subscription(
        #     JointState,
        #     '/arm_L/cmd',
        #     self.arm_L_callback,
        #     10)

        
        self.humanoid_subscription = self.create_subscription(
            JointState,
            '/humanoid/cmd',
            self.humanoid_callback,
            2)
        
        self.joint_pub = self.create_publisher(JointState, '/humanoid/joint_states', 10)
        timer_period = 0.05  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.cur_time = time.time()

    def timer_callback(self):
        self.left_arm.read_pos()
        self.right_arm.read_pos()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.right_joint_names + self.left_joint_names
        right_pos = [rad2deg((p - o)/15) for p, o in zip(self.right_arm.curr_pos, self.right_arm.origin)]
        left_pos = [rad2deg((p - o)/15) for p, o in zip(self.left_arm.curr_pos, self.left_arm.origin)]

        msg.position = right_pos + left_pos
        print(msg.position)
        self.joint_pub.publish(msg)

        
    
    def positions_from_msg(self, msg, desired_names, *, default=0.0, logger=None, ns=''):
        """
        sensor_msgs/JointState msg에서 desired_names 순서대로 위치 벡터를 반환.
        누락된 조인트는 default 값으로 채우고, logger가 있으면 경고 출력.
        """
        if not hasattr(msg, 'name') or not hasattr(msg, 'position') or not msg.name:
            # 이름 정보가 없으면 그대로 position을 반환(길이 맞는다고 가정)
            return list(msg.position)

        name_to_pos = {n: p for n, p in zip(msg.name, msg.position)}
        out = []
        missing = []
        for n in desired_names:
            if n in name_to_pos and name_to_pos[n] is not None:
                out.append(float(name_to_pos[n]))
            else:
                out.append(float(default))
                missing.append(n)
        if logger and missing:
            logger.warn(f'{ns} missing joints in msg: {missing} -> filled with {default}')
        return out
    
    # def arm_R_callback(self, msg):
    #     pos_right = self.positions_from_msg(
    #         msg, self.right_joint_names, default=0.0, logger=self.get_logger(), ns='[right_arm]'
    #     )
    #     if self.tracker_mode:
    #         self.right_arm.send_target_pos(pos_right, self.tracker_mode)
    #     else:
    #         self.right_arm.send_trajectory(pos_right, 10, 0.01)

    # def arm_L_callback(self, msg):
    #     pos_left = self.positions_from_msg(
    #         msg, self.left_joint_names, default=0.0, logger=self.get_logger(), ns='[left_arm]'
    #     )
    #     if self.tracker_mode:
    #         self.left_arm.send_target_pos(pos_left, False)
    #     else:
    #         self.left_arm.send_trajectory(pos_left, 10, 0.01)

    def humanoid_callback(self, msg):
        pos = self.positions_from_msg(
            msg, self.left_joint_names + self.right_joint_names, default=0.0, logger=self.get_logger(), ns='[humanoid]'
        )

        pos_left = pos[:6]
        pos_right = pos[6:12]
        if self.tracker_mode:
            self.left_arm.send_target_pos(pos_left, False)
            self.right_arm.send_target_pos(pos_right, self.tracker_mode)
            # self.left_arm.send_trajectory(pos_left, 5, 0.01, False)
            # self.right_arm.send_trajectory(pos_right, 5, 0.01, self.tracker_mode)
        else:
            self.left_arm.send_trajectory(pos_left, 10, 0.01)
            self.right_arm.send_trajectory(pos_right, 10, 0.01)

        print(f"time diff : {time.time() - self.cur_time}")
        self.cur_time = time.time()


def main(args=None):
    rclpy.init(args=args)
    robot_subscriber = Subscriber()
    rclpy.spin(robot_subscriber)

    robot_subscriber.right_arm.set_DAMPING()
    robot_subscriber.left_arm.set_DAMPING()
    robot_subscriber.right_arm.stop_worker()
    robot_subscriber.left_arm.stop_worker()
    robot_subscriber.right_arm.stop()
    robot_subscriber.left_arm.stop()
    robot_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()







# cali_on = False

# try:
#     left_arm.set_IDLE()
#     right_arm.set_IDLE()
#     time.sleep(1)

#     if cali_on == True:
#         left_arm.calibration()
#         right_arm.calibration()
#     left_arm.set_parameter()
#     right_arm.set_parameter()
    
#     right_arm.read_pos(True)
#     left_arm.read_pos(True)
#     # pos = [0, 25, 0, 0, 0]
#     # right_arm.send_trajectory(pos, 300, 0.005)
#     # left_arm.send_trajectory(pos, 300, 0.005)
#     # time.sleep(1)
#     # pos = [-30.964937210083008, 4.364175319671631, 17.275691866874695, 22.437538504600525, 12.273380994796753]
#     # left_arm.send_trajectory(pos, 200, 0.01)
#     # time.sleep(1)
#     pos = [0, 0, 0, 0, 3*np.pi]
    
#     right_arm.send_trajectory(pos, 500, 0.01)
#     left_arm.send_trajectory(pos, 500, 0.01)

#     time.sleep(1)
#     # right_arm.set_IDLE()
#     # left_arm.set_IDLE()
#     while True:
#         # right_arm.read_pos(True)
#         time.sleep(0.1)
#         # print('a')
# except:
#     pass
# right_arm.set_DAMPING()
# left_arm.set_DAMPING()
# right_arm.stop()
# left_arm.stop()
