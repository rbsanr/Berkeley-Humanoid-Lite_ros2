import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
import math

class JointStatePublisher(Node):
    """
    JointState 메시지를 주기적으로 발행하는 클래스
    """
    def __init__(self):
        super().__init__('joint_state_publisher')
        
        # 퍼블리셔 선언
        # 토픽 이름: /joint_states, 메시지 타입: JointState, 큐 사이즈: 10
        self.publisher_ = self.create_publisher(JointState, '/arm_R/cmd', 10)
        
        # 0.1초마다 timer_callback 함수를 실행하는 타이머 설정
        timer_period = 0.5  # seconds
        self.timer = self.create_timer(timer_period, self.topic_pub)
        
        # 발행할 관절 이름과 초기 위치 설정
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        self.joint_positions = [0.0, 0.0, 0.0, 0.0, 0.0]
        
        # 시간에 따라 움직임을 주기 위한 변수
        self.angle = 0.0
        self.get_logger().info('JointState Publisher가 시작되었습니다.')

    def topic_pub(self):
        """
        타이머에 의해 주기적으로 호출되어 JointState 메시지를 발행하는 함수
        """
        # JointState 메시지 생성
        msg = JointState()
        
        # 메시지 헤더 채우기
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        
        # 관절 이름 설정
        msg.name = self.joint_names
        
        # 시간에 따라 관절 위치를 동적으로 변경 (예시)
        # sin 함수를 사용하여 부드러운 움직임 생성
        self.joint_positions[0] = self.angle
        self.joint_positions[1] = self.angle
        self.joint_positions[2] = self.angle
        self.joint_positions[3] = self.angle
        self.joint_positions[4] = self.angle

        # 계산된 위치를 메시지에 할당
        msg.position = self.joint_positions
        
        # velocity와 effort는 사용하지 않을 경우 빈 리스트로 설정
        msg.velocity = []
        msg.effort = []
        
        # 메시지 발행
        self.publisher_.publish(msg)
        print(msg)
        
        # 로그 출력
        # self.get_logger().info(f'Publishing: "{msg.position}"')

def main(args=None):
    rclpy.init(args=args)
    
    joint_state_publisher = JointStatePublisher()

    # 노드가 종료될 때까지 대기
    rclpy.spin(joint_state_publisher)
    
    # 노드 소멸 및 rclpy 종료
    joint_state_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()