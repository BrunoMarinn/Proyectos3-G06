import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

PUNTOS = [(0.6, 0.6), (0.6, 1.4), (2.4, 1.4), (2.4, 0.6), (1.5, 1.0)]


class ArucoTour(Node):
    def __init__(self):
        super().__init__('aruco_tour')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def ir_a(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.client.wait_for_server()
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        if result_future.result().status == GoalStatus.STATUS_SUCCEEDED:
            print(f'({x}, {y}) alcanzado')
        else:
            print(f'({x}, {y}) fallado')


rclpy.init()
nodo = ArucoTour()
x_ant, y_ant = 1.5, 1.0  # el robot empieza en el centro
for x, y in PUNTOS:
    yaw = math.atan2(y - y_ant, x - x_ant)  # direccion del tramo
    nodo.ir_a(x, y, yaw)
    x_ant, y_ant = x, y
rclpy.shutdown()
