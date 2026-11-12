import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

class DrawNumberNode(Node):
    def __init__(self):
        super().__init__('draw_number_node')
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.srv = self.create_service(SetBool, 'control_drawing', self.control_callback)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.is_active = True
        self.step = 0

    def control_callback(self, request, response):
        self.is_active = request.data
        if not self.is_active:
            self.stop_turtle()
            response.message = "Dibujo detenido."
        else:
            response.message = "Dibujo reanudado."
        response.success = True
        return response

    def stop_turtle(self):
        msg = Twist()
        self.cmd_vel_pub.publish(msg)

    def timer_callback(self):
        if not self.is_active:
            return

        msg = Twist()
        
        # 1. Reorientación inicial: Gira 90 grados hacia arriba
        if self.step < 20:
            msg.angular.z = 1.6
        # 2. Mango del 6: Arco descendente suave hacia la izquierda y abajo
        elif self.step < 40:
            msg.linear.x = 1.8
            msg.angular.z = 0.9
        # 3. Panza del 6: Círculo cerrado inferior
        elif self.step < 103:
            msg.linear.x = 1.4
            msg.angular.z = 1.6
        # Fin del dibujo
        else:
            self.stop_turtle()
            return

        self.cmd_vel_pub.publish(msg)
        self.step += 1

def main(args=None):
    rclpy.init(args=args)
    node = DrawNumberNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
