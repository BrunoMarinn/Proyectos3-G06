#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2

class ArucoCenitalNode(Node):
    def __init__(self):
        super().__init__('aruco_cenital')
        self.declare_parameter('camera_index', 0)
        cam_idx = self.get_parameter('camera_index').value

        self.pub = self.create_publisher(String, '/aruco_cenital_info', 10)
        self.cap = cv2.VideoCapture(cam_idx)

        try:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, cv2.aruco.DetectorParameters())
            self.use_new_api = True
        except AttributeError:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_100)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.use_new_api = False

        self.timer = self.create_timer(0.1, self.process_frame)

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        if self.use_new_api:
            corners, ids, _ = self.detector.detectMarkers(frame)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.aruco_params)

        msg = String()
        if ids is not None and len(ids) > 0:
            detecciones = []
            for i, marker_id in enumerate(ids.flatten()):
                pts = corners[i][0]
                cx = int(pts[:, 0].mean())
                cy = int(pts[:, 1].mean())
                detecciones.append(f"ID: {marker_id} -> (x={cx}, y={cy})")
            msg.data = " | ".join(detecciones)
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        else:
            msg.data = ""

        self.pub.publish(msg)
        cv2.imshow("Camara Cenital ArUco", frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoCenitalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
