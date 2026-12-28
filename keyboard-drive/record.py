"""record.py SECONDS FILE: log commands and measurements at 20 Hz."""
import sys, time, rclpy
from rclpy.qos import qos_profile_sensor_data as q
from geometry_msgs.msg import Twist
from car_state_msg.msg import CarState
rclpy.init(); n = rclpy.create_node("drive_recorder"); f = open(sys.argv[2], "w", buffering=1); c = [0.0, 0.0]; t0 = time.time()
f.write("t,cmd_v,cmd_w,steer,right,left,gyro_z\n")
def cmd(m): c[:] = [m.linear.x, m.angular.z]
def st(m): f.write(f"{time.time()-t0:.3f},{c[0]:.3f},{c[1]:.3f},{m.steering_angle:.2f},{m.right_motor_rpm:.1f},{m.left_motor_rpm:.1f},{m.gyro_z:.3f}\n")
n.create_subscription(Twist, "/cmd_vel_filtered", cmd, q); n.create_subscription(CarState, "/car/car_state", st, q)
while time.time() - t0 < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.2)
