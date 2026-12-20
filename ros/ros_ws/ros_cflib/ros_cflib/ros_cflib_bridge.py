import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3

import cflib.crtp
from cflib.crazyflie import Crazyflie
# from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
# from cflib.crazyflie.commander import Commander

from math import pi

#DRONE_URI = "udp://192.168.43.42:2390"
DRONE_URI = "udp://192.168.1.237:19850"

class Ros_cflib_bridge(Node):

    def __init__(self):
        super().__init__('ros_cflib_bridge')
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.on_cmd_vel,
            10)
        self.subscription  # prevent unused variable warning
        # cflib.crtp.init_drivers(enable_debug_driver=False)
        # self.scf = SyncCrazyflie(DRONE_URI, cf=Crazyflie(rw_cache="./cache"))
        # self.cf = Crazyflie(link=None, ro_cache=None, rw_cache=None)
        cflib.crtp.init_drivers()
        self.cf = Crazyflie(rw_cache="./cache")

        self.cf.connected.add_callback(self.on_connected)
        self.cf.fully_connected.add_callback(self.on_fully_connected)
        self.cf.connection_failed.add_callback(self.on_connection_failed)

        self.drone_pronto = False
        self.cf.open_link(DRONE_URI)


    def on_cmd_vel(self, msg: Twist):
        vx, vy, vz = msg.linear.x, msg.linear.y, msg.linear.z # m/s
        yawrate_rad = msg.angular.z # rad/s
        yawrate_deg = msg.angular.z *180/(pi) # deg/s

        self.get_logger().info(
            f"[Recieved a Twist message]\n"
            f"  vx: {vx:.2f} m/s\n"
            f"  vy: {vy:.2f} m/s\n"
            f"  vz: {vz:.2f} m/s\n"
            f"  yaw_rate: {yawrate_rad:.2f} rad/s, {yawrate_deg:.2f} deg/s"
        )

        # Commander
        # self.scf.cf.commander.send_velocity_world_setpoint(vx, vy, vz, yawrate_deg)

        if self.drone_pronto:
            self.get_logger().info("Comando inviato")
            self.cf.commander.send_velocity_world_setpoint(vx, vy, vz, yawrate_deg)


    def on_connected(self, link_uri):
        print(f"[1/2] Socket UDP aperto su {link_uri}, attendo risposta del drone...")

    def on_fully_connected(self, link_uri):
        print(f"[2/2] Connesso e TOC ricevuta da {link_uri}!")
        self.drone_pronto = True
    
    def on_connection_failed(self, link_uri, msg):
        print(f"[ERRORE] Connessione UDP fallita: {msg}")
        

def main(args=None):
    rclpy.init(args=args)
    ros_cflib_bridge = Ros_cflib_bridge()
    rclpy.spin(ros_cflib_bridge)
    ros_cflib_bridge.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()