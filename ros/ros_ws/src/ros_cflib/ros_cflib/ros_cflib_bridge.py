import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from ros_cflib_interfaces.srv import Takeoff, Land

import cflib.crtp
from cflib.crazyflie import Crazyflie

from math import pi
from enum import auto, Flag

#DRONE_URI = "udp://192.168.43.42:2390"
DRONE_URI = "udp://192.168.1.237:19850"


class DroneState(Flag):
    DISCONNECTED = auto()
    IDLE = auto()
    TAKEOFF = auto()
    FLYING = auto()
    LAND = auto()
    CRASHED = auto()
    STOPPED = auto()


class Ros_cflib_bridge(Node):

    def __init__(self):
        super().__init__('ros_cflib_bridge')
        # Services
        self.takeoff_srv = self.create_service(Takeoff, '/takeoff', self.handle_takeoff)
        self.Land_srv = self.create_service(Land, 'land', self.handle_land)
        # Topics
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.on_cmd_vel,
            10)
        self.subscription  # prevent unused variable warning
        # Serpoints
        self.setpoint = Twist(
            linear=Vector3(x=0.0, y=0.0, z=0.0),
            angular=Vector3(x=0.0, y=0.0, z=0.0)
        )

        # cflib.crtp.init_drivers(enable_debug_driver=False)
        # self.scf = SyncCrazyflie(DRONE_URI, cf=Crazyflie(rw_cache="./cache"))
        # self.cf = Crazyflie(link=None, ro_cache=None, rw_cache=None)
        cflib.crtp.init_drivers()
        self.cf = Crazyflie(rw_cache="./cache")
        self.cf.connected.add_callback(self.on_connected)
        self.cf.fully_connected.add_callback(self.on_fully_connected)
        self.cf.disconnected.add_callback(self.on_disconnected)
        self.cf.connection_failed.add_callback(self.on_connection_failed)
        self._state = DroneState.DISCONNECTED
        self.cf.open_link(DRONE_URI)

        # sent current setpoint to drone (10Hz)
        self.send_setpoint_timer = self.create_timer(0.1, self.send_setpoint)



    def on_cmd_vel(self, msg: Twist):
        if self._state is DroneState.FLYING:
            self.setpoint = msg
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

        # if self.conn_ready:
        #     self.get_logger().info("Comando inviato")
        #     self.cf.commander.send_velocity_world_setpoint(vx, vy, vz, yawrate_deg)

    def send_setpoint(self):
        if self._state in (DroneState.TAKEOFF, DroneState.FLYING, DroneState.LAND):
            self.cf.commander.send_velocity_world_setpoint(self.setpoint.linear.x, self.setpoint.linear.y, self.setpoint.linear.z, self.setpoint.angular.z*180/(pi))


    def on_connected(self, link_uri):
        print(f"[1/2] Socket UDP aperto su {link_uri}, attendo risposta del drone...")

    def on_fully_connected(self, link_uri):
        print(f"[2/2] Connesso e TOC ricevuta da {link_uri}!")
        self._state = DroneState.IDLE
    
    def on_disconnected(self, link_uri):
        print(f"[ERRORE] Disconnesso da {link_uri}!")
        self._state = DroneState.DISCONNECTED

    def on_connection_failed(self, link_uri, msg):
        print(f"[ERRORE] Connessione UDP fallita: {msg}")
        self._state = DroneState.DISCONNECTED
    

    def handle_takeoff(self, request, response):
        def stop_takeoff():
            self._state = DroneState.FLYING
            self.setpoint = Twist(
                linear=Vector3(x=0.0, y=0.0, z=0.0),
                angular=Vector3(x=0.0, y=0.0, z=0.0)
            )
            # Destroy timer
            self.stop_takeoff_timer.cancel()
            self.destroy_timer(self.stop_takeoff_timer)
            self.stop_takeoff_timer = None

        if self._state is DroneState.IDLE:
            target_speed = request.height / request.duration
            self.setpoint = Twist(
                linear=Vector3(x=0.0, y=0.0, z=target_speed),
                angular=Vector3(x=0.0, y=0.0, z=0.0)
            )
            self._state = DroneState.TAKEOFF
            self.stop_takeoff_timer = self.create_timer(request.duration, stop_takeoff)
            response.success = True
            response.message = "Takeoff sequence started"
        else:
            response.success = False
            match self._state:
                case DroneState.DISCONNECTED:
                    response.message = "Connection not established"
                case DroneState.TAKEOFF:
                    response.message = "Drone already taking off"
                case DroneState.LAND:
                    response.message = "Drone already landing"
                case DroneState.FLYING:
                    response.message = "Drone is already flying"

        return response

    def handle_land(self, request, response):
        def stop_land():
            self._state = DroneState.STOPPED
            # self._state = DroneState.IDLE
            self.setpoint = Twist(
                linear=Vector3(x=0.0, y=0.0, z=0.0),
                angular=Vector3(x=0.0, y=0.0, z=0.0)
            )
            self.cf.commander.send_stop_setpoint()
            # Destroy timer
            self.stop_landing_timer.cancel()
            self.destroy_timer(self.stop_landing_timer)
            self.stop_landing_timer = None

        if self._state is DroneState.FLYING:
            self.setpoint = Twist(
                linear=Vector3(x=0.0, y=0.0, z=-0.05),
                angular=Vector3(x=0.0, y=0.0, z=0.0)
            )
            self._state = DroneState.LAND
            self.stop_landing_timer = self.create_timer(request.max_duration, stop_land)
            response.success = True
            response.message = "Landing sequence started"
        else:
            response.success = False
            match self._state:
                case DroneState.DISCONNECTED:
                    response.message = "Connection not established"
                case DroneState.TAKEOFF:
                    response.message = "Drone already taking off"
                case DroneState.LAND:
                    response.message = "Drone already landing"
                case DroneState.IDLE:
                    response.message = "Drone not flying yet"

        return response


def main(args=None):
    rclpy.init(args=args)
    ros_cflib_bridge = Ros_cflib_bridge()
    rclpy.spin(ros_cflib_bridge)
    ros_cflib_bridge.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()