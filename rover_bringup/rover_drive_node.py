#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Int32


class RoverDriveNode(Node):
    def __init__(self):
        super().__init__('rover_drive_node')

        # Fiziksel ve kalibrasyon parametreleri (metre)
        self.wheelbase = 0.95       # Ön-arka mesafe (95 cm)
        self.track_width = 0.82     # Sol-sağ mesafe (82 cm)
        self.center_angle = 180.0   # Düz açı (90 sol, 180 düz, 270 sağ)
        self.min_angle = 90.0
        self.max_angle = 270.0
        self.max_speed = 64.0
        self.max_steer_rad = math.radians(35.0)
        self.deadzone = 0.05

        self.sub_joy = self.create_subscription(Joy, '/joy', self.joy_callback, 10)

        topic_names = [
            'wheel_front_left_angle',
            'wheel_front_left_speed',
            'wheel_front_right_angle',
            'wheel_front_right_speed',
            'wheel_rear_left_angle',
            'wheel_rear_left_speed',
            'wheel_rear_right_angle',
            'wheel_rear_right_speed',
        ]
        self.pubs = {
            name: self.create_publisher(Int32, name, 10)
            for name in topic_names
        }

    def apply_deadzone(self, val: float) -> float:
        return 0.0 if abs(val) < self.deadzone else max(-1.0, min(1.0, val))

    def rad_to_raw_angle(self, steer_rad: float) -> int:
        # Pozitif steer_rad = sola dönüş -> 180'den küçük (en az 90)
        # Negatif steer_rad = sağa dönüş -> 180'den büyük (en fazla 270)
        deg = math.degrees(steer_rad)
        raw = self.center_angle - deg
        clamped = max(self.min_angle, min(self.max_angle, raw))
        return int(round(clamped))

    def publish_int32(self, topic_name: str, value: int):
        msg = Int32()
        msg.data = int(value)
        self.pubs[topic_name].publish(msg)

    def joy_callback(self, msg: Joy):
        if len(msg.axes) < 2:
            return

        # axes[0]: sağ = -1, sol = +1
        # axes[1]: ileri = +1, geri = -1
        steer_cmd = self.apply_deadzone(float(msg.axes[0]))
        throttle_cmd = self.apply_deadzone(float(msg.axes[1]))

        base_speed = throttle_cmd * self.max_speed

        fl_ang = fr_ang = rl_ang = rr_ang = int(self.center_angle)
        fl_spd = fr_spd = rl_spd = rr_spd = int(round(base_speed))

        if abs(steer_cmd) > 1e-6:
            delta_c = steer_cmd * self.max_steer_rad
            half_l = self.wheelbase / 2.0
            half_w = self.track_width / 2.0
            turn_radius = half_l / math.tan(abs(delta_c))

            inner_rad = math.atan2(half_l, max(turn_radius - half_w, 0.05))
            outer_rad = math.atan2(half_l, turn_radius + half_w)

            inner_scale = max(0.0, (turn_radius - half_w) / turn_radius)
            outer_scale = (turn_radius + half_w) / turn_radius
            norm = max(outer_scale, 1e-6)
            inner_ratio = inner_scale / norm
            outer_ratio = outer_scale / norm

            if steer_cmd > 0.0:
                # Sola dönüş (4WS zıt faz: ön +delta, arka -delta)
                fl_ang = self.rad_to_raw_angle(inner_rad)
                fr_ang = self.rad_to_raw_angle(outer_rad)
                rl_ang = self.rad_to_raw_angle(-inner_rad)
                rr_ang = self.rad_to_raw_angle(-outer_rad)

                if abs(throttle_cmd) > 1e-6:
                    fl_spd = int(round(base_speed * inner_ratio))
                    rl_spd = int(round(base_speed * inner_ratio))
                    fr_spd = int(round(base_speed * outer_ratio))
                    rr_spd = int(round(base_speed * outer_ratio))
                else:
                    spin_spd = int(round(abs(steer_cmd) * self.max_speed * 0.5))
                    fl_spd = -spin_spd
                    rl_spd = -spin_spd
                    fr_spd = spin_spd
                    rr_spd = spin_spd
            else:
                # Sağa dönüş (4WS zıt faz: ön -delta, arka +delta)
                fl_ang = self.rad_to_raw_angle(-outer_rad)
                fr_ang = self.rad_to_raw_angle(-inner_rad)
                rl_ang = self.rad_to_raw_angle(outer_rad)
                rr_ang = self.rad_to_raw_angle(inner_rad)

                if abs(throttle_cmd) > 1e-6:
                    fl_spd = int(round(base_speed * outer_ratio))
                    rl_spd = int(round(base_speed * outer_ratio))
                    fr_spd = int(round(base_speed * inner_ratio))
                    rr_spd = int(round(base_speed * inner_ratio))
                else:
                    spin_spd = int(round(abs(steer_cmd) * self.max_speed * 0.5))
                    fl_spd = spin_spd
                    rl_spd = spin_spd
                    fr_spd = -spin_spd
                    rr_spd = -spin_spd

        self.publish_int32('wheel_front_left_angle', fl_ang)
        self.publish_int32('wheel_front_left_speed', fl_spd)
        self.publish_int32('wheel_front_right_angle', fr_ang)
        self.publish_int32('wheel_front_right_speed', fr_spd)
        self.publish_int32('wheel_rear_left_angle', rl_ang)
        self.publish_int32('wheel_rear_left_speed', rl_spd)
        self.publish_int32('wheel_rear_right_angle', rr_ang)
        self.publish_int32('wheel_rear_right_speed', rr_spd)


def main(args=None):
    rclpy.init(args=args)
    node = RoverDriveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()