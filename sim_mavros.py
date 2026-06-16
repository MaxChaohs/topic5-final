#!/usr/bin/env python3
"""
sim_mavros.py  —  無硬體測試用的「假 MAVROS」

讓 mission_node.py 在沒有飛控/SITL 的情況下也能跑通整條邏輯:
  * 發佈 /mavros/state           (connected=True, armed/mode 由 service 控制)
  * 發佈 /mavros/local_position/pose  (ENU, 用運動模型朝最新 setpoint 移動)
  * 提供 /mavros/cmd/arming, /mavros/set_mode  (回成功)
  * 訂閱 /mavros/setpoint_raw/local            (取目標位置/yaw)
  * (選用) 把一張 JPEG 當相機 /<camera_topic> republish, 讓 DO_CAPTURE 端到端跑通

對「任何」模式字串都接受 → PX4 版 (OFFBOARD/AUTO.LAND) 或 ArduCopter 版 (GUIDED/LAND)
的 mission_node 都能測。座標用 ENU, 與真 MAVROS 一致, 可驗 transform_wp 方向。

它 *不* 模擬: 真實飛控動力、EKF、failsafe、arming 條件、>2Hz-before-OFFBOARD 規則。
那些要靠真 SITL。本檔只驗「你的程式邏輯 + GUI + QR 後台」。

執行:
  python3 sim_mavros.py
  # 想讓相機有畫面 (跑通 QR 解碼):
  #   python3 -c "import qrcode,json; qrcode.make(json.dumps({'crater':1,'diameter':3,'depth':1})).save('qr.jpg')"
  #   python3 sim_mavros.py --ros-args -p qr_image:=qr.jpg -p camera_topic:=/camera/image_raw/compressed
"""

import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CompressedImage
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode


LAND_MODES = ("LAND", "AUTO.LAND")          # 收到這些模式 → 下降並落地後自動 disarm


class SimMavros(Node):
    def __init__(self):
        super().__init__("sim_mavros")

        self.declare_parameter("rate", 30.0)            # pose 發佈頻率
        self.declare_parameter("max_speed", 0.8)        # m/s, 朝目標移動上限
        self.declare_parameter("yaw_rate", 1.2)         # rad/s
        self.declare_parameter("noise", 0.01)           # 發佈位置雜訊 (m), 模擬抖動
        self.declare_parameter("camera_topic", "/camera/image_raw/compressed")
        self.declare_parameter("qr_image", "")          # 給路徑就把它當相機畫面 republish

        self.rate      = self.get_parameter("rate").value
        self.max_speed = self.get_parameter("max_speed").value
        self.yaw_rate  = self.get_parameter("yaw_rate").value
        self.noise     = self.get_parameter("noise").value

        # 內部真值 (ENU)
        self.x = self.y = self.z = 0.0
        self.yaw = 0.0
        self.armed = False
        self.mode = ""
        self.target = None         # (x, y, z, yaw)
        self.last = time.time()

        # state 用 reliable (對齊 mission_node 預設); pose 用 sensor_data (對齊真 MAVROS)
        self.pub_state = self.create_publisher(State, "/mavros/state", 10)
        self.pub_pose  = self.create_publisher(PoseStamped, "/mavros/local_position/pose",
                                               qos_profile_sensor_data)

        self.create_subscription(PositionTarget, "/mavros/setpoint_raw/local",
                                 self._sp_cb, 10)

        self.create_service(CommandBool, "/mavros/cmd/arming", self._arm_cb)
        self.create_service(SetMode, "/mavros/set_mode", self._mode_cb)

        self.create_timer(1.0 / self.rate, self._tick)
        self.create_timer(1.0, self._pub_state)        # state 1 Hz

        # 選用: 相機 republish
        self._jpeg = None
        img = self.get_parameter("qr_image").value
        if img and os.path.exists(img):
            with open(img, "rb") as f:
                self._jpeg = f.read()
            self.pub_cam = self.create_publisher(
                CompressedImage, self.get_parameter("camera_topic").value, 10)
            self.create_timer(0.2, self._pub_cam)
            self.get_logger().info(f"camera republish from {img}")
        elif img:
            self.get_logger().warn(f"qr_image not found: {img}")

        self.get_logger().info("sim_mavros ready (假 MAVROS, ENU)")

    # ---- services ----
    def _arm_cb(self, req, res):
        self.armed = bool(req.value)
        self.get_logger().info(f"ARM -> {self.armed}")
        res.success = True
        try: res.result = 0
        except Exception: pass
        return res

    def _mode_cb(self, req, res):
        self.mode = req.custom_mode
        self.get_logger().info(f"MODE -> {self.mode}")
        res.mode_sent = True
        return res

    # ---- setpoint ----
    def _sp_cb(self, msg):
        self.target = (msg.position.x, msg.position.y, msg.position.z, msg.yaw)

    # ---- motion + publish ----
    def _tick(self):
        now = time.time()
        dt = max(1e-3, now - self.last)
        self.last = now

        flying = self.armed and self.mode not in ("",)
        tgt = self.target
        if flying and tgt is not None:
            tx, ty, tz, tyaw = tgt
            if self.mode in LAND_MODES:
                tz = 0.0
            # 朝目標移動 (向量限速)
            dx, dy, dz = tx - self.x, ty - self.y, tz - self.z
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            step = self.max_speed * dt
            if dist > 1e-4:
                k = min(1.0, step / dist)
                self.x += dx * k; self.y += dy * k; self.z += dz * k
            # yaw 轉向
            dyaw = math.atan2(math.sin(tyaw - self.yaw), math.cos(tyaw - self.yaw))
            self.yaw += max(-self.yaw_rate*dt, min(self.yaw_rate*dt, dyaw))
            # 落地自動 disarm
            if self.mode in LAND_MODES and self.z <= 0.08:
                self.z = 0.0
                if self.armed:
                    self.armed = False
                    self.get_logger().info("landed -> auto disarm")

        self._pub_pose()

    def _pub_pose(self):
        import random
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        n = self.noise
        m.pose.position.x = self.x + random.uniform(-n, n)
        m.pose.position.y = self.y + random.uniform(-n, n)
        m.pose.position.z = self.z + random.uniform(-n, n)
        # yaw -> quaternion (僅 z 軸)
        m.pose.orientation.z = math.sin(self.yaw / 2.0)
        m.pose.orientation.w = math.cos(self.yaw / 2.0)
        self.pub_pose.publish(m)

    def _pub_state(self):
        s = State()
        s.header.stamp = self.get_clock().now().to_msg()
        s.connected = True
        s.armed = self.armed
        s.guided = True
        s.mode = self.mode
        self.pub_state.publish(s)

    def _pub_cam(self):
        if self._jpeg is None:
            return
        c = CompressedImage()
        c.header.stamp = self.get_clock().now().to_msg()
        c.format = "jpeg"
        c.data = self._jpeg
        self.pub_cam.publish(c)


def main():
    rclpy.init()
    node = SimMavros()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
