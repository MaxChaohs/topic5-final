#!/usr/bin/env python3
"""
mission_node  —  Duckiedrone DD24 (ente / PX4 / MAVROS, ROS 2) 航點任務執行器

它做什麼
  1. 50 Hz 不停發位置 setpoint 到 /mavros/setpoint_raw/local (OFFBOARD 前就要在流, 否則 PX4 拒切)。
  2. 經 service 武裝 (/mavros/cmd/arming) 並切到 OFFBOARD (/mavros/set_mode)。
  3. 讀 CSV 任務計畫, 跑狀態機: NAV_TAKEOFF -> NAV_WAYPOINT -> DO_CAPTURE_URL -> NAV_LAND。
  4. 用 /mavros/local_position/pose 判斷是否進入接受半徑 (CSV PARAM5)。
  5. 到 DO_CAPTURE 點抓相機 JPEG, POST 給 QR 後台; 失敗就下降一點重拍。
  6. 對 UTM 暴露 /mission/command (start/pause/estop) 與 /mission/status (JSON 遙測, 給軌跡顯示)。

座標系
  MAVROS local 用 FRAME_LOCAL_NED 常數時實際是 ENU (x=東, y=北, z=上)。
  CSV 的 x/y/z 視為「以起飛點為原點的 local ENU」, 統一在 transform_wp() 轉換 (含 yaw 偏移)。

CSV 欄位 (對應任務說明)
  INDEX, WP, COMMAND, PARAM1(yaw deg), PARAM2(x m), PARAM3(y m), PARAM4(z m), PARAM5(accept radius m)

安裝 (機上)
  ROS 2 + MAVROS 已由 Duckietown 容器提供; 額外只需:
  pip install requests numpy

執行
  ros2 run <your_pkg> mission_node --ros-args \
      -p csv_path:=/path/mission_plan.csv \
      -p qr_url:=http://<筆電>:8000/capture \
      -p camera_topic:=/<你的相機 CompressedImage topic>
  # SITL 想自動跑 (不等 UTM 按 start):  -p auto_start:=true

注意 / 待確認
  * /mavros/* topic、service 名稱在 Duckietown 包裝下可能有 namespace; 用 `ros2 topic list | grep mavros`
    / `ros2 service list | grep mavros` 確認後用對應 -p 參數覆寫。
  * 收不到訊息時, QoS 不相容是頭號嫌疑 (見 _SENSOR_QOS 註解)。
  * 相機若發佈 sensor_msgs/Image (raw) 而非 CompressedImage, 見 image_cb 的說明。
  * 真飛前: 先在 SITL 驗證 setpoint 方向正確, 操作者全程手放硬體 KILL。電池約 5 分鐘。
"""

import csv
import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CompressedImage
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode

import requests


# ---------------------------------------------------------------------------
def load_mission(path):
    """讀 CSV -> list of dict。對欄位名空白/大小寫寬容。"""
    plan = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for raw in reader:
            row = { (k or "").strip().upper(): (v or "").strip()
                    for k, v in raw.items() if k }
            def num(key, default=0.0):
                try:
                    return float(row.get(key, "") or default)
                except ValueError:
                    return default
            plan.append({
                "index":   int(num("INDEX")),
                "wp":      int(num("WP")),
                "command": row.get("COMMAND", "").upper(),
                "yaw":     num("PARAM1"),
                "x":       num("PARAM2"),
                "y":       num("PARAM3"),
                "z":       num("PARAM4"),
                "radius":  num("PARAM5", 0.5),
            })
    return plan


def quat_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def dist3(p, target):
    return math.sqrt((p.x - target[0])**2 + (p.y - target[1])**2 + (p.z - target[2])**2)


# ---------------------------------------------------------------------------
class MissionNode(Node):

    def __init__(self):
        super().__init__("mission_node")

        # ---- 參數 (全部可用 --ros-args -p 覆寫) ----
        self.declare_parameter("csv_path", "mission_plan.csv")
        self.declare_parameter("qr_url", "http://127.0.0.1:8000/capture")
        self.declare_parameter("camera_topic", "/camera/image_raw/compressed")
        self.declare_parameter("topic_state", "/mavros/state")
        self.declare_parameter("topic_pose", "/mavros/local_position/pose")
        self.declare_parameter("topic_setpoint", "/mavros/setpoint_raw/local")
        self.declare_parameter("srv_arming", "/mavros/cmd/arming")
        self.declare_parameter("srv_setmode", "/mavros/set_mode")
        self.declare_parameter("setpoint_hz", 50.0)
        self.declare_parameter("hold_time", 1.0)        # 進半徑後需穩定幾秒才算到點
        self.declare_parameter("wp_timeout", 40.0)
        self.declare_parameter("takeoff_z", 1.0)        # NAV_TAKEOFF 無高度時的預設值
        self.declare_parameter("capture_attempts", 3)
        self.declare_parameter("yaw_offset_deg", 0.0)   # 場域座標與 ENU 的整體 yaw 偏移
        self.declare_parameter("auto_start", False)

        g = self.get_parameter
        self.qr_url      = g("qr_url").value
        self.hold_time   = g("hold_time").value
        self.wp_timeout  = g("wp_timeout").value
        self.takeoff_z   = g("takeoff_z").value
        self.attempts    = int(g("capture_attempts").value)
        self.yaw_offset  = math.radians(g("yaw_offset_deg").value)
        self.auto_start  = bool(g("auto_start").value)
        sp_hz            = g("setpoint_hz").value

        self.plan = load_mission(g("csv_path").value)
        self.get_logger().info(f"loaded {len(self.plan)} mission commands")

        # ---- 共享狀態 (跨執行緒) ----
        self.lock = threading.Lock()
        self.state = None            # mavros State
        self.pose = None             # geometry_msgs Point (position)
        self.orient = None           # quaternion
        self.target = None           # (x, y, z, yaw) ENU; None = timer 先不發
        self.latest_jpeg = None      # 最近一張 JPEG bytes
        self.estop = False
        self.phase = "INIT"
        self.cur_wp = 0
        self.start_evt = threading.Event()

        # 位置+yaw setpoint 的 type_mask: 忽略速度/加速度/yaw_rate
        self.TYPE_MASK = (
            PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ |
            PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW_RATE
        )

        cb = ReentrantCallbackGroup()

        # ---- 訂閱 ----
        # _SENSOR_QOS: best-effort 較寬容 — best-effort 訂閱可收 reliable 或 best-effort 發佈者。
        #              若仍收不到, 改用 default QoS 試。
        self.sub_state = self.create_subscription(
            State, g("topic_state").value, self._state_cb, 10, callback_group=cb)
        self.sub_pose = self.create_subscription(
            PoseStamped, g("topic_pose").value, self._pose_cb,
            qos_profile_sensor_data, callback_group=cb)
        self.sub_img = self.create_subscription(
            CompressedImage, g("camera_topic").value, self._image_cb,
            qos_profile_sensor_data, callback_group=cb)
        self.sub_cmd = self.create_subscription(
            String, "/mission/command", self._cmd_cb, 10, callback_group=cb)

        # ---- 發佈 ----
        self.pub_sp = self.create_publisher(
            PositionTarget, g("topic_setpoint").value, 10)   # reliable 發佈, MAVROS 訂閱皆相容
        self.pub_status = self.create_publisher(String, "/mission/status", 10)

        # ---- service client ----
        self.cli_arm  = self.create_client(CommandBool, g("srv_arming").value, callback_group=cb)
        self.cli_mode = self.create_client(SetMode, g("srv_setmode").value, callback_group=cb)

        # ---- timer ----
        self.create_timer(1.0 / sp_hz, self._sp_timer, callback_group=cb)   # setpoint 串流
        self.create_timer(0.2, self._status_timer, callback_group=cb)       # 5 Hz 遙測

    # ------------------- callbacks -------------------
    def _state_cb(self, msg):
        with self.lock:
            self.state = msg

    def _pose_cb(self, msg):
        with self.lock:
            self.pose = msg.pose.position
            self.orient = msg.pose.orientation

    def _image_cb(self, msg):
        # CompressedImage: data 已是 JPEG bytes, 直接保留 (Pi 不必解碼)。
        # 若你的相機發 sensor_msgs/Image(raw): 改訂 Image, 在這裡用 cv_bridge + cv2.imencode 轉 JPEG。
        with self.lock:
            self.latest_jpeg = bytes(msg.data)

    def _cmd_cb(self, msg):
        v = msg.data.strip().lower()
        if v == "start":
            self.start_evt.set()
        elif v in ("estop", "stop", "land", "kill"):
            self.estop = True
            self.get_logger().warn("ESTOP received -> AUTO.LAND")
            try:
                self.cli_mode.call_async(SetMode.Request(custom_mode="AUTO.LAND"))  # fire-and-forget
            except Exception:
                pass

    def _sp_timer(self):
        with self.lock:
            tgt = self.target
        if tgt is None:
            return
        x, y, z, yaw = tgt
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED   # MAVROS: 實際吃 ENU
        msg.type_mask = self.TYPE_MASK
        msg.position.x, msg.position.y, msg.position.z = x, y, z
        msg.yaw = yaw
        self.pub_sp.publish(msg)

    def _status_timer(self):
        with self.lock:
            st, p, o = self.state, self.pose, self.orient
        status = {
            "phase": self.phase,
            "wp": self.cur_wp,
            "total": len(self.plan),
            "armed": bool(st.armed) if st else False,
            "mode": st.mode if st else "",
            "connected": bool(st.connected) if st else False,
            "estop": self.estop,
            "pose": ({"x": p.x, "y": p.y, "z": p.z,
                      "yaw_deg": math.degrees(quat_to_yaw(o))} if (p and o) else None),
            "ts": time.time(),
        }
        import json
        self.pub_status.publish(String(data=json.dumps(status)))

    # ------------------- helpers -------------------
    def set_target(self, x, y, z, yaw):
        with self.lock:
            self.target = (x, y, z, yaw)

    def _call(self, client, req, timeout=5.0):
        """從任務執行緒呼叫 service: call_async + 由背景 executor 完成 future。"""
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f"service {client.srv_name} unavailable")
            return None
        fut = client.call_async(req)
        t0 = time.time()
        while not fut.done() and (time.time() - t0) < timeout and rclpy.ok():
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def set_arm(self, value):
        res = self._call(self.cli_arm, CommandBool.Request(value=value))
        return bool(res and res.success)

    def set_mode(self, mode):
        res = self._call(self.cli_mode, SetMode.Request(custom_mode=mode))
        return bool(res and res.mode_sent)

    def wait_connected(self, timeout=30.0):
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            with self.lock:
                st = self.state
            if st and st.connected:
                return True
            time.sleep(0.2)
        return False

    def wait_pose(self, timeout=30.0):
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            with self.lock:
                p = self.pose
            if p is not None:
                return True
            time.sleep(0.2)
        return False

    def engage_offboard(self, timeout=15.0):
        """確保 setpoint 已在流, 然後切 OFFBOARD 並武裝, 失敗會重試。"""
        time.sleep(1.0)   # 讓 timer 先送出 >2Hz 的 setpoint
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout and not self.estop:
            with self.lock:
                st = self.state
            if st and st.mode != "OFFBOARD":
                self.set_mode("OFFBOARD")
            if st and not st.armed:
                self.set_arm(True)
            with self.lock:
                st = self.state
            if st and st.armed and st.mode == "OFFBOARD":
                self.get_logger().info("armed & OFFBOARD")
                return True
            time.sleep(0.5)
        return False

    def wait_reached(self, target, radius, hold=None, timeout=None):
        hold = self.hold_time if hold is None else hold
        timeout = self.wp_timeout if timeout is None else timeout
        need = max(1, int(hold / 0.1))
        cnt, t0 = 0, time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            if self.estop:
                return False
            with self.lock:
                p = self.pose
            if p is None:
                time.sleep(0.1); continue
            cnt = cnt + 1 if dist3(p, target) <= radius else 0
            if cnt >= need:
                return True
            time.sleep(0.1)
        self.get_logger().warn(f"wait_reached timeout @ {target}")
        return False

    def capture(self, wp, target):
        """在拍照點: 抓最新 JPEG -> POST -> 失敗則下降重拍。

        TODO(視覺伺服): 拍前可加一段把目標 QR 移到畫面中心的微調 (用低解析串流偵測 QR 位置,
                        對 x/y 下小修正), 提高 10cm 小碼解碼率。此骨架先以穩定懸停 + 下降重拍代替。
        """
        x, y, z, yaw = target
        for i in range(self.attempts):
            time.sleep(0.6)   # 等畫面穩定再抓, 避免動態模糊
            with self.lock:
                jpeg = self.latest_jpeg
            if jpeg is None:
                self.get_logger().warn("no camera frame yet")
                time.sleep(0.5); continue
            ok, payload = self._post_qr(wp, jpeg, (x, y, z, yaw))
            if ok:
                self.get_logger().info(f"WP{wp} decoded: {payload.get('text')}")
                return True
            z = max(z - 0.25, 0.5)   # 解不出 -> 降一點重拍
            self.get_logger().info(f"WP{wp} decode failed, descend to z={z:.2f} and retry")
            self.set_target(x, y, z, yaw)
            self.wait_reached((x, y, z), 0.2, hold=0.5, timeout=12)
        self.get_logger().warn(f"WP{wp} capture exhausted attempts")
        return False

    def _post_qr(self, wp, jpeg, target):
        x, y, z, yaw = target
        try:
            r = requests.post(
                self.qr_url,
                files={"image": ("wp.jpg", jpeg, "image/jpeg")},
                data={"waypoint": wp, "x": x, "y": y, "z": z, "yaw": math.degrees(yaw)},
                timeout=5,
            )
            j = r.json()
            return bool(j.get("success")), j
        except Exception as e:
            self.get_logger().warn(f"QR backend post failed: {e}")
            return False, {}

    def transform_wp(self, x, y, z, yaw_deg):
        """CSV (場域座標) -> MAVROS local ENU。預設視為已對齊, 僅 yaw 轉弧度 + 偏移。
        若你的場域定義不同, 改這裡:
          - x/y 軸向不同 -> 在此交換或變號 (例如 return -y, x, z, ...)
          - 起飛點不是原點 -> 減去 self.origin
        """
        yaw = math.radians(yaw_deg) + self.yaw_offset
        return x, y, z, yaw

    def land_and_disarm(self):
        self.phase = "LAND"
        self.set_mode("AUTO.LAND")     # 讓 PX4 自己降 (比 OFFBOARD 手動降 z 穩)
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < 25:
            with self.lock:
                st = self.state
            if st and not st.armed:
                break
            time.sleep(0.5)
        self.set_arm(False)
        self.phase = "DONE"

    # ------------------- mission state machine -------------------
    def run_mission(self):
        self.phase = "WAIT_FCU"
        self.get_logger().info("waiting for FCU connection ...")
        if not self.wait_connected():
            self.get_logger().error("FCU not connected; abort"); return

        self.get_logger().info("waiting for local position / EKF ...")
        if not self.wait_pose():
            self.get_logger().error("no pose; abort"); return
        time.sleep(2.0)   # EKF 收斂緩衝

        if not self.auto_start:
            self.phase = "WAIT_START"
            self.get_logger().info("ready. waiting for /mission/command = 'start' ...")
            while rclpy.ok() and not self.start_evt.is_set() and not self.estop:
                time.sleep(0.1)
            if self.estop:
                return

        with self.lock:
            p0, o0 = self.pose, self.orient
        self.origin = (p0.x, p0.y, p0.z)
        cur_yaw = quat_to_yaw(o0)
        self.get_logger().info(f"origin = {self.origin}")

        for cmd in self.plan:
            if self.estop or not rclpy.ok():
                break
            self.cur_wp = cmd["wp"]
            c = cmd["command"]
            X, Y, Z, YAW = self.transform_wp(cmd["x"], cmd["y"], cmd["z"], cmd["yaw"])
            radius = cmd["radius"] or 0.5
            self.get_logger().info(f"[{cmd['index']}] {c} -> ({X:.2f},{Y:.2f},{Z:.2f}) r={radius}")

            if c == "NAV_TAKEOFF":
                self.phase = "TAKEOFF"
                z = Z if Z > 0 else self.takeoff_z
                self.set_target(self.origin[0], self.origin[1], z, cur_yaw)
                if not self.engage_offboard():
                    self.get_logger().error("arm/OFFBOARD failed; abort")
                    self.land_and_disarm(); return
                self.wait_reached((self.origin[0], self.origin[1], z), 0.2, hold=1.0, timeout=20)

            elif c == "NAV_WAYPOINT":
                self.phase = "GOTO"
                self.set_target(X, Y, Z, YAW)
                self.wait_reached((X, Y, Z), radius)

            elif c == "DO_CAPTURE_URL":
                self.phase = "CAPTURE"
                self.set_target(X, Y, Z, YAW)
                if self.wait_reached((X, Y, Z), radius):
                    self.capture(cmd["wp"], (X, Y, Z, YAW))

            elif c == "NAV_LAND":
                self.land_and_disarm()
                return

            else:
                self.get_logger().warn(f"unknown command {c}; skip")

        # 計畫跑完仍保險降落
        self.land_and_disarm()


# ---------------------------------------------------------------------------
def main():
    rclpy.init()
    node = MissionNode()

    # 背景執行緒 spin executor; 任務邏輯在主執行緒跑 (可阻塞)。
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.run_mission()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().error(f"mission crashed: {e}")
        try:
            node.land_and_disarm()
        except Exception:
            pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
