# 部署指南 — 室內無人機任務管制系統 (Duckiedrone DD24 · ente · PX4 + MAVROS)

Topic V「無人載具任務編組管理」期末實作。單機、無 ArUco;以 QR 標的本身做漂移修正。
本文件**自給自足**:照著做即可從零(WSL 環境)→ 無硬體驗證 → 實機飛行。

> **已驗證狀態(交付時)**
> - 無硬體模擬(SIM)整條鏈已實測通過:遙測、航跡、QR 解碼、GUI 全部正常。
> - 目標無人機經 `docker ps` 確認為 **PX4 + MAVROS**(容器有 `dt-px4`、`ros2-mavros`)。
>   → 因此 `mission_node.py` 的模式字串 `OFFBOARD` / `AUTO.LAND` **正確,不要改成 GUIDED/LAND**。
> - 座標方向已在 SIM 驗證正確(`transform_wp` 預設可用)。

---

## 0. 檔案清單

| 檔案 | 跑在哪 | 角色 |
|------|--------|------|
| `mission_node.py` | **無人機** (Pi, ROS 2/rclpy) | 航點狀態機、發 setpoint、武裝/切模式、到拍照點抓幀上傳 |
| `qr_backend.py` | 基地台 (筆電, FastAPI) | 接收幀、穩健解碼 QR、存結果、即時表格 |
| `utm_gui.html` | 基地台 (瀏覽器, roslibjs) | 即時航跡圖、遙測、start/estop、內嵌解碼表格 |
| `sim_mavros.py` | 基地台 (僅 SIM 用) | 假 MAVROS,無硬體時取代真飛控驗證邏輯 |
| `sample_mission_plan.csv` | — | SIM 用範例航線(正式評測換成 7 點 CSV) |
| `DEPLOYMENT.md` | — | 本文件 |

**核心觀念:SIM 與實機唯一的差別,是 `mission_node` 連「假 MAVROS(`sim_mavros.py`)」還是
「真飛控(無人機上的 `ros2-mavros` 容器)」。其餘三支與 GUI 完全不動,只改連線位址。**

---

## 1. 系統資料流

```
              [基地台 / 筆電]                          [無人機 / Raspberry Pi (ente)]
  ┌────────────────────────────────┐       ┌──────────────────────────────────────┐
  │  utm_gui.html (瀏覽器)          │       │  mission_node.py                       │
  │   ├ 訂 /mission/status ─────────┼──ws───┼─◄ 發 /mission/status (遙測,5Hz)        │
  │   ├ 發 /mission/command ────────┼──ws───┼─► start / estop                        │
  │   └ iframe 嵌 QR 後台表格        │  (ros2-rosbridge-websocket :9090)             │
  │                                 │       │     │  ▲ /mavros/local_position/pose   │
  │  qr_backend.py (FastAPI :8000)  │       │     ▼  │                               │
  │   ◄── POST /capture (JPEG+位姿) ┼─HTTP──┼── 在 DO_CAPTURE 點抓相機幀             │
  │   └ 解碼 → 存 → 推即時表格        │       │     │  發 /mavros/setpoint_raw/local   │
  └────────────────────────────────┘       │     ▼  (≥20Hz, PositionTarget)        │
                                            │  ros2-mavros ──MAVLink──► PX4 (dt-px4) │
        SIM 時: 無人機那欄改由             └──────────────────────────────────────┘
        sim_mavros.py 在筆電本機取代
```

---

## 2. 基地台環境設定(Windows + WSL)

> macOS / 原生 Ubuntu 可跳過 WSL 細節,其餘相同。

### 2.1 WSL + ROS 2

1. Windows 安裝 WSL2 + Ubuntu(PowerShell:`wsl --install -d Ubuntu-22.04`),安裝 **Docker
   Desktop** 並在 Settings → Resources → WSL Integration 開啟此 distro。
2. 確認 Ubuntu 版本決定 ROS 2 distro:`lsb_release -sr` → `22.04` 用 **humble**、`24.04` 用 **jazzy**
   (本文件以 humble 示範,自行替換)。
3. 安裝 ROS 2 與本專案需要的套件(若已裝過 ROS 2,只跑最後一行的額外套件):

```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release software-properties-common
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-ros-base ros-humble-rosbridge-suite ros-humble-mavros-msgs libzbar0
```

### 2.2 環境隔離(避免與其他 ROS workspace 衝突)

若這台 WSL 還有別的 ROS 專案(例如 Gazebo/PX4 的 `warehouse_uav_ws`),**不要全域自動 source 它**,
否則 `px4_msgs` 等會污染環境。檢查並改用切換函式:

```bash
grep -n "setup.bash" ~/.bashrc        # 若有 source .../install/setup.bash 的行, 註解掉
cat >> ~/.bashrc << 'EOF'

# ---- ROS 環境切換 (手動) ----
duckie_ros() { source /opt/ros/humble/setup.bash; echo "[ROS2 base only — Duckietown]"; }
warehouse()  { source /opt/ros/humble/setup.bash; source ~/warehouse_uav_ws/install/setup.bash; echo "[Gazebo ws]"; }
EOF
source ~/.bashrc
```

之後**每開一個要用 ROS 2 的終端機,先打 `duckie_ros`**(它只對該終端機生效)。要回別的專案才打
`warehouse`,且兩者別在同一視窗都打。

> 提醒:`px4_msgs` 若出現在你的環境,那是**其他 Gazebo 專案**帶來的,**與 DD24 無關**——
> DD24 走 MAVROS(`mavros_msgs`),不是 `px4_msgs`。

### 2.3 安裝 Duckietown Shell(dts,用於燒卡與連無人機)

前置帳號:GitHub、DockerHub(建一組 **PAT** token)、Duckietown(到 hub.duckietown.com/token 拿 token)。

```bash
sudo apt install -y git git-lfs pipx
pipx ensurepath                 # 之後重開終端機讓 PATH 生效
pipx install duckietown-shell
which dts                       # 應印出 dts 路徑

dts                             # 上下鍵選 ente, Enter, 貼上 Duckietown Token, Enter
dts profile list                # 確認 active 是 ente (不是再 dts profile switch ente)
dts config docker credentials set --username DOCKERHUB_USERNAME --password DOCKERHUB_ACCESS_TOKEN
dts update
```

### 2.4 Python 相依

```bash
pip install --user requests numpy "qrcode[pil]"                                                  # ROS 節點 + 產生測試 QR
pip install --user fastapi "uvicorn[standard]" opencv-contrib-python python-multipart pyzbar      # QR 後台
# 若出現 externally-managed-environment, 每個 pip 加 --break-system-packages
```

---

## 3. 無硬體測試(SIM)— 上實機前必做

把五個檔放到同一個工作目錄(例:`~/topic5`)。**這套不需要任何無人機**,在筆電本機完整跑得起來,
用來驗證程式邏輯與 GUI。

1. 進乾淨環境並產生測試 QR 圖:

```bash
duckie_ros && cd ~/topic5
python3 -c "import qrcode,json; qrcode.make(json.dumps({'crater':1,'diameter':3,'depth':1})).save('qr.jpg')"
```

2. 開四個終端機,**每個都先 `duckie_ros && cd ~/topic5`**:

```bash
# T1 — rosbridge
ros2 launch rosbridge_server rosbridge_websocket_launch.xml

# T2 — 假 MAVROS (含相機畫面)
python3 sim_mavros.py --ros-args -p qr_image:=qr.jpg -p camera_topic:=/camera/image_raw/compressed

# T3 — QR 後台 (純 python, 不 source ROS 也行)
python3 qr_backend.py

# T4 — 任務節點 (auto_start 直接跑, 不等 GUI)
python3 mission_node.py --ros-args \
  -p csv_path:=sample_mission_plan.csv \
  -p qr_url:=http://localhost:8000/capture \
  -p camera_topic:=/camera/image_raw/compressed \
  -p auto_start:=true
```

3. Windows 瀏覽器開 `utm_gui.html`(直接開檔即可),右上「設定」填:rosbridge `ws://localhost:9090`、
   QR `http://localhost:8000`,載入 `sample_mission_plan.csv`,按「套用並連線」。

**成功判準(交付時已實測達成)**:T4 log 走 `TAKEOFF → GOTO → CAPTURE → LAND`;GUI 遙測出現真實
數字、飛行模式走到 `AUTO.LAND`、FCU 已連線、航跡沿航點畫出完整路線、QR 後台表格亮出
`{"crater":1,"diameter":3,"depth":1}` 與縮圖(範例 3 個拍照點 → 3/7,其餘非拍照點維持「待測」屬正常)。

> 順帶驗座標:範例第二點 y=1.5(北),GUI 上無人機應往**上**移動。往錯方向才需改 `transform_wp`。
> 想重看一次,重跑 T4 即可(T1–T3 不動)。

---

## 4. 部署到實機(PX4 + MAVROS)

SIM 驗證通過後才進行。**把 `sim_mavros.py` 丟掉,改連無人機的 `ros2-mavros`;其餘三支與 GUI 不動。**

### 4.1 無人機端準備

若尚未燒錄 ente 映像(在基地台 WSL 跑;舊的 Etcher/brown2022 映像在 ente 不支援,須重燒):

```bash
dts init_sd_card --hostname MY_ROBOT_NAME --type duckiedrone --configuration DD24 \
  --country TW --wifi "你的SSID:你的密碼"
```

並依官方步驟用 QGroundControl 刷 PX4 飛控韌體(SpeedyBee F405 v3)。開機後在無人機上確認容器健康:

```bash
docker ps --format "table {{.Names}}\t{{.Status}}"
# ros2-mavros / dt-px4 / ros2-rosbridge-websocket / ros2-camera 應為 healthy
```

> ⚠️ **務必檢查 `driver-tof`**。若它一直 `Restarting`(已知在某些機器上發生),ToF 測距壞掉會讓
> PX4 的 EKF/定高出問題、可能武裝被拒或高度亂跳。先 `docker logs --tail 50 driver-tof` 查原因
> (常見:I2C/接線),修好再飛。

### 4.2 抓真實 topic / service 名稱

SSH 進無人機(或用其終端),進 MAVROS 容器看實際名稱(可能有 namespace):

```bash
docker exec -it ros2-mavros bash
ros2 topic list   | grep -Ei "mavros|camera|image|tof"
ros2 service list | grep mavros
ros2 topic echo /mavros/state --once       # 確認 connected=true; mode 應為 PX4 名稱
```

把**相機 topic** 與 mavros 的 **topic/service** 確切名稱記下,填進下一步參數。

### 4.3 在無人機上跑 `mission_node`

OFFBOARD 需與 MAVROS co-located 才穩,故跑在無人機上(最快的方式是進 `ros2-mavros` 容器跑):

```bash
# 在基地台把檔案送上無人機 (或用 dts/scp)
docker cp mission_node.py ros2-mavros:/tmp/
docker cp <正式7點>.csv  ros2-mavros:/tmp/mission_plan.csv

docker exec -it ros2-mavros bash
pip install requests numpy
python3 /tmp/mission_node.py --ros-args \
  -p csv_path:=/tmp/mission_plan.csv \
  -p qr_url:=http://<基地台IP>:8000/capture \
  -p camera_topic:=/<4.2查到的相機 topic> \
  -p auto_start:=false
  # 若 mavros topic/service 有 namespace, 再加:
  #   -p topic_state:=... -p topic_pose:=... -p topic_setpoint:=...
  #   -p srv_arming:=... -p srv_setmode:=...
```

> 進階(選用):正式可把 `mission_node` 包成容器 / systemd 做到開機自啟,免每次手動執行。
> 趕進度先用上述手動方式即可。

### 4.4 基地台跑後台與 GUI

```bash
cd ~/topic5
python3 qr_backend.py            # 留在筆電
```

`utm_gui.html` 設定改為連**無人機**:rosbridge `ws://<MY_ROBOT_NAME>.local:9090`、
QR 維持 `http://<基地台IP>:8000`、載入正式 7 點 CSV、按「套用並連線」。

> ⚠️ **網路要同段**:無人機若在 AP 模式(`wifi-access-point` 容器在跑),基地台要連上它的 WiFi;
> 或把無人機切到實驗室 WiFi(managed)。`mission_node` 要 POST 到基地台、GUI 要連無人機,
> **雙向都要能通**。場域圖的東/北範圍依 MD402 實際大小調整。

### 4.5 模式字串

目標機已確認 **PX4**,故 `mission_node.py` 內的 `OFFBOARD` / `AUTO.LAND` **正確,不需修改**。
(萬一你的機器 `/mavros/state` 顯示 `GUIDED`/`LOITER` 等 ArduCopter 名稱,才把 `OFFBOARD`→`GUIDED`、
`AUTO.LAND`→`LAND`,並對應改 `engage_offboard` 內的模式判斷。)

---

## 5. 評測當天操作流程

1. 無人機上電、連 WiFi、等 EKF 收斂(約 10–15 秒);`docker ps` 確認健康(尤其 `driver-tof`)。
2. 基地台啟動 `qr_backend.py`;在無人機上啟動 `mission_node`(§4.3,`auto_start:=false`)。
3. 瀏覽器開 `utm_gui.html`,連無人機 rosbridge、載入正式 CSV,確認 GUI 顯示「已連線」、
   遙測有數字、`/mavros/state` 正常。
4. **安全首飛**:先用 Dashboard/QGroundControl 以 `LOITER` → `ALTITUDE` 手動確認可武裝、能穩定
   懸停;**操作者全程手放硬體 KILL**;先低空、短航線。
5. 確認方向正確(+y 往北)後,按 GUI「**啟動任務**」(發 start)→ 無人機照航線跑、GUI 即時畫軌跡、
   QR 結果逐點亮起。異常按「**緊急降落**」(發 estop,切 LAND);真正緊急用硬體 KILL。

---

## 6. CSV 任務計畫格式

```
INDEX, WP, COMMAND, PARAM1, PARAM2, PARAM3, PARAM4, PARAM5
                    (yaw°)  (x m)   (y m)   (z m)   (接受半徑 m)
```

座標為「以起飛點為原點的 local ENU」(x=東、y=北、z=上)。指令:
`NAV_TAKEOFF`(起飛到高度)、`NAV_WAYPOINT`(飛到點,進接受半徑算到達)、
`DO_CAPTURE_URL`(在該位姿懸停拍照解 QR)、`NAV_LAND`(降落)。
評測共 7 個待測點;QR 內容形如 `{"crater": N, "diameter": N, "depth": N}`(僅數字會變)。

---

## 7. 參數速查

**mission_node.py**(`--ros-args -p`):`csv_path`、`qr_url`、`camera_topic`、
`topic_state/pose/setpoint`、`srv_arming/setmode`、`setpoint_hz`(50)、`hold_time`(1.0)、
`wp_timeout`(40)、`takeoff_z`(1.0)、`capture_attempts`(3)、`yaw_offset_deg`、`auto_start`(false)

**qr_backend.py**(環境變數):`N_WAYPOINTS`(7)、`CAPTURE_DIR`、`RESULTS_FILE`、`CALIB_FILE`、`PORT`

**sim_mavros.py**(SIM 用,`-p`):`qr_image`、`camera_topic`、`max_speed`、`noise`

**utm_gui.html**(設定面板/檔頂):`MSG_STRING`、rosbridge URL、QR URL、場域 x/y 範圍

---

## 8. 排錯

- **`duckie_ros: command not found`** → `.bashrc` 未生效。`source ~/.bashrc` 或重開終端機;
  用 `type duckie_ros` 確認函式存在。
- **`ModuleNotFoundError: mavros_msgs`** → 沒先 `duckie_ros`,或 `ros-humble-mavros-msgs` 未裝。
- **GUI 顯示「已連線」但遙測全是 `—`** → `mission_node`/`sim_mavros` 沒在跑;或把 `utm_gui.html`
  頂部 `MSG_STRING` 改成 `'std_msgs/String'`。
- **場域圖只有起飛點、沒有航點** → CSV 沒載對或座標超出東/北範圍;確認載入的是正確 CSV、調整範圍。
- **瀏覽器連不到 `localhost`** → WSL 較舊時,`hostname -I` 取 WSL IP 代替 localhost。
- **實機 GUI 連不到 / POST 失敗** → 網路不同段(AP 模式);讓基地台與無人機在同一 WiFi。
- **`driver-tof` Restarting** → ToF 壞,EKF/定高會出問題;`docker logs driver-tof` 查接線/I2C,飛前修好。
- **QR 解碼率低 / `/healthz` 顯示 wechat 未載到** → `pip install -U opencv-contrib-python`,或補
  wechat 4 個模型檔(`WECHAT_MODELS` 指向資料夾)。
- **無人機往錯方向飛** → 改 `mission_node.py` 的 `transform_wp()`(軸向/yaw 偏移);先在 SIM 驗。

---

## 9. 安全須知

- 操作者**全程手放硬體 KILL**,軟體 `estop` 只切 LAND、非緊急斷電。
- 電池約 **5 分鐘**;7 航點的 `hold_time`/`wp_timeout` 要抓著此上限,任務排得進去。
- 室內、低空、先短航線;確認 EKF 收斂、`driver-tof` 正常再武裝。
- 首飛務必先手動模式(LOITER/ALTITUDE)確認穩定,再切 OFFBOARD。

---

## 附錄:待確認 / TODO

- [ ] 取得並填入相機 topic 與(若有 namespace 的)mavros topic/service 名稱(§4.2)。
- [ ] 修好 `driver-tof`(§4.1)。
- [ ] 正式 7 點 CSV(座標依 MD402 量測,以起飛點為原點)。
- [ ] (選用)相機 topic 若為 `sensor_msgs/Image`(raw),於 `mission_node` 的 `image_cb` 加
      `cv_bridge` + `cv2.imencode` 轉 JPEG。
- [ ] (選用)`mission_node` 包成容器/systemd 做開機自啟。
- [ ] (選用)`capture()` 內視覺伺服置中、魚眼校正 `calib.npz`,提高小碼解碼率。
