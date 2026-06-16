# 室內無人機任務管制系統 — Duckiedrone DD24 (ente)

Topic V「無人載具任務編組管理」期末任務的實作。單機、無 ArUco;以 QR 標的本身做漂移修正。
無人機跑 Duckietown **ente** 發行版(ROS 2 + MAVROS),自寫三支程式負責航點任務、QR 解碼後台與
UTM/FMS 管制台。

> 這份 README 涵蓋兩種東西:**官方 Duckietown ente 環境設定**(燒錄、飛控韌體),以及
> **本專案自寫的三支 script**。前者照官方文件,後者是我們要維護的程式。

---

## 1. 系統組成

| 檔案 | 跑在哪 | 技術 | 角色 |
|------|--------|------|------|
| `mission_node.py` | 無人機 (Raspberry Pi) | ROS 2 / rclpy | 航點狀態機、發 setpoint、武裝/切模式、到拍照點抓幀上傳 |
| `qr_backend.py` | 基地台 (筆電) | FastAPI | 接收幀、穩健解碼 QR、存結果、即時表格 |
| `utm_gui.html` | 基地台 (瀏覽器) | roslibjs | 即時航跡圖、遙測、start/estop、內嵌解碼表格 |

評分對應:`utm_gui.html` 的場域圖 = 「各機位置與軌跡顯示在 UTM GUI」;`qr_backend.py` 的表格
(由 GUI 內嵌) = 「解析字串顯示在後台系統」。

---

## 2. 任務資料流

```
              [基地台 / 筆電]                          [無人機 / Raspberry Pi]
  ┌────────────────────────────────┐       ┌──────────────────────────────────────┐
  │  utm_gui.html (瀏覽器)          │       │  mission_node.py                       │
  │   ├ 訂 /mission/status ─────────┼──ws───┼─◄ 發 /mission/status (遙測,5Hz)        │
  │   ├ 發 /mission/command ────────┼──ws───┼─► start / estop                        │
  │   └ iframe 嵌 QR 後台表格        │  (rosbridge :9090)                            │
  │                                 │       │     │  ▲ /mavros/local_position/pose   │
  │  qr_backend.py (FastAPI :8000)  │       │     ▼  │                               │
  │   ◄── POST /capture (JPEG+位姿) ┼─HTTP──┼── 在 DO_CAPTURE 點抓相機幀             │
  │   └ 解碼 → 存 → 推即時表格        │       │     │  發 /mavros/setpoint_raw/local   │
  └────────────────────────────────┘       │     ▼  (≥20Hz, PositionTarget)        │
                                            │  ros2-mavros ──MAVLink──► 飛控 (FC)    │
                                            └──────────────────────────────────────┘
```

控制鏈核心:`UTM 按 start → mission_node 跑 CSV 航線 → setpoint 給 MAVROS/FC → 到拍照點抓幀
POST → qr_backend 解碼 → 結果與航跡回 UTM`。

---

## 3. 前置作業(官方 ente 環境)

### 3.1 基地台(筆電)

- **Windows 不被官方支援**,需用 **WSL2(Ubuntu)+ Docker Desktop**,dts 裝在 WSL 的 Ubuntu 裡;
  本節所有 `dts` 指令都在 WSL 終端機跑,不是 PowerShell。macOS / 原生 Ubuntu 則可直接用。
- WSL 已知雷:`dts fleet discover` 在同網段**找不到實體機器人**,但 ping / 更新 / 控制不受影響 →
  連無人機請直接用 hostname/IP(如 `amelia.local`)。
- 確認在 **ente** profile:

```bash
dts profile list          # 確認 active 是 ente
pipx upgrade duckietown-shell
dts update
```

### 3.2 燒錄 SD 卡(ente 映像)

**舊版不相容,必須重燒。** 舊 DD24(brown2022 / daffy)用 Balena Etcher 燒預建映像的方式
**在 ente 已不支援**;改用 dts(Pi 4 / Pi 5 通用,底層 OS 自動選):

```bash
dts init_sd_card \
  --hostname MY_ROBOT_NAME \
  --type duckiedrone \
  --configuration DD24 \
  --country TW \
  --wifi "你的SSID:你的密碼"
```

> hostname 只能在此階段設定、之後不能改;只能小寫字母開頭 + 小寫字母與數字。多機環境要唯一。
> 卡片建議 64 GB、U3、Class 10。
>
> **這步是一切的前提**:卡上若還是舊的 `pidrone_pkg` / ROS 1 映像,本專案依賴的 MAVROS、
> `/mavros/*` topic 全都還不存在。

### 3.3 飛控韌體(SpeedyBee F405 v3)

DD24 ente 的飛控是 **SpeedyBee F405 v3**,要刷 **ArduPilot(ArduCopter)** 自訂韌體,透過
**QGroundControl** 的 Firmware Flasher 選 custom 的 `arducopter.bin` 燒入(詳見官方 FC 初始化頁)。
這與燒 SD 卡是**兩段不同的燒錄**,從舊設定過來兩個都要做。

> ⚠️ **PX4 vs ArduPilot 未定**:ente 文件頁面之間有 PX4 與 ArduPilot 混用的不一致。**以實機為準**,
> 燒好開機後跑 `ros2 topic echo /mavros/state` 看 `mode` 欄位:
> - 出現 `GUIDED` / `LOITER` / `ALT_HOLD` → **ArduCopter**
> - 出現 `OFFBOARD` / `POSCTL` / `AUTO.LOITER` → **PX4**
>
> 這直接決定 `mission_node.py` 的模式字串(見 §5.2)。

### 3.4 確認 MAVROS 介面名稱

Duckietown 包裝下 topic/service 可能有 namespace。能連上無人機時先確認,再填進 `mission_node` 參數:

```bash
ros2 topic list   | grep -Ei "mavros|image|camera"
ros2 service list | grep mavros
ros2 topic echo /mavros/state --once      # 確認 FCU 已連線、看 mode 名稱
```

---

## 4. 元件:安裝與執行

### 4.1 `qr_backend.py`(基地台)

```bash
pip install fastapi "uvicorn[standard]" opencv-contrib-python numpy python-multipart pyzbar
sudo apt-get install libzbar0          # pyzbar 在 Linux 需要
python qr_backend.py                    # 預設 0.0.0.0:8000
```

- 即時表格頁:`http://<筆電>:8000/`(投影給助教用)
- 健康檢查:`http://<筆電>:8000/healthz`(確認三個解碼器是否載到)
- 主要 endpoint:`POST /capture`(機上上傳)、`GET /results`(JSON)、`POST /reset`(清除)、
  `GET /image/{wp}`(看該點原圖)
- 解碼用 `wechat_qrcode` + OpenCV + `pyzbar` 三解碼器疊多種前處理;多 QR 時挑最接近畫面中心者。
  結果寫 `results.json`,重啟不掉。
- 環境變數可調:`N_WAYPOINTS`(預設 7)、`CALIB_FILE`(魚眼校正 `calib.npz`,選用)等。

### 4.2 `mission_node.py`(機上,ROS 2)

依賴:ente 映像已含 ROS 2 + MAVROS;額外只需 `pip install requests numpy`。

```bash
ros2 run <your_pkg> mission_node --ros-args \
  -p csv_path:=/path/mission_plan.csv \
  -p qr_url:=http://<筆電>:8000/capture \
  -p camera_topic:=/<你的相機 CompressedImage topic> \
  -p topic_pose:=/mavros/local_position/pose \
  -p srv_setmode:=/mavros/set_mode \
  -p srv_arming:=/mavros/cmd/arming
# 還沒包成 package 也能: python3 mission_node.py --ros-args -p ...
# SITL 想自動跑、不等 UTM 按 start:  -p auto_start:=true
```

行為:50 Hz 背景串流 setpoint(滿足切換前先有 setpoint 的需求)→ 武裝 + 切自動控制模式 →
依 CSV 跑 `NAV_TAKEOFF → NAV_WAYPOINT → DO_CAPTURE_URL → NAV_LAND` → 到拍照點抓 JPEG POST 給後台、
失敗下降重拍。對外發 `/mission/status`、收 `/mission/command`(start / estop)。

### 4.3 `utm_gui.html`(基地台瀏覽器)

用瀏覽器直接開(在跑後台的同一台筆電最省事)。右上「設定」填:

- **rosbridge URL**:`ws://<ROBOT_NAME>.local:9090`
- **QR 後台 URL**:`http://localhost:8000`
- **場域東/北範圍**(公尺,原點=起飛點;依 MD402 大小調)
- **任務 CSV**:載入 `mission_plan.csv` 以畫出規劃航點

> 若連上卻收不到遙測:把檔案最上方 `MSG_STRING` 從 `'std_msgs/msg/String'` 改成 `'std_msgs/String'`
> 再試(rosbridge 版本差異)。

---

## 5. 部署與啟動順序(評測流程)

1. **一次性**:燒 SD 卡(§3.2)+ 刷飛控韌體(§3.3)。
2. 無人機上電、連上 WiFi(ente 容器開機自啟,**不需 SSH**)。等 EKF 收斂(約 10–15 秒)。
3. 確認介面(§3.4),依 `/mavros/state` 的 mode 名稱決定模式字串(§5.2),必要時改 `mission_node`。
4. 筆電啟動後台:`python qr_backend.py`。
5. 機上啟動任務節點(§4.2),**正式評測用 `auto_start:=false`**,等 UTM 觸發。
6. 瀏覽器開 `utm_gui.html`,填 rosbridge / QR URL、載入 CSV、按「套用並連線」。
7. **起飛前檢查**:GUI 顯示已連線、`/mavros/state` 正常、先在 `LOITER`/`ALT_HOLD`(或 PX4 的
   `ALTCTL`)手動確認可武裝且穩定。操作者手放硬體 **KILL**。
8. 按 **啟動任務**(發 `start`)→ 無人機照航線跑、GUI 即時畫軌跡;異常按 **緊急降落**(發 `estop`,
   切 `LAND` / `AUTO.LAND`);真正的緊急切斷靠 Dashboard 硬體 KILL。

### 5.1 座標對齊(最關鍵)

CSV 的 x/y/z 視為「以起飛點為原點的 local ENU」(x=東、y=北、z=上)。MAVROS `setpoint_raw/local`
用 `FRAME_LOCAL_NED` 常數時實際吃 ENU。若你的場域座標定義不同,**只改 `mission_node.py` 的
`transform_wp()` 一處**(軸向交換/變號、yaw 偏移)。**務必先在 SITL 驗證:發 +x setpoint,
無人機真的往你定義的「東」走。**

### 5.2 模式字串(依飛控)

`mission_node.py` 目前用 **PX4** 名稱。若實機是 **ArduCopter**,改:

| 用途 | PX4(現值) | ArduCopter(改成) |
|------|-----------|------------------|
| 離板/位置控制 | `OFFBOARD` | `GUIDED` |
| 降落 | `AUTO.LAND` | `LAND` |

MAVROS 對兩者皆適用,`setpoint_raw/local` 在 GUIDED 下照吃,整體架構不變,只有字串(與
`engage_offboard` 內判斷)需對應。（「OFFBOARD 前 setpoint 要先 >2Hz」是 PX4 專屬,ArduCopter
GUIDED 較寬鬆。）

---

## 6. 無硬體測試(強烈建議先做)

1. 在筆電跑 **SITL**(ArduCopter SITL 或 PX4 SITL)+ MAVROS + QGroundControl。
2. `mission_node` 設 `-p auto_start:=true`,跑通 武裝 → 切模式 → 照 CSV 跑完七點 → 降落,
   並確認 `transform_wp` 出來的方向正確(§5.1)。
3. 接上 `qr_backend.py`,用 `qrcode` 套件產生 7 張同格式 JSON 的碼當測試圖:

```bash
python -c "import qrcode,json; qrcode.make(json.dumps({'crater':1,'diameter':3,'depth':1})).save('t.png')"
curl -F image=@t.png -F waypoint=1 http://localhost:8000/capture
```

4. 開 `utm_gui.html`,確認軌跡、遙測、start/estop、解碼表格端到端都通。

這樣整條流程在裝相機/上真機前就能驗證,只差實際起飛。

---

## 7. CSV 任務計畫格式

欄位(對應任務說明):

```
INDEX, WP, COMMAND, PARAM1, PARAM2, PARAM3, PARAM4, PARAM5
                    (yaw°)  (x m)   (y m)   (z m)   (接受半徑 m)
```

指令:`NAV_TAKEOFF`(起飛到高度)、`NAV_WAYPOINT`(飛到點,進入接受半徑算到達)、
`DO_CAPTURE_URL`(在該位姿懸停、拍照解 QR)、`NAV_LAND`(降落)。評測共 7 個待測點;
QR 內容形如 `{"crater": N, "diameter": N, "depth": N}`(僅數字會變)。

---

## 8. 設定速查

**qr_backend.py**(環境變數):`N_WAYPOINTS`、`CAPTURE_DIR`、`RESULTS_FILE`、`CALIB_FILE`、`PORT`

**mission_node.py**(ROS 參數):`csv_path`、`qr_url`、`camera_topic`、`topic_state/pose/setpoint`、
`srv_arming/setmode`、`setpoint_hz`(50)、`hold_time`(1.0)、`wp_timeout`(40)、`takeoff_z`(1.0)、
`capture_attempts`(3)、`yaw_offset_deg`、`auto_start`(false)

**utm_gui.html**(設定面板 / 檔案頂部):`MSG_STRING`、rosbridge URL、QR URL、場域 x/y 範圍

---

## 9. 已知地雷 / 排錯

- **座標方向錯** → 無人機往錯方向衝。先在 SITL 驗證 `transform_wp`(§5.1)。
- **模式字串不符飛控** → `set_mode` 失敗、起飛不了。以 `/mavros/state` 為準(§5.2)。
- **收不到 topic 訊息** → QoS 不相容是頭號嫌疑(`mission_node` 訂閱用 sensor_data best-effort);
  GUI 則試切 `MSG_STRING`。
- **`wechat_qrcode` 沒載到**(看 `/healthz`)→ 10 cm 小碼解碼率明顯下降。`pip install -U
  opencv-contrib-python`,或補 4 個模型檔(`WECHAT_MODELS` 指到資料夾)。
- **WSL `dts fleet discover` 找不到機器** → 正常,改用 hostname/IP。
- **電池約 5 分鐘** → 七航點的 `hold_time` 與 `wp_timeout` 要抓著這上限調;任務排進去。
- **MD402 地面紋理不足** → 視覺里程計/光流可能失效,影響定位;確認能否鋪墊或實測。
- **ToF 跨桌椅讀值跳變** → 飛過高低差時高度估計會跳,留意。
- **QR 解碼率不足** → `capture()` 內留有「視覺伺服置中」TODO;目前用穩定懸停 + 下降重拍代替。

---

## 10. 待確認 / TODO

- [ ] 確認飛控是 PX4 還是 ArduCopter,對應改 `mission_node.py` 模式字串(§5.2)。
- [ ] 確認 `/mavros/*` topic、service 的確切名稱與 namespace,填入參數(§3.4)。
- [ ] 在 SITL 驗證 `transform_wp` 的 ENU 座標方向(§5.1)。
- [ ] 確認相機 topic 名稱;若為 `sensor_msgs/Image`(raw)而非 `CompressedImage`,於 `image_cb`
      加 `cv_bridge` + `cv2.imencode` 轉 JPEG。
- [ ] (選用)做棋盤格魚眼校正,輸出 `calib.npz`(含 `K`、`D`)放後台目錄,自動多跑去畸變變體。
- [ ] (選用)實作 `capture()` 內視覺伺服置中,提高小碼解碼率。
- [ ] (選用)把 `mission_node` 包成容器 / systemd,做到機上開機自啟。

---

## 檔案清單

- `mission_node.py` — 機上航點任務執行器(ROS 2 / rclpy)
- `qr_backend.py` — QR 解碼後台(FastAPI)
- `utm_gui.html` — UTM/FMS 地面管制台(roslibjs)
- `README.md` — 本文件
