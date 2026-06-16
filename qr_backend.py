"""
QR 解碼後台 (UTM/FMS backend)  —  Duckiedrone DD24 期末任務

職責
  1. POST /capture : 機上 mission_node 在 DO_CAPTURE 點上傳一張幀 (+ 航點與位姿)，
                     後台穩健解碼，回傳 success 讓機上決定是否下降重拍。
  2. 儲存每個航點的解碼字串 (即評分要求的「字串顯示在後台」)，寫入 results.json，
     重啟不掉資料。
  3. GET / : 一頁即時表格 (7 個航點 + 縮圖)，WebSocket 即時更新，可直接投影給助教。

解碼策略
  wechat_qrcode + OpenCV QRCodeDetector + pyzbar 三解碼器，
  各自再套灰階 / 放大 / CLAHE / 自適應二值化等變體，任一條解出即可。
  畫面內有多個 QR 時，挑 bbox 中心最接近影像正中的那一個。

安裝
  pip install fastapi "uvicorn[standard]" opencv-contrib-python numpy python-multipart pyzbar
  # pyzbar 在 Linux 需要系統套件: sudo apt-get install libzbar0
執行
  python qr_backend.py            # 預設 0.0.0.0:8000
  # 或: uvicorn qr_backend:app --host 0.0.0.0 --port 8000
"""

import os
import io
import json
import asyncio
import datetime as dt
from typing import Optional

import numpy as np
import cv2

from fastapi import FastAPI, UploadFile, File, Form, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse, FileResponse
from fastapi.middleware.cors import CORSMiddleware

# ----------------------------------------------------------------------------
# 設定
# ----------------------------------------------------------------------------
N_WAYPOINTS   = int(os.getenv("N_WAYPOINTS", "7"))          # 評測共 7 個待測點
CAPTURE_DIR   = os.getenv("CAPTURE_DIR", "captures")        # 上傳幀存放處
RESULTS_FILE  = os.getenv("RESULTS_FILE", "results.json")   # 結果持久化
CALIB_FILE    = os.getenv("CALIB_FILE", "calib.npz")        # 魚眼校正 (選用): 內含 K, D
EXPECTED_KEYS = {"crater", "diameter", "depth"}             # 範例字串的固定 schema

os.makedirs(CAPTURE_DIR, exist_ok=True)

# ----------------------------------------------------------------------------
# 解碼器初始化 (能用哪個就用哪個，缺了也能降級運作)
# ----------------------------------------------------------------------------
def _init_wechat():
    try:
        # 新版 opencv-contrib 內建模型，可無參數建構
        return cv2.wechat_qrcode.WeChatQRCode()
    except Exception:
        # 退而求其次：若手動下載了 4 個模型檔，放在 WECHAT_MODELS 指向的資料夾
        d = os.getenv("WECHAT_MODELS", "")
        try:
            return cv2.wechat_qrcode.WeChatQRCode(
                os.path.join(d, "detect.prototxt"),
                os.path.join(d, "detect.caffemodel"),
                os.path.join(d, "sr.prototxt"),
                os.path.join(d, "sr.caffemodel"),
            )
        except Exception:
            return None

WECHAT = _init_wechat()
CVDET  = cv2.QRCodeDetector()

try:
    from pyzbar.pyzbar import decode as zbar_decode
    HAVE_ZBAR = True
except Exception:
    zbar_decode = None
    HAVE_ZBAR = False

# 魚眼校正參數 (選用)
_K = _D = None
if os.path.exists(CALIB_FILE):
    try:
        _c = np.load(CALIB_FILE)
        _K, _D = _c["K"], _c["D"]
        print(f"[calib] 已載入魚眼校正參數 from {CALIB_FILE}")
    except Exception as e:
        print(f"[calib] 載入失敗，跳過去畸變: {e}")


# ----------------------------------------------------------------------------
# 影像前處理變體
# ----------------------------------------------------------------------------
def build_variants(bgr):
    """回傳 [(img, scale), ...]；scale 用來把座標換算回原圖。"""
    vs = [(bgr, 1.0)]

    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    vs.append((gray, 1.0))

    h, w = gray.shape[:2]
    if max(h, w) < 1600:                       # 小圖 (例如已裁切) 才放大，避免全解析爆記憶體
        up = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        vs.append((up, 2.0))

    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    vs.append((clahe, 1.0))

    th = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                               cv2.THRESH_BINARY, 31, 5)
    vs.append((th, 1.0))

    # 魚眼去畸變 (有提供 calib.npz 才做)
    if _K is not None and _D is not None:
        try:
            und = cv2.fisheye.undistortImage(bgr, _K, _D, Knew=_K)
            vs.insert(0, (und, 1.0))           # 放最前面優先嘗試
        except Exception:
            pass

    return vs


# ----------------------------------------------------------------------------
# 三個解碼器包裝：統一回傳 [(text, (cx, cy)), ...]，座標為該 img 內座標
# ----------------------------------------------------------------------------
def _center_from_points(pts, img):
    try:
        p = np.array(pts, dtype=float).reshape(-1, 2)
        return (float(p[:, 0].mean()), float(p[:, 1].mean()))
    except Exception:
        return (img.shape[1] / 2.0, img.shape[0] / 2.0)

def dec_wechat(img):
    out = []
    if WECHAT is None:
        return out
    try:
        texts, points = WECHAT.detectAndDecode(img)
        for i, t in enumerate(texts):
            if t:
                pts = points[i] if points is not None and i < len(points) else None
                out.append((t, _center_from_points(pts, img)))
    except Exception:
        pass
    return out

def dec_cv(img):
    out = []
    try:
        ok, infos, points, _ = CVDET.detectAndDecodeMulti(img)
        if ok and infos:
            for i, t in enumerate(infos):
                if t:
                    pts = points[i] if points is not None and i < len(points) else None
                    out.append((t, _center_from_points(pts, img)))
    except Exception:
        pass
    return out

def dec_zbar(img):
    out = []
    if not HAVE_ZBAR:
        return out
    try:
        for d in zbar_decode(img):
            try:
                t = d.data.decode("utf-8")
            except Exception:
                t = d.data.decode("latin-1", "ignore")
            if t:
                r = d.rect
                out.append((t, (r.left + r.width / 2.0, r.top + r.height / 2.0)))
    except Exception:
        pass
    return out

DECODERS = [dec_wechat, dec_cv, dec_zbar]


def decode_frame(bgr):
    """對整張圖跑所有解碼器 x 所有變體，回傳挑選後的最佳 (text, n_candidates)。

    多個 QR 時挑「中心最接近影像正中」者 —— 對應拍照前已把目標置中的策略。
    """
    H, W = bgr.shape[:2]
    img_center = np.array([W / 2.0, H / 2.0])

    candidates = {}                             # text -> center(原圖座標)
    for img, scale in build_variants(bgr):
        for dec in DECODERS:
            for text, (cx, cy) in dec(img):
                if text not in candidates:
                    candidates[text] = (cx / scale, cy / scale)

    if not candidates:
        return None, 0

    best, best_d = None, 1e18
    for text, c in candidates.items():
        d = float(np.linalg.norm(np.array(c) - img_center))
        if d < best_d:
            best, best_d = text, d
    return best, len(candidates)


def parse_payload(text):
    """嘗試解析 {"crater":N,"diameter":N,"depth":N}。回傳 (parsed_dict|None, valid_bool)。"""
    if text is None:
        return None, False
    try:
        obj = json.loads(text)
    except Exception:
        return None, False
    valid = isinstance(obj, dict) and EXPECTED_KEYS.issubset(set(obj.keys()))
    return obj, valid


# ----------------------------------------------------------------------------
# 結果儲存 (記憶體 + JSON 持久化)
# ----------------------------------------------------------------------------
RESULTS = {}    # waypoint(int) -> dict

def _load():
    global RESULTS
    if os.path.exists(RESULTS_FILE):
        try:
            with open(RESULTS_FILE, "r", encoding="utf-8") as f:
                RESULTS = {int(k): v for k, v in json.load(f).items()}
            print(f"[results] 已載入 {len(RESULTS)} 筆既有結果")
        except Exception as e:
            print(f"[results] 載入失敗，從空白開始: {e}")

def _save():
    try:
        with open(RESULTS_FILE, "w", encoding="utf-8") as f:
            json.dump(RESULTS, f, ensure_ascii=False, indent=2)
    except Exception as e:
        print(f"[results] 寫檔失敗: {e}")

def snapshot():
    return [RESULTS[k] for k in sorted(RESULTS.keys())]

_load()


# ----------------------------------------------------------------------------
# FastAPI app
# ----------------------------------------------------------------------------
app = FastAPI(title="Duckiedrone QR Backend")
app.add_middleware(
    CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"],
)

class WSManager:
    def __init__(self):
        self.conns: list[WebSocket] = []

    async def connect(self, ws: WebSocket):
        await ws.accept()
        self.conns.append(ws)
        await ws.send_json({"type": "snapshot", "results": snapshot(),
                            "n_waypoints": N_WAYPOINTS})

    def disconnect(self, ws: WebSocket):
        if ws in self.conns:
            self.conns.remove(ws)

    async def broadcast(self):
        payload = {"type": "snapshot", "results": snapshot(),
                   "n_waypoints": N_WAYPOINTS}
        dead = []
        for ws in self.conns:
            try:
                await ws.send_json(payload)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.disconnect(ws)

mgr = WSManager()


@app.get("/healthz")
def healthz():
    return {
        "ok": True,
        "decoders": {
            "wechat_qrcode": WECHAT is not None,
            "opencv_qrdetector": True,
            "pyzbar": HAVE_ZBAR,
        },
        "fisheye_undistort": _K is not None,
        "n_waypoints": N_WAYPOINTS,
        "stored": len(RESULTS),
    }


@app.post("/capture")
async def capture(
    image: UploadFile = File(...),
    waypoint: int = Form(...),
    x: Optional[float] = Form(None),
    y: Optional[float] = Form(None),
    z: Optional[float] = Form(None),
    yaw: Optional[float] = Form(None),
):
    raw = await image.read()
    arr = np.frombuffer(raw, np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None:
        return JSONResponse({"success": False, "error": "decode_image_failed"}, status_code=400)

    text, n_cand = decode_frame(bgr)
    parsed, valid = parse_payload(text)
    ts = dt.datetime.now().isoformat(timespec="seconds")

    # 存原始幀 (保留原品質，方便報告與重看)
    img_path = os.path.join(CAPTURE_DIR, f"wp_{waypoint:02d}.jpg")
    try:
        with open(img_path, "wb") as f:
            f.write(raw)
    except Exception:
        pass

    record = {
        "waypoint": waypoint,
        "text": text,
        "parsed": parsed,
        "valid": valid,
        "num_candidates": n_cand,
        "pose": {"x": x, "y": y, "z": z, "yaw": yaw},
        "image_url": f"/image/{waypoint}",
        "ts": ts,
    }

    # 覆寫規則：成功 / 該點尚無紀錄 / 舊紀錄也失敗 → 才覆寫。
    # 避免「成功後的重拍失敗」把好結果洗掉。
    old = RESULTS.get(waypoint)
    if valid or old is None or not old.get("valid"):
        RESULTS[waypoint] = record
        _save()

    await mgr.broadcast()
    return {"success": valid, "waypoint": waypoint, "text": text,
            "parsed": parsed, "num_candidates": n_cand}


@app.get("/results")
def results():
    return {"n_waypoints": N_WAYPOINTS, "results": snapshot()}


@app.post("/reset")
async def reset():
    RESULTS.clear()
    _save()
    await mgr.broadcast()
    return {"ok": True}


@app.get("/image/{waypoint}")
def image(waypoint: int):
    p = os.path.join(CAPTURE_DIR, f"wp_{waypoint:02d}.jpg")
    if os.path.exists(p):
        return FileResponse(p, media_type="image/jpeg")
    return JSONResponse({"error": "not_found"}, status_code=404)


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await mgr.connect(ws)
    try:
        while True:
            await ws.receive_text()      # 前端不送東西，保持連線即可
    except WebSocketDisconnect:
        mgr.disconnect(ws)
    except Exception:
        mgr.disconnect(ws)


# ----------------------------------------------------------------------------
# 即時表格頁 (投影用)
# ----------------------------------------------------------------------------
PAGE = """<!doctype html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Mission QR Results</title>
<style>
  :root{color-scheme:light dark}
  body{font-family:system-ui,-apple-system,"Noto Sans TC",sans-serif;margin:0;padding:24px;
       background:#0f1115;color:#e7e9ee}
  h1{font-size:20px;font-weight:600;margin:0 0 4px}
  .bar{display:flex;align-items:center;gap:12px;margin:0 0 16px;font-size:14px;color:#9aa0aa}
  .dot{width:9px;height:9px;border-radius:50%;background:#c0392b;display:inline-block}
  .dot.on{background:#27ae60}
  button{background:#1f6feb;color:#fff;border:0;border-radius:8px;padding:7px 14px;
         font-size:14px;cursor:pointer}
  table{width:100%;border-collapse:collapse;font-size:14px}
  th,td{padding:10px 12px;border-bottom:1px solid #232734;text-align:left;vertical-align:middle}
  th{color:#9aa0aa;font-weight:500;font-size:12px;text-transform:uppercase;letter-spacing:.04em}
  td.num{font-variant-numeric:tabular-nums}
  code{background:#181b22;border-radius:6px;padding:2px 6px;font-size:13px}
  img{height:54px;border-radius:6px;display:block}
  .badge{font-size:12px;padding:3px 9px;border-radius:999px;font-weight:500}
  .ok{background:#0f3d24;color:#5fdc97}
  .partial{background:#3d2f0f;color:#e6b955}
  .pending{background:#23272f;color:#8a909b}
</style></head>
<body>
  <h1>無人載具任務 — QR 解碼後台</h1>
  <div class="bar">
    <span><span class="dot" id="dot"></span> <span id="status">connecting…</span></span>
    <span id="count"></span>
    <button onclick="resetAll()">清除結果</button>
  </div>
  <table>
    <thead><tr>
      <th>WP</th><th>狀態</th><th>crater</th><th>diameter</th><th>depth</th>
      <th>原始字串</th><th>影像</th><th>時間</th>
    </tr></thead>
    <tbody id="rows"></tbody>
  </table>
<script>
let N = __N__;
function esc(s){return (s==null?"":String(s)).replace(/[&<>]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;"}[c]));}
function render(list, n){
  N = n || N;
  const byWp = {}; (list||[]).forEach(r => byWp[r.waypoint] = r);
  let done = 0, html = "";
  for(let wp=1; wp<=N; wp++){
    const r = byWp[wp];
    let badge='<span class="badge pending">待測</span>', cr='—', di='—', de='—', raw='—', img='', ts='—';
    if(r){
      ts = esc(r.ts);
      raw = '<code>'+esc(r.text||'(無)')+'</code>';
      if(r.image_url) img = '<img loading="lazy" src="'+r.image_url+'?t='+encodeURIComponent(r.ts)+'">';
      if(r.valid){
        done++; badge='<span class="badge ok">已解碼</span>';
        const p=r.parsed||{}; cr=esc(p.crater); di=esc(p.diameter); de=esc(p.depth);
      } else {
        badge='<span class="badge partial">已拍攝 · 未解碼</span>';
      }
    }
    html += `<tr><td class="num">${wp}</td><td>${badge}</td>`
          + `<td class="num">${cr}</td><td class="num">${di}</td><td class="num">${de}</td>`
          + `<td>${raw}</td><td>${img}</td><td>${ts}</td></tr>`;
  }
  document.getElementById('rows').innerHTML = html;
  document.getElementById('count').textContent = `已完成 ${done} / ${N}`;
}
async function resetAll(){ if(confirm('確定清除所有結果?')) await fetch('/reset',{method:'POST'}); }
function connect(){
  const ws = new WebSocket((location.protocol==='https:'?'wss':'ws')+'://'+location.host+'/ws');
  ws.onopen = () => { document.getElementById('dot').classList.add('on');
                      document.getElementById('status').textContent='已連線 (即時更新)'; };
  ws.onmessage = e => { const d = JSON.parse(e.data); if(d.type==='snapshot') render(d.results, d.n_waypoints); };
  ws.onclose = () => { document.getElementById('dot').classList.remove('on');
                       document.getElementById('status').textContent='已斷線 · 重連中…';
                       setTimeout(connect, 1500); };
}
render([], N); connect();
</script>
</body></html>"""

@app.get("/", response_class=HTMLResponse)
def index():
    return PAGE.replace("__N__", str(N_WAYPOINTS))


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=int(os.getenv("PORT", "8000")))
