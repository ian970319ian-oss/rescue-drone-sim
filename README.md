# 救災物資投放無人機：Gazebo 3D 模擬

用 Gazebo + PX4 SITL 模擬救災物資投放無人機。無人機飛到九宮格救災場景上方，用朝下的彩色與深度相機拍攝地面，並可用指令釋放機腹下的物資箱。

相機畫面提供給開發板做投放點判斷；飛控指令（起飛、移動、投放）由 PX4 與 Python 程式控制。

## 內容

### 無人機模型 `models/`

| 模型 | 說明 |
|---|---|
| `x500_rescue` | PX4 官方 x500 + 機身下方 15 cm 的朝下彩色相機與深度相機 |
| `x500_rescue_grip` | 同上，相機前移 15 cm 讓出機腹，並加上可釋放物資箱的掛勾 |

相機規格（兩個模型相同）：

| 相機 | 解析度 | 頻率 | 視角 | 輸出 |
|---|---|---|---|---|
| 彩色 `rgb_camera` | 640×480 | 15 Hz | 60 度 | Gazebo 預設 topic，由 PX4 GStreamer 插件轉成 H.264 串流 |
| 深度 `depth_camera` | 320×240 | 10 Hz | 60 度 | `/depth_camera`（每個像素為距離，單位 m，量測範圍 0.2～30 m） |

掛勾（`x500_rescue_grip`）使用 Gazebo 的 DetachableJoint，寫在模型檔內：

| Topic | 型別 | 作用 |
|---|---|---|
| `/payload/release` | `gz.msgs.Empty` | 釋放物資箱 |
| `/payload/grab` | `gz.msgs.Empty` | 重新掛上（以當下相對位置焊接） |
| `/payload/state` | `gz.msgs.StringMsg` | 狀態改變時送出 `attached`／`detached` |

### 場景 `worlds/`

| 世界 | 說明 |
|---|---|
| `rescue_lesson3.sdf` | 九宮格救災場景 |
| `rescue_lesson4.sdf` | 九宮格場景 + 物資箱 `payload_box`（10 cm、0.3 kg）+ 固定觀察攝影機 `observer_cam` |

### 程式 `scripts/`

| 檔案 | 用途 |
|---|---|
| `gen_scene.py` | 產生九宮格場景 |
| `drop_mission.py` | 自動任務：起飛 8 m → 飛到指定格子 → 投放 → 返航降落 → 回報箱子落點 |
| `payload.sh` | 手動送出 `release`／`grab`，或查看 `state` |
| `save_camera.py` | 不開 Gazebo 視窗，存下彩色與深度畫面 |
| `grab_stream.sh` | 接收 GStreamer 彩色串流（UDP 5600）並存圖 |
| `depth_listener.py` | 從 ROS 2 接收深度畫面，以九宮格判斷平坦程度 |
| `check_camera.py` | 懸停時檢查相機是否被物資箱或腳架遮擋 |
| `record_view.py` | 把觀察攝影機畫面錄成 mp4 |

`check_camera.py`、`record_view.py` 的輸出位置寫在程式開頭的 `OUT`，使用前請改成自己的路徑。

## 九宮格場景

無人機從原點起飛到 8 m，相機約拍到 9 × 6.8 m，每格約 3 × 2.3 m。畫面上方為世界 +X，左方為 +Y。

|  | 左（Y +3） | 中（Y 0） | 右（Y −3） |
|---|---|---|---|
| **上（X +2.3）** | 瓦礫堆：不可投放 | 平坦空地：**投放目標** | 水池：不可投放 |
| **中（X 0）** | 斜坡：不可投放 | 起飛點 | 走動的人：不可投放 |
| **下（X −2.3）** | 倒塌的牆：不可投放 | 小碎石：不可投放 | 車：不可投放 |

每格都有標準答案，可用來驗證投放點判斷演算法。注意：只靠深度相機無法分辨水池（水面是平的）與小面積的人，需搭配彩色畫面辨識。

## 環境

| 項目 | 版本 |
|---|---|
| 作業系統 | Ubuntu 26.04（WSL2） |
| Gazebo | Jetty（gz sim 10） |
| PX4 | PX4-Autopilot main，需編譯出 GStreamer 插件 |
| ROS 2 | Lyrical，`ros-lyrical-ros-base`、`ros-lyrical-ros-gz`、`rmw_zenoh_cpp` |
| Python 套件 | `python3-gz-transport15`、`python3-gz-msgs12`、`mavsdk-grpc` |
| 其他 | GStreamer（good／bad／ugly／libav）、ffmpeg |

## 安裝

```bash
git clone <這個 repo 的網址>
cd rescue-drone-sim
bash install.sh
```

`install.sh` 會把模型與場景複製到 `~/PX4-Autopilot/Tools/simulation/gz/` 的 `models/`、`worlds/`。PX4 不在預設位置時，用 `PX4_DIR=<路徑> bash install.sh`。

## 使用

### 每次開機後先做一次

```bash
sudo ip link set lo multicast on
pkill -9 -f "gz[ -]sim"
```

### 啟動模擬（終端機 1）

```bash
cd ~/PX4-Autopilot
HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_rescue_grip PX4_GZ_WORLD=rescue_lesson4 PX4_GZ_SIM_RENDER_ENGINE=ogre ./build/px4_sitl_default/bin/px4
```

- 換無人機改 `PX4_SIM_MODEL`，換場景改 `PX4_GZ_WORLD`。
- `HEADLESS=1` 不開 Gazebo 視窗（WSL 上視窗會卡）；要看畫面請用 `record_view.py` 錄影。
- 等 `pxh>` 出現且 Preflight Fail 不再跳出（約 20～30 秒）。第一次使用先在 `pxh>` 執行 `param set NAV_DLL_ACT 0`。

### 自動投放（終端機 2）

```bash
python3 scripts/drop_mission.py
```

目標格子在程式開頭的 `TARGET_N`、`TARGET_E` 設定（PX4 的 north = 世界 +Y，east = 世界 +X）。

### 手動起飛、降落（`pxh>`）

```
param set MIS_TAKEOFF_ALT 8
commander takeoff
commander land
```

### 取得相機畫面

彩色（GStreamer，H.264 → UDP 127.0.0.1:5600；傳到其他機器時，啟動 PX4 前設定 `PX4_VIDEO_HOST_IP=<對方 IP>`）：

```bash
bash scripts/grab_stream.sh
```

深度（ROS 2，需先在另一個終端機啟動 `ros2 run rmw_zenoh_cpp rmw_zenohd`）：

```bash
ros2 run ros_gz_bridge parameter_bridge /depth_camera@sensor_msgs/msg/Image[gz.msgs.Image
python3 scripts/depth_listener.py
```

### 手動控制掛勾

```bash
bash scripts/payload.sh release
bash scripts/payload.sh grab
bash scripts/payload.sh state
```

### 錄影

```bash
python3 scripts/record_view.py
```

任務結束後按 Ctrl + C 存檔。

### 關閉順序

1. 其他終端機按 Ctrl + C
2. `pxh>`：`commander land`，等降落、馬達停止
3. `pxh>`：`shutdown`
4. `pkill -9 -f "gz[ -]sim"`

飛行中不要對 PX4 的終端機按 Ctrl + C。

## 注意事項

- **世界檔不能寫 `<plugin>`。** 只要世界檔有任何插件，Gazebo 就會忽略 PX4 的 `server.config`，物理與感測器系統會全部消失。世界插件（例如風）要加在 `server.config`。模型檔內的插件不受影響。
- **世界檔不放無人機**，由 PX4 啟動時生成；`<world name>` 必須與檔名相同。
- **投放後要重開 PX4** 才能讓物資箱回到機上。
- **彩色相機不要自訂 `<topic>`**，PX4 的 GStreamer 插件只認預設 topic。
- **ROS 2 在 WSL 上請用 Zenoh**，預設的 Fast DDS 不穩定。
