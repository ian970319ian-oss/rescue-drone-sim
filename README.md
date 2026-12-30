# 救災物資投放無人機：Gazebo 3D 模擬

用 Gazebo + PX4 SITL 模擬救災物資投放無人機。無人機飛到九宮格救災場景上方，用朝下的彩色與深度相機拍攝地面，並可用指令釋放機腹下的物資箱。

相機畫面提供給開發板做投放點判斷；飛控指令（起飛、移動、投放）由 PX4 與 Python 程式控制。

## 內容

### 無人機模型 `models/`

| 模型 | 說明 |
|---|---|
| `x500_rescue` | PX4 官方 x500 + 機身下方 15 cm 的朝下彩色相機與深度相機 |
| `x500_rescue_grip` | 同上，相機前移 15 cm 讓出機腹，並加上可釋放物資箱的掛勾 |
| `x500_rescue_chase` | 跟 `x500_rescue_grip` 一樣，另外在機身後方 6 m、上方 2.5 m 掛一台跟拍相機（`/chase/image`，640×360），錄第三人稱影片用 |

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
| `tainan_quake_yule.sdf` | **震後老城區災區**（臺南東區育樂街一帶 310 × 320 m，虛構地震情境）+ 物資箱 `payload_box`，模型在 `models/quake_district/`，說明見下方 |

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
| `record_cam.py` | 把任一台相機錄成 mp4：`down`（往下看的彩色相機）、`chase`（跟拍）、`observer`（九宮格觀察攝影機），可以同時錄好幾台 |
| `quake_drop_mission.py` | 災區多站任務：起飛 → 依序飛到投放點 → 垂直下降投放 → 補箱 → 下一站 → 返航，輸出每站落點誤差 |
| `map_tools.py` | 讀災區地圖資料（高度、語意、電線圖層），座標換算、查高度、產生指定飛行高度的障礙格網 |
| `map_search_example.py` | 範例：用地圖資料在固定高度做 A* 找路，輸出航點（世界座標與 PX4 NED）和路線圖 |

`check_camera.py`、`record_view.py` 的輸出位置寫在程式開頭的 `OUT`，使用前請改成自己的路徑。

## 九宮格場景

無人機從原點起飛到 8 m，相機約拍到 9 × 6.8 m，每格約 3 × 2.3 m。畫面上方為世界 +X，左方為 +Y。

|  | 左（Y +3） | 中（Y 0） | 右（Y −3） |
|---|---|---|---|
| **上（X +2.3）** | 瓦礫堆：不可投放 | 平坦空地：**投放目標** | 水池：不可投放 |
| **中（X 0）** | 斜坡：不可投放 | 起飛點 | 走動的人：不可投放 |
| **下（X −2.3）** | 倒塌的牆：不可投放 | 小碎石：不可投放 | 車：不可投放 |

每格都有標準答案，可用來驗證投放點判斷演算法。注意：只靠深度相機無法分辨水池（水面是平的）與小面積的人，需搭配彩色畫面辨識。

## 震後老城區災區 `tainan_quake_yule`

虛構的地震情境：臺南東區育樂街、前鋒路、民族路一段一帶，310 × 320 m。街道和部分建築輪廓來自 OpenStreetMap，其餘透天厝、損毀、人車都是程式產生。

| 項目 | 內容 |
|---|---|
| 原點 (0,0) | 指揮所／起降點 H（臺南一中校園空地），GPS 22.9940605, 120.2157978 |
| 建築 | 411 棟；完全倒塌 81、局部倒塌 61、傾斜 60、龜裂 39 |
| 道路 | 瓦礫和倒下的電線桿堵住巷子，約 37% 的路段車輛進不去 |
| 障礙物 | 電線桿 119 支（倒 37 支）＋架空電線、汽機車 285 台、樹 |
| 受困者 | 52 人、26 處（頂樓揮手、巷內群眾、瓦礫旁受困） |
| 投放點 | 19 處，半徑 3 m 內全是平地、離電線 3 m 以上 |
| 效能 | 外觀約 21.5 萬三角形，分 9 區塊、共用一張貼圖；碰撞 1 個 `collision.obj` |

規劃圖：`data/quake_plan.png`。

### 標準答案與任務資料 `data/`

| 檔案 | 內容 |
|---|---|
| `quake_ground_truth.json` | 每個受困者的位置與姿勢、投放點、每棟建築的損毀與高度、汽機車、電線桿、堵塞路段（座標跟 Gazebo 世界相同） |
| `quake_drop_zones.csv` | 19 個投放點的拜訪順序、PX4 的 north/east、經緯度、每段建議巡航高度、投放高度 |
| `quake_plan.png` | 規劃圖 |

座標換算（跟 `drop_mission.py` 一樣）：PX4 north = 世界 +Y，east = 世界 +X，down = −高度；原點都是 H。

### 地圖資料 `data/maps/`（給 NPU 搜尋演算法）

把災區 3D 模型「從正上方」掃描成格網，每格 0.5 m，共 620 × 640 格（310 × 320 m）。

| 檔案 | 格式 | 每一格的值 |
|---|---|---|
| `quake_height.png` | 16 位元灰階 | 從上往下看到的最高點，單位**公分**（建築、瓦礫、樹、汽機車、電線桿、電線都算） |
| `quake_semantic.png` | 調色盤 PNG | 那一格是什麼：地面、道路（車到得了／被堵住）、草地、建築（完好／傾斜／局部倒塌／完全倒塌）、瓦礫、汽車、電線桿、樹 |
| `quake_wires.png` | 16 位元灰階 | 有架空電線的格子 = 最低那條電線的高度（公分），0 = 沒有電線 |
| `quake_map.json` | JSON | 解析度、原點、座標換算公式、類別表 |
| `quake_map.yaml` + `quake_occupancy_2m.png` | ROS map_server | 高於 2 m 的格子算佔據，給 ROS 工具用 |

- 座標跟 Gazebo 世界相同：原點 = 起降點 H，+X 東、+Y 北。圖片第 0 列是北邊、第 0 欄是西邊。
- 格子 (col, row) 換世界座標：`x = -234 + (col + 0.5) × 0.5`，`y = -88 + (640 − row − 0.5) × 0.5`。
- 高度圖是 2.5D：只記每格最高點，屋簷、樹冠、斜掛樓板底下的空間不算可飛。
- 受困者和投放點**不在**地圖資料裡（那是要找的答案），在 `quake_ground_truth.json`。
- 語意圖含損毀和道路被堵的資訊，算是「災後完整資訊」；演算法要用到什麼程度由負責的人決定。

```bash
python3 scripts/map_tools.py                          # 印出地圖摘要、各飛行高度的障礙比例
python3 scripts/map_search_example.py -200 200 20     # 範例：在 20 m 高度從 H 找路到 (-200, 200)
```

### 在災區飛（終端機 1）

```bash
cd ~/PX4-Autopilot
HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_rescue_grip PX4_GZ_WORLD=tainan_quake_yule PX4_GZ_SIM_RENDER_ENGINE=ogre ./build/px4_sitl_default/bin/px4
```

要把彩色相機畫面送到開發板，啟動前加 `PX4_VIDEO_HOST_IP=<開發板 IP>`。

### 多站投放任務（終端機 2）

```bash
python3 scripts/quake_drop_mission.py              # 全部 19 站（模擬時間約 10～15 分鐘）
python3 scripts/quake_drop_mission.py D14 D5       # 只飛指定的站
python3 scripts/quake_drop_mission.py --max 3      # 只飛前 3 站
```

- 巡航高度用 `quake_drop_zones.csv` 每段的 `cruise_alt_m`（沿途最高物 + 12 m，最低 30 m）；只飛部分站點時一律用 40 m。
- 到投放點正上方才**垂直**下降到 12 m 投放，再垂直爬升，避免斜切過電線。**電線沒有碰撞，模擬裡撞到也不會掉**，飛控要自己避開。
- 掛勾只抓得到一個 `payload_box`：每站投完後程式會把箱子搬回機腹再重新掛上，模擬「機上還有下一箱」。有 `python3-gz-transport15` 時搬箱和掛上幾乎同時送出，最穩。
- 每站的落點和誤差存在執行資料夾的 `quake_drop_results.csv`。

### 錄影：往下看的相機、第三人稱跟拍（終端機 3）

不用開 Gazebo 視窗，影片存到 Windows「下載\camera_test\」。

1. 要錄跟拍畫面，終端機 1 啟動 PX4 時把模型換成 `gz_x500_rescue_chase`（只錄往下看的相機就不用換）：

   ```bash
   HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_rescue_chase PX4_GZ_WORLD=tainan_quake_yule PX4_GZ_SIM_RENDER_ENGINE=ogre ./build/px4_sitl_default/bin/px4
   ```

2. 終端機 3 開始錄影（PX4 出現 `pxh>` 之後）：

   ```bash
   python3 scripts/record_cam.py down chase     # 兩台一起錄；只要一台就寫 down 或 chase
   ```

3. 終端機 2 跑任務，例如 `python3 scripts/quake_drop_mission.py --max 3`。
4. 任務結束後在終端機 3 按 **Ctrl + C**，影片才會存檔。

- 任務程式預設讓機頭朝飛行方向，跟拍相機會一直在無人機後面；加 `--fixed-yaw` 則機頭固定朝東。
- 跟拍相機是硬接在機身上，無人機前傾加速時畫面也會傾斜。
- 多一台相機會比較吃效能，平常測試用 `x500_rescue_grip` 就好。終端機 1 一直出現 `Accel #0 fail: TIMEOUT` 代表 Gazebo 跟不上：先只錄一台（`record_cam.py chase`），或把跟拍相機的 `<update_rate>` 從 15 改成 10。

### 重新產生災區 `tools/quake_gen/`

產生災區用的程式（OSM 街區 → 損毀規劃 → 貼圖 → 3D 網格 → 投放點修正 → 任務資料表）。程式裡的路徑是寫死的，使用前要改成自己的資料夾；需要 numpy、shapely、scipy、pillow、opencv-python、mapbox_earcut、cairocffi、moderngl。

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
