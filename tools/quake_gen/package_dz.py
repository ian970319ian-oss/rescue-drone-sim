"""Package the disaster district as a Gazebo model + world for PX4 (same layout as ncku_real_v3)."""
import json, math, os, shutil, subprocess
PL = json.load(open('/home/claude/work/plan.json'))
LAT0, LON0, R = 22.9991090, 120.2198380, 6378137
LX, LY = PL['launch']['x'], PL['launch']['y']
lat = LAT0 + math.degrees(LY / R)
lon = LON0 + math.degrees(LX / (R*math.cos(math.radians(LAT0))))
WORLD, MODEL = 'tainan_quake_yule', 'quake_district'
ROOT = '/home/claude/work/pkg/quake_yule'
shutil.rmtree(ROOT, ignore_errors=True)
os.makedirs(f'{ROOT}/worlds'); os.makedirs(f'{ROOT}/models/{MODEL}/meshes/textures')
src = '/home/claude/work/dz'
for f in os.listdir(f'{src}/meshes'):
    if f.endswith(('.dae', '.obj')): shutil.copy(f'{src}/meshes/{f}', f'{ROOT}/models/{MODEL}/meshes/')
for f in os.listdir(f'{src}/textures'): shutil.copy(f'{src}/textures/{f}', f'{ROOT}/models/{MODEL}/meshes/textures/')
shutil.copy(f'{src}/ground_truth.json', f'{ROOT}/ground_truth.json')

zones = [f'zone_{i}_{j}' for i in range(3) for j in range(3)]
vis = '\n'.join(f'      <visual name="{z}"><geometry><mesh><uri>model://{MODEL}/meshes/{z}.dae</uri></mesh></geometry><cast_shadows>false</cast_shadows></visual>' for z in zones)
open(f'{ROOT}/models/{MODEL}/model.sdf', 'w').write(f'''<?xml version="1.0" ?>
<!--
  震後老城區災區（臺南東區 育樂街／前鋒路／民族路一段一帶，310 × 320 m）
  原點 (0,0) = 指揮所／無人機起降點（臺南一中校園空地）
  外觀：地面 1 個 + 9 個區塊 DAE，全部共用一張貼圖圖集（每區塊只有 1～2 個材質，繪圖批次少）
  碰撞：合併成一個 collision.obj（建築外殼、瓦礫堆、汽車、電線桿）；電線、人、機車沒有碰撞
  街道與建築輪廓：© OpenStreetMap contributors（ODbL）；其餘建築、損毀、人車都是程式產生（虛構情境）
-->
<sdf version="1.9">
  <model name="{MODEL}">
    <static>true</static>
    <link name="link">
      <visual name="ground"><geometry><mesh><uri>model://{MODEL}/meshes/ground.dae</uri></mesh></geometry><cast_shadows>false</cast_shadows></visual>
{vis}
      <collision name="collision"><geometry><mesh><uri>model://{MODEL}/meshes/collision.obj</uri></mesh></geometry></collision>
    </link>
  </model>
</sdf>
''')
open(f'{ROOT}/models/{MODEL}/model.config', 'w').write(f'''<?xml version="1.0"?>
<model>
  <name>{MODEL}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>震後老城區災區（虛構情境）。街道與建築輪廓 © OpenStreetMap contributors（ODbL）。</description>
</model>
''')
open(f'{ROOT}/worlds/{WORLD}.sdf', 'w').write(f'''<?xml version="1.0" ?>
<!--
  {WORLD}：震後老城區災區（虛構的地震情境）
  需要模型資料夾 {MODEL}（放在 PX4-Autopilot/Tools/simulation/gz/models/）
  給 PX4 用：PX4_GZ_WORLD={WORLD}；無人機出生在 (0,0) = 指揮所／起降點
  要測投放請用 PX4_SIM_MODEL=gz_x500_rescue_grip（世界裡已經放好 payload_box）
  這個檔案刻意不寫 plugin、不放無人機，PX4 會自己加。
  標準答案（受困者、投放點、堵塞路段）在 ground_truth.json，座標與這個世界相同
-->
<sdf version="1.9">
  <world name="{WORLD}">
    <physics name="4ms" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>-2.8e-06 3.6e-05 -2.6e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <ambient>0.62 0.62 0.62 1</ambient>
      <background>0.70 0.74 0.78 1</background>
      <grid>false</grid>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 300 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <diffuse>1.0 0.97 0.9 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.45 0.35 -0.82</direction>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat:.7f}</latitude_deg>
      <longitude_deg>{lon:.7f}</longitude_deg>
      <elevation>12</elevation>
    </spherical_coordinates>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry></collision>
        <visual name="v"><pose>0 0 -0.5 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <material><ambient>0.50 0.50 0.48 1</ambient><diffuse>0.50 0.50 0.48 1</diffuse></material></visual>
      </link>
    </model>

    <include>
      <uri>model://{MODEL}</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <!-- 物資箱：x500_rescue_grip 的掛勾（DetachableJoint）會找名叫 payload_box、連桿叫 box_link 的模型。
         放在起降點地上、無人機正下方；無人機生成時掛勾會把它焊在 base_link 上。
         規格跟 rescue_lesson4 一樣：10 cm、0.3 kg。多站投放時由 quake_drop_mission.py 把箱子搬回機腹再重新掛上。 -->
    <model name="payload_box">
      <pose>0.0 0 0.05 0 0 0</pose>
      <link name="box_link">
        <inertial>
          <mass>0.3</mass>
          <inertia><ixx>0.000500</ixx><iyy>0.000500</iyy><izz>0.000500</izz>
                   <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="collision">
          <geometry><box><size>0.1 0.1 0.1</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>0.1 0.1 0.1</size></box></geometry>
          <material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
''')
open(f'{ROOT}/install.sh', 'w').write(f'''#!/usr/bin/env bash
# 安裝震後老城區災區到 PX4（重跑會覆蓋舊版）
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
PX4="${{PX4_DIR:-$HOME/PX4-Autopilot}}"
GZ="$PX4/Tools/simulation/gz"
if [ ! -d "$GZ/models" ]; then
  echo "找不到 $GZ/models，請確認 PX4-Autopilot 在家目錄裡（或設定 PX4_DIR）"; exit 1
fi
rm -rf "$GZ/models/{MODEL}"
cp -r "$HERE/models/{MODEL}" "$GZ/models/"
cp "$HERE/worlds/{WORLD}.sdf" "$GZ/worlds/"
echo "安裝完成！"
echo
echo "用 PX4 飛（建議先不開畫面）："
echo "  cd ~/PX4-Autopilot"
echo "  HEADLESS=1 PX4_GZ_WORLD={WORLD} PX4_GZ_SIM_RENDER_ENGINE=ogre make px4_sitl gz_x500"
echo
echo "只看地圖："
echo "  GZ_SIM_RESOURCE_PATH=$GZ/models gz sim --render-engine ogre $GZ/worlds/{WORLD}.sdf"
''')
os.chmod(f'{ROOT}/install.sh', 0o755)
shutil.copy('/home/claude/work/scripts/quake_README.md', f'{ROOT}/README.md'); shutil.copy('/home/claude/work/out/disaster_plan_v1.png', f'{ROOT}/plan.png')
os.makedirs(f'{ROOT}/scripts')
for f in ['osmload.py','district.py','plan.py','planmap.py','atlas.py','meshlib.py','build3d.py','package_dz.py','scene.py','dzview.py','fly.py','fly_dz.py','scipy_free.py']: shutil.copy(f'/home/claude/work/scripts/{f}', f'{ROOT}/scripts/')
subprocess.run(['tar', 'czf', '/home/claude/work/out/quake_yule_v3.tar.gz', '-C', '/home/claude/work/pkg', 'quake_yule'], check=True)
print('lat/lon', lat, lon, 'size', os.path.getsize('/home/claude/work/out/quake_yule_v3.tar.gz')/1e6, 'MB')
