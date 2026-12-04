#!/usr/bin/env python3
"""
第 3 課：產生救災場景 rescue_lesson3.sdf

設計：無人機在原點起飛到 8 m，朝下相機（60 度）剛好看到約 9 m x 6.8 m，
depth_listener.py 的九宮格每一格（約 3.0 m x 2.3 m）放一種情況，可以「對答案」。

畫面方向：上 = 世界 +X，左 = 世界 +Y
"""
import math
import random
import sys

CX = 2.27   # 格子中心的 X 間距（畫面上下）
CY = 3.02   # 格子中心的 Y 間距（畫面左右）

parts = []
w = parts.append


def mat(r, g, b):
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular></material>")


def box(name, x, y, z, sx, sy, sz, rgb, roll=0, pitch=0, yaw=0, collide=True):
    geo = f"<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>"
    col = f'<collision name="c">{geo}</collision>' if collide else ""
    w(f'    <model name="{name}"><static>true</static>'
      f"<pose>{x:.2f} {y:.2f} {z:.2f} {roll:.3f} {pitch:.3f} {yaw:.3f}</pose>"
      f'<link name="link">{col}<visual name="v">{geo}{mat(*rgb)}</visual></link></model>')


def cylinder(name, x, y, z, r, L, rgb, roll=0, pitch=0, yaw=0):
    geo = f"<geometry><cylinder><radius>{r:.2f}</radius><length>{L:.2f}</length></cylinder></geometry>"
    w(f'    <model name="{name}"><static>true</static>'
      f"<pose>{x:.2f} {y:.2f} {z:.2f} {roll:.3f} {pitch:.3f} {yaw:.3f}</pose>"
      f'<link name="link"><collision name="c">{geo}</collision><visual name="v">{geo}{mat(*rgb)}</visual></link></model>')


CONCRETE = [(0.62, 0.6, 0.56), (0.55, 0.53, 0.5), (0.7, 0.68, 0.64), (0.5, 0.45, 0.4)]
BRICK = [(0.6, 0.33, 0.26), (0.55, 0.3, 0.24)]


def rubble_pile(prefix, cx, cy, half_x, half_y, n, hmin, hmax, seed):
    rng = random.Random(seed)
    for i in range(n):
        sx, sy = rng.uniform(0.25, 0.8), rng.uniform(0.2, 0.6)
        sz = rng.uniform(hmin, hmax)
        x = cx + rng.uniform(-half_x, half_x)
        y = cy + rng.uniform(-half_y, half_y)
        rgb = rng.choice(CONCRETE + BRICK)
        box(f"{prefix}_{i}", x, y, sz / 2, sx, sy, sz, rgb,
            roll=rng.uniform(-0.25, 0.25), pitch=rng.uniform(-0.25, 0.25), yaw=rng.uniform(0, math.pi))


def actor_walker(name, waypoints):
    """會走動的人：waypoints = [(時間秒, x, y, 朝向)]，一直循環"""
    wps = "".join(f"<waypoint><time>{t:.2f}</time><pose>{x:.2f} {y:.2f} 1.0 0 0 {yaw:.3f}</pose></waypoint>"
                  for t, x, y, yaw in waypoints)
    url = "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae"
    w(f'    <actor name="{name}">'
      f"<skin><filename>{url}</filename><scale>1.0</scale></skin>"
      f'<animation name="walk"><filename>{url}</filename><interpolate_x>true</interpolate_x></animation>'
      f'<script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>'
      f'<trajectory id="0" type="walk" tension="0.6">{wps}</trajectory></script></actor>')


def build():
    # ---------- 九宮格 ----------
    w("    <!-- ===== 九宮格（從 8 m 高往下看；上 = +X、左 = +Y） ===== -->")

    w("    <!-- 左上：瓦礫堆（不平、不可投放） -->")
    rubble_pile("rubble", +CX, +CY, 0.9, 1.0, 14, 0.15, 0.6, seed=1)

    w("    <!-- 中上：平坦空地（平、可以投放 ← 正確答案） -->")

    w("    <!-- 右上：水池（深度看起來平、但不可投放；水面跟地面一樣高） -->")
    box("pool_water", +CX, -CY, 0.01, 1.9, 2.4, 0.02, (0.12, 0.33, 0.52), collide=False)

    w("    <!-- 左中：斜坡（不平、不可投放） -->")
    box("slope", 0, +CY, 0.32, 1.8, 2.4, 0.06, (0.55, 0.42, 0.28), roll=0.28)

    w("    <!-- 正中：起飛點（平；畫面裡是無人機正下方） -->")

    w("    <!-- 右中：走動的人（有移動物體，不可投放）。actor 沒有碰撞，只看得到 -->")
    actor_walker("walker_1", [
        (0.0, +0.55, -CY, math.pi), (1.6, -0.75, -CY, math.pi),
        (2.1, -0.75, -CY, 0.0), (3.7, +0.55, -CY, 0.0), (4.2, +0.55, -CY, math.pi)])

    w("    <!-- 左下：倒塌的牆（不平、不可投放） -->")
    box("wall_leaning", -CX + 0.4, +CY, 0.75, 0.25, 2.2, 1.6, (0.66, 0.64, 0.6), roll=0.0, pitch=0.55)
    box("wall_fallen", -CX - 0.45, +CY - 0.2, 0.12, 1.2, 1.8, 0.24, (0.6, 0.58, 0.54), yaw=0.2)

    w("    <!-- 正下：散落的小碎石（高度只有 10~20 cm，考驗平坦門檻） -->")
    rubble_pile("debris", -CX, 0, 0.9, 1.1, 12, 0.08, 0.2, seed=2)

    w("    <!-- 右下：停放的車（凸起物、不可投放） -->")
    box("car_body", -CX, -CY, 0.45, 2.0, 1.3, 0.6, (0.7, 0.15, 0.12))
    box("car_cabin", -CX - 0.15, -CY, 0.95, 1.1, 1.15, 0.45, (0.25, 0.28, 0.32))

    # ---------- 九宮格外：讓場景更像災區（8 m 高看不到，飛高或移動才看得到） ----------
    w("    <!-- ===== 九宮格外的災區背景 ===== -->")
    w("    <!-- 倒塌的建築：一堆斜靠的樓板 -->")
    box("collapse_slab_1", 9.0, 6.0, 1.2, 6.0, 4.0, 0.3, (0.62, 0.6, 0.56), roll=0.0, pitch=0.35, yaw=0.3)
    box("collapse_slab_2", 9.5, 6.5, 0.6, 5.0, 3.5, 0.3, (0.55, 0.53, 0.5), roll=0.2, pitch=-0.15, yaw=0.5)
    box("collapse_wall", 11.5, 4.0, 1.5, 0.3, 5.0, 3.0, (0.6, 0.33, 0.26), yaw=0.3)
    rubble_pile("collapse_rubble", 8.5, 3.5, 2.0, 1.5, 16, 0.2, 0.8, seed=3)
    w("    <!-- 另一個走動的人：在建築旁邊來回走 -->")
    actor_walker("walker_2", [
        (0.0, 7.0, -6.0, 0.0), (5.0, 12.0, -6.0, 0.0),
        (5.6, 12.0, -6.0, math.pi), (10.6, 7.0, -6.0, math.pi), (11.2, 7.0, -6.0, 0.0)])
    w("    <!-- 倒下的電線桿、路障 -->")
    cylinder("fallen_pole", -8.0, 5.0, 0.15, 0.15, 7.0, (0.45, 0.42, 0.38), pitch=math.pi / 2, yaw=0.6)
    for i in range(5):
        box(f"barrier_{i}", -6.0 + i * 1.3, -7.0, 0.45, 1.1, 0.35, 0.9, (0.9, 0.55, 0.1))
    w("    <!-- 另一塊平坦空地（-9, -5）附近：備用投放點 -->")


def world(name):
    head = f"""<?xml version="1.0" ?>
<!--
  {name}：第 3 課 救災場景

  無人機從原點起飛到 8 m（param set MIS_TAKEOFF_ALT 8），朝下相機剛好看到九宮格：

            左（+Y）        中            右（-Y）
    上(+X)  瓦礫堆          平坦空地 ✔     水池（深度看起來平！）
    中      斜坡            起飛點        走動的人
    下(-X)  倒塌的牆        小碎石        停放的車

  正確答案：只有「中上」適合投放（正中是無人機正下方，也平）。
  水池在深度上是「平」，要靠彩色畫面才分得出來；走動的人要靠連續幾張畫面比對。

  PX4 世界檔規則：不放無人機、不寫 plugin、world name 跟檔名一樣
  人物模型：Gazebo Fuel（Mingfei/models/actor），第一次開會下載
-->
<sdf version="1.9">
  <world name="{name}">
    <physics name="4ms" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>-2.8e-06 3.6e-05 -2.6e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.66 0.79 0.94 1</background>
      <grid>false</grid>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 50 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <diffuse>1 0.97 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>
    <!-- GPS 原點：成大成功校區 -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>22.999109</latitude_deg>
      <longitude_deg>120.219838</longitude_deg>
      <elevation>15</elevation>
    </spherical_coordinates>

    <!-- 地面：乾掉的草地 / 泥土色 -->
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.42 0.48 0.3 1</ambient><diffuse>0.42 0.48 0.3 1</diffuse></material></visual>
      </link>
    </model>
"""
    return head + "\n".join(parts) + "\n  </world>\n</sdf>\n"


if __name__ == "__main__":
    build()
    out = sys.argv[1] if len(sys.argv) > 1 else "rescue_lesson3.sdf"
    open(out, "w", encoding="utf-8").write(world("rescue_lesson3"))
    print("wrote", out)
