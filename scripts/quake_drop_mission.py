#!/usr/bin/env python3
"""震後老城區災區：多站物資投放任務
起飛 → 依 data/quake_drop_zones.csv 的順序飛到每個投放點 → 垂直下降到投放高度 → 投放 →
記錄箱子落點 → 把箱子補回機腹（模擬「機上還有下一箱」）→ 下一站 → 返航降落

用法（先在終端機 1 用 gz_x500_rescue_grip + tainan_quake_yule 啟動 PX4，見 README）：
    python3 scripts/quake_drop_mission.py              # 全部 19 站
    python3 scripts/quake_drop_mission.py D14 D5 D3    # 只飛指定的站（依輸入順序）
    python3 scripts/quake_drop_mission.py --max 3      # 只飛前 3 站
    python3 scripts/quake_drop_mission.py --no-reload  # 只投第一箱，之後各站只下降不投
    python3 scripts/quake_drop_mission.py --fixed-yaw  # 機頭一直朝東（預設是朝飛行方向，跟拍比較好看）

座標：Gazebo 世界 +X = 東 = PX4 east；+Y = 北 = PX4 north；原點 = 起降點 H。
高度：巡航高度用表格裡每一段算好的 cruise_alt_m（沿途最高物 + 12 m，最低 30 m），
      到投放點正上方才垂直下降，避免斜切過電線（電線沒有碰撞，撞到模擬裡也不會掉）。
結果：每站的落點誤差存成 quake_drop_results.csv（執行時所在的資料夾）。
"""
import asyncio, csv, math, re, subprocess, sys, time
from pathlib import Path
try:                                   # MAVSDK v4 之後舊寫法改名為 mavsdk_grpc
    from mavsdk_grpc import System
    from mavsdk_grpc.offboard import OffboardError, PositionNedYaw
except ImportError:                    # 舊版 mavsdk（<4）
    from mavsdk import System
    from mavsdk.offboard import OffboardError, PositionNedYaw

WORLD     = "tainan_quake_yule"
CSV_PATH  = Path(__file__).resolve().parent.parent / "data" / "quake_drop_zones.csv"
DROP_ALT  = 12.0        # m，投放高度（表格裡的 drop_alt_m 也是 12）
YAW       = 90.0        # 度，--fixed-yaw 時機頭一直朝東（跟 drop_mission.py 一樣）；預設朝飛行方向
XY_SPEED  = 8.0         # m/s，水平最大速度（PX4 參數 MPC_XY_VEL_MAX）
SAFE_ALT  = 40.0        # m，只飛部分站點時每段都用這個高度（表格的高度是照完整順序算的）
TOL       = 0.4         # m，到點判定

# ---------------------------------------------------------------- Gazebo 端（箱子）
# 優先用 Python 綁定：搬箱子和重新掛上幾乎同時送出，箱子來不及掉。沒有的話退回 gz 指令。
GZ = None
for tv, mv in (("", ""), ("15", "12"), ("14", "11"), ("13", "10")):   # "" = gz.transport（你電腦上 Jetty 的寫法）
    try:
        tr = __import__(f"gz.transport{tv}", fromlist=["Node"])
        Pose = __import__(f"gz.msgs{mv}.pose_pb2", fromlist=["Pose"]).Pose
        Boolean = __import__(f"gz.msgs{mv}.boolean_pb2", fromlist=["Boolean"]).Boolean
        Empty = __import__(f"gz.msgs{mv}.empty_pb2", fromlist=["Empty"]).Empty
        GZ = dict(node=tr.Node(), Pose=Pose, Boolean=Boolean, Empty=Empty)
        break
    except Exception:
        continue
if GZ:
    GZ["pub_release"] = GZ["node"].advertise("/payload/release", GZ["Empty"])
    GZ["pub_grab"] = GZ["node"].advertise("/payload/grab", GZ["Empty"])

def model_pose(name):
    """回傳模型在世界座標的 (x, y, z)，查不到回傳 None"""
    try:
        out = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True, timeout=15).stdout
    except Exception:
        return None
    i = out.find("Pose")
    m = re.search(r"\[\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s*\]", out[i:] if i >= 0 else out)
    return tuple(float(v) for v in m.groups()) if m else None

def drone_model_name():
    try:
        out = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=15).stdout
    except Exception:
        return None
    names = re.findall(r"-\s+(\S+)", out)
    cand = [n for n in names if n.startswith(("x500_rescue_grip", "x500_rescue_chase"))]   # 兩台都有物資箱掛勾
    return cand[0] if cand else None

def release():
    print("    >>> release")
    if GZ:
        GZ["pub_release"].publish(GZ["Empty"]())
    else:
        subprocess.run(["gz", "topic", "-t", "/payload/release", "-m", "gz.msgs.Empty", "-p", "unused: true"], check=False)

def reload_box(drone_name, offset):
    """把箱子搬到機腹下方並重新掛上；成功回傳 True"""
    for attempt in range(3):
        d = model_pose(drone_name)
        if d is None:
            return False
        tgt = [d[0] + offset[0], d[1] + offset[1], d[2] + offset[2]]
        if GZ:
            req = GZ["Pose"](); req.name = "payload_box"
            req.position.x, req.position.y, req.position.z = tgt
            req.orientation.w = 1.0
            ok, _ = GZ["node"].request(f"/world/{WORLD}/set_pose", req, GZ["Pose"], GZ["Boolean"], 1000)
            GZ["pub_grab"].publish(GZ["Empty"]())
        else:
            req = f'name: "payload_box", position: {{x: {tgt[0]}, y: {tgt[1]}, z: {tgt[2]}}}, orientation: {{w: 1}}'
            subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                            "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", req], capture_output=True)
            subprocess.run(["gz", "topic", "-t", "/payload/grab", "-m", "gz.msgs.Empty", "-p", "unused: true"], check=False)
        time.sleep(1.0)
        b, d = model_pose("payload_box"), model_pose(drone_name)
        if b and d:
            err = math.dist([b[i] - d[i] for i in range(3)], offset)
            if err < 0.15:
                print(f"    箱子已補回機腹（誤差 {err*100:.0f} cm）")
                return True
            print(f"    箱子掛的位置差了 {err:.2f} m，重試")
            release(); time.sleep(0.5)
    print("    補箱失敗：之後只下降不投放（裝 python3-gz-transport 會比較穩）")
    return False

def wait_box_landed(timeout=8.0):
    """等箱子停在地上，回傳落點"""
    t0, last = time.time(), None
    while time.time() - t0 < timeout:
        p = model_pose("payload_box")
        if p and last and math.dist(p, last) < 0.02 and p[2] < 6:
            return p
        last = p
        time.sleep(0.5)
    return last

# ---------------------------------------------------------------- 飛行
CUR_YAW = YAW
async def go_to(drone, n, e, alt, timeout=90, yaw=None):
    global CUR_YAW
    if yaw is not None: CUR_YAW = yaw
    await drone.offboard.set_position_ned(PositionNedYaw(n, e, -alt, CUR_YAW))
    t0 = time.time()
    async for pv in drone.telemetry.position_velocity_ned():
        p, v = pv.position, pv.velocity
        dist = math.dist((p.north_m, p.east_m, -p.down_m), (n, e, alt))
        speed = math.hypot(v.north_m_s, v.east_m_s, v.down_m_s)
        if dist < TOL and speed < 0.2:
            return True
        if time.time() - t0 > timeout:
            print(f"    !! {timeout} 秒內沒到 N={n:.1f} E={e:.1f} 高度 {alt:.1f}（目前差 {dist:.1f} m）")
            return False

def load_plan(args):
    rows = list(csv.DictReader(open(CSV_PATH, encoding="utf-8")))
    stations = [r for r in rows if r["drop_zone"] != "H"]
    home = [r for r in rows if r["drop_zone"] == "H"][0]
    full = True
    picks = [a for a in args if re.fullmatch(r"D\d+", a)]
    if picks:
        by = {r["drop_zone"]: r for r in stations}
        bad = [p for p in picks if p not in by]
        if bad: sys.exit(f"表格裡沒有：{' '.join(bad)}（可用 D1～D{len(stations)}）")
        stations = [by[p] for p in picks]; full = False
    if "--max" in args:
        stations = stations[:int(args[args.index("--max") + 1])]; full = full and len(stations) == len(rows) - 1
    legs = []
    for r in stations:
        legs.append(dict(name=r["drop_zone"], n=float(r["north_m"]), e=float(r["east_m"]),
                         cruise=float(r["cruise_alt_m"]) if full else SAFE_ALT, serves=r["serves_people"]))
    # 回家那段：完整任務用表格的值，否則用安全高度
    home_cruise = float(home["cruise_alt_m"]) if full else SAFE_ALT
    if full is False and legs:
        print(f"只飛部分站點：每段都用 {SAFE_ALT:.0f} m 的安全高度")
    return legs, home_cruise

async def main():
    args = sys.argv[1:]
    legs, home_cruise = load_plan(args)
    reload_on = "--no-reload" not in args
    face_travel = "--fixed-yaw" not in args
    heading = lambda n0, e0, n1, e1: (math.degrees(math.atan2(e1 - e0, n1 - n0)) % 360) if face_travel and math.hypot(n1 - n0, e1 - e0) > 1 else None
    print(f"任務：{len(legs)} 站 → {' → '.join(l['name'] for l in legs)} → H")
    print("Gazebo Python 綁定：" + ("有（補箱較穩）" if GZ else "沒有，改用 gz 指令"))

    drone_name = drone_model_name()
    if not drone_name:
        sys.exit("Gazebo 裡找不到有掛勾的無人機：PX4 要用 PX4_SIM_MODEL=gz_x500_rescue_grip（或錄跟拍用 gz_x500_rescue_chase）啟動")
    d0, b0 = model_pose(drone_name), model_pose("payload_box")
    if not b0:
        sys.exit("世界裡找不到 payload_box：PX4_GZ_WORLD 要用 tainan_quake_yule（v3 以後的版本）")
    offset = [b0[i] - d0[i] for i in range(3)] if d0 else [0.0, 0.0, -0.2]
    print(f"無人機 {drone_name}，箱子相對機身 {offset[0]:+.2f} {offset[1]:+.2f} {offset[2]:+.2f} m")

    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("等待連線 PX4 ...")
    async for s in drone.core.connection_state():
        if s.is_connected: break
    print("等待定位就緒 ...")
    async for h in drone.telemetry.health():
        if h.is_local_position_ok and h.is_home_position_ok: break
    try:
        await drone.param.set_param_float("MPC_XY_VEL_MAX", XY_SPEED)
    except Exception as e:
        print("（設定水平速度失敗，用 PX4 預設值）", e)

    first = legs[0]["cruise"] if legs else home_cruise
    await drone.action.set_takeoff_altitude(first)
    print(f"解鎖、起飛到 {first:.0f} m")
    await drone.action.arm()
    await drone.action.takeoff()
    async for pos in drone.telemetry.position():
        if pos.relative_altitude_m > first - 0.8: break
    await asyncio.sleep(2)
    async for pv in drone.telemetry.position_velocity_ned():
        cur = pv.position; break
    await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, cur.down_m, YAW))
    try:
        await drone.offboard.start()
    except OffboardError as err:
        print("Offboard 啟動失敗：", err._result.result)
        await drone.action.land(); return

    results, have_box, cur_alt = [], True, first
    cn, ce = cur.north_m, cur.east_m
    t_start = time.time()
    for k, leg in enumerate(legs, 1):
        alt = max(leg["cruise"], cur_alt) if cur_alt > DROP_ALT + 0.5 else leg["cruise"]
        print(f"[{k}/{len(legs)}] {leg['name']}：爬升到 {alt:.0f} m → 飛往 N={leg['n']:.1f} E={leg['e']:.1f}（服務 {leg['serves']} 人）")
        hdg = heading(cn, ce, leg["n"], leg["e"])
        await go_to(drone, cn, ce, alt, yaw=hdg)           # 原地爬升（同時轉向目標），不斜切
        await go_to(drone, leg["n"], leg["e"], alt)
        print(f"    垂直下降到 {DROP_ALT:.0f} m")
        await go_to(drone, leg["n"], leg["e"], DROP_ALT)
        await asyncio.sleep(2.5)                           # 停穩，箱子不晃
        land, err = None, None
        if have_box:
            release()
            land = wait_box_landed()
            if land:
                err = math.hypot(land[0] - leg["e"], land[1] - leg["n"])
                print(f"    落點 X={land[0]:.2f} Y={land[1]:.2f} Z={land[2]:.2f}，離目標 {err:.2f} m")
            have_box = reload_box(drone_name, offset) if (reload_on and k < len(legs)) else False
        else:
            print("    （機上沒有箱子，只下降確認）")
        results.append(dict(station=leg["name"], target_x=leg["e"], target_y=leg["n"],
                            land_x=None if not land else round(land[0], 2), land_y=None if not land else round(land[1], 2),
                            land_z=None if not land else round(land[2], 2), error_m=None if err is None else round(err, 2),
                            elapsed_s=round(time.time() - t_start, 1)))
        cn, ce, cur_alt = leg["n"], leg["e"], DROP_ALT

    print(f"返航：爬升到 {home_cruise:.0f} m → 回到 H")
    await go_to(drone, cn, ce, home_cruise, yaw=heading(cn, ce, 0.0, 0.0))
    await go_to(drone, 0.0, 0.0, home_cruise)
    await drone.offboard.stop()
    print("降落")
    await drone.action.land()
    async for in_air in drone.telemetry.in_air():
        if not in_air: break

    out = Path("quake_drop_results.csv")
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()) if results else ["station"])
        w.writeheader(); w.writerows(results)
    errs = [r["error_m"] for r in results if r["error_m"] is not None]
    print(f"任務完成，共 {time.time() - t_start:.0f} 秒。投了 {len(errs)} 箱", end="")
    if errs: print(f"，平均落點誤差 {sum(errs)/len(errs):.2f} m，最大 {max(errs):.2f} m")
    else: print()
    print(f"結果存在 {out.resolve()}")

if __name__ == "__main__":
    asyncio.run(main())
