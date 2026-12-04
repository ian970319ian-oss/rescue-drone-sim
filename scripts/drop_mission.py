#!/usr/bin/env python3
"""第 4 課：起飛 → 飛到九宮格「中上」→ 投放 → 飛回 → 降落
座標換算：Gazebo 世界 +X = 東 = PX4 的 east；+Y = 北 = north。
箱子掛在機腹正下方，無人機飛到 X = 2.3 m 正上方投放。
"""
import asyncio, math, subprocess
try:                                   # MAVSDK v4 之後舊寫法改名為 mavsdk_grpc
    from mavsdk_grpc import System
    from mavsdk_grpc.offboard import OffboardError, PositionNedYaw
except ImportError:                    # 舊版 mavsdk（<4）
    from mavsdk import System
    from mavsdk.offboard import OffboardError, PositionNedYaw

ALT      = 8.0          # m
YAW      = 90.0         # 度，機頭朝東（= Gazebo +X），跟生成時一樣
BOX_BACK = 0.0          # m，箱子在機腹正下方，不用補償
TARGET_N = 0.0
TARGET_E = 2.3 + BOX_BACK

def box_pose():
    try:
        r = subprocess.run(["gz", "model", "-m", "payload_box", "-p"],
                           capture_output=True, text=True, timeout=15)
        print(r.stdout.strip() or r.stderr.strip())
    except Exception as e:
        print("查不到箱子位置：", e)

def release():
    print(">>> 送出 release")
    subprocess.run(["gz", "topic", "-t", "/payload/release",
                    "-m", "gz.msgs.Empty", "-p", "unused: true"], check=False)

async def go_to(drone, n, e, d, tol=0.15):
    await drone.offboard.set_position_ned(PositionNedYaw(n, e, d, YAW))
    async for pv in drone.telemetry.position_velocity_ned():
        p, v = pv.position, pv.velocity
        dist = math.dist((p.north_m, p.east_m, p.down_m), (n, e, d))
        speed = math.hypot(v.north_m_s, v.east_m_s, v.down_m_s)
        if dist < tol and speed < 0.1:
            print(f"    到達 N={p.north_m:.2f} E={p.east_m:.2f} 高度={-p.down_m:.2f}")
            return

async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("等待連線 PX4 ...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
    print("等待定位就緒 ...")
    async for h in drone.telemetry.health():
        if h.is_local_position_ok and h.is_home_position_ok:
            break

    await drone.action.set_takeoff_altitude(ALT)
    print("解鎖、起飛")
    await drone.action.arm()
    await drone.action.takeoff()
    async for pos in drone.telemetry.position():
        if pos.relative_altitude_m > ALT - 0.5:
            break
    await asyncio.sleep(3)

    async for pv in drone.telemetry.position_velocity_ned():
        cur = pv.position
        break
    await drone.offboard.set_position_ned(
        PositionNedYaw(cur.north_m, cur.east_m, -ALT, YAW))
    try:
        await drone.offboard.start()
    except OffboardError as err:
        print("Offboard 啟動失敗：", err._result.result)
        await drone.action.land()
        return

    print(f"飛往投放點 N={TARGET_N} E={TARGET_E}")
    await go_to(drone, TARGET_N, TARGET_E, -ALT)
    await asyncio.sleep(3)           # 停穩，箱子不晃
    release()
    await asyncio.sleep(5)           # 讓箱子落地

    print("飛回起飛點")
    await go_to(drone, 0.0, 0.0, -ALT)
    await drone.offboard.stop()
    print("降落")
    await drone.action.land()
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            break
    print("任務完成。箱子落點（目標約 X 2.3、Y 0）：")
    box_pose()

if __name__ == "__main__":
    asyncio.run(main())
