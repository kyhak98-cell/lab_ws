from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid

RENDERING_DT = 1.0 / 60.0

world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=RENDERING_DT)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
cube = world.scene.add(
    DynamicCuboid(prim_path="/World/Cube", name="cube", position=np.array([0.0, 0.0, 1.0]), size=0.1)
)
world.reset()

# 1. 2초가 몇 프레임인지 계산 및 출력
frames_2s = int(round(2.0 / RENDERING_DT))
print(f"2초는 {frames_2s} 프레임")

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 1. 2초(120 프레임) 뒤 큐브 높이 출력
    if frame == frames_2s:
        height = cube.get_world_pose()[0][2]
        print(f"{frame} 프레임 ({frame * RENDERING_DT:.1f} 초): 큐브 높이 {height:.3f} m")

    # 2. 180 프레임에서 reset 전/후 높이 비교
    if frame == 180:
        print(f"reset 전 큐브 높이 {cube.get_world_pose()[0][2]:.3f} m")
        world.reset()
        print(f"reset 후 큐브 높이 {cube.get_world_pose()[0][2]:.3f} m")

    # 3. 300 프레임에서 큐브만 (0.3, 0.0, 1.0)으로 이동
    if frame == 300:
        cube.set_world_pose(position=np.array([0.3, 0.0, 1.0]))
        print("큐브를 (0.3, 0, 1.0)으로 옮김")

    # 3. 360 프레임에서 큐브 위치 출력
    if frame == 360:
        pos = cube.get_world_pose()[0]
        print(f"옮긴 뒤 60 프레임: 큐브 위치 {np.round(pos, 3)}")

simulation_app.close()