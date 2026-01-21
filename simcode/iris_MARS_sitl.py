#!/usr/bin/env python3
"""
payload_sitl_ros_graph.py
Isaac Sim + Pegasus multi-drone payload demo.
"""

#  std / 3-party 
from scipy.spatial.transform import Rotation

#  Isaac Sim core 
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})
# simulation_app = SimulationApp({"headless": True})
import omni.timeline as tl
from pxr import UsdGeom, UsdPhysics, Gf
from omni.isaac.core import World
import omni.isaac.core.utils.prims as prim_utils
from omni.kit.viewport.utility import get_active_viewport

#  Pegasus
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.backends.px4_mavlink_backend import (
    PX4MavlinkBackend, PX4MavlinkBackendConfig,
)
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS

#  local rope model 
from cable_model import RigidBodyRopes
from time import sleep


class Sim:
    def __init__(self):
        self.pg        = PegasusInterface()
        self.pg._world = World(**self.pg._world_settings)
        self.world     = self.pg.world
        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Curved Gridroom"])


        prim_utils.create_prim(
            "/World/Light_Key", "SphereLight",
            position=Gf.Vec3f(1.0, 2.10, 55),
            attributes={"inputs:radius": 30.0,
                        "inputs:intensity": 4e3},
        )

#  Scene builder
def spawn_scene(sim: Sim) -> None:
    stage = sim.world.stage
    RigidBodyRopes().create(stage, 4, 1.0, 1.0, 0.05)
    xf_cache = UsdGeom.XformCache()
    sleep(1.0)                                             # wait for USD build
    box_path  = f"/World/Rope1/box1Actor"
    box_pos   = xf_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(box_path)).ExtractTranslation()
    for i in range(3):
        cfg = MultirotorConfig()
        cfg.backends = [PX4MavlinkBackend(PX4MavlinkBackendConfig({
            "vehicle_id":        i,
            "px4_autolaunch":    True,
            "px4_dir":           sim.pg.px4_path,
            "px4_vehicle_model": sim.pg.px4_default_airframe,
        }))]
        Multirotor(f"/World/quadrotor{i}", 
                ROBOTS["Iris"], 
                i,
                box_pos + Gf.Vec3d(0.65*(i-1), 0, 0.047),
                Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), 
                config=cfg)


def add_connectors(sim: Sim) -> None:
    """Create cross-body constraints after articulations are initialized."""
    stage = sim.world.stage
    box_path = "/World/Rope1/box1Actor"

    # rope to drone 1 (keep out of articulation graph)
    sj = UsdPhysics.SphericalJoint.Define(stage, "/World/Rope1/cableJoint")
    sj.CreateBody0Rel().SetTargets(["/World/quadrotor1/body"])
    sj.CreateBody1Rel().SetTargets([box_path])
    sj.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, -0.047))
    sj.GetExcludeFromArticulationAttr().Set(True)

    # geometric helpers (match spawn spacing)
    spacing = 0.65
    z_offset = 0.047
    base = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(box_path)).ExtractTranslation()

    # positions used when spawning drones
    p0 = base + Gf.Vec3d(-spacing, 0, z_offset)
    p1 = base + Gf.Vec3d(0.0,      0, z_offset)
    p2 = base + Gf.Vec3d( spacing, 0, z_offset)

    # ------------ rigid links 0-1 ------------
    j01 = UsdPhysics.FixedJoint.Define(stage, "/World/drone01_fixed")
    j01.CreateBody0Rel().SetTargets(["/World/quadrotor0/body"])
    j01.CreateBody1Rel().SetTargets(["/World/quadrotor1/body"])
    j01.CreateLocalPos0Attr().Set(Gf.Vec3f(+spacing / 2, 0, 0.0))
    j01.CreateLocalPos1Attr().Set(Gf.Vec3f(-spacing / 2, 0, 0.0))
    j01.GetExcludeFromArticulationAttr().Set(True)

    # ------------ rigid links 1-2 ------------
    j12 = UsdPhysics.FixedJoint.Define(stage, "/World/drone12_fixed")
    j12.CreateBody0Rel().SetTargets(["/World/quadrotor1/body"])
    j12.CreateBody1Rel().SetTargets(["/World/quadrotor2/body"])
    j12.CreateLocalPos0Attr().Set(Gf.Vec3f(+spacing / 2, 0, 0.0))
    j12.CreateLocalPos1Attr().Set(Gf.Vec3f(-spacing / 2, 0, 0.0))
    j12.GetExcludeFromArticulationAttr().Set(True)
    sleep(0.05)


def main() -> None:
    sim = Sim()
    spawn_scene(sim)
    simulation_app.update()                           
    sim.world.reset()
    add_connectors(sim)
    simulation_app.update()
    tl.get_timeline_interface().play()
    viewport_api = get_active_viewport()
    viewport_api.set_texture_resolution((2560, 1440))
    while simulation_app.is_running():
        sim.world.step()                     # PhysX step + render


    # clean shutdown
    simulation_app.close()

if __name__ == "__main__":
    main()
