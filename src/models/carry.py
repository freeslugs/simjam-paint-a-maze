"""Picking up the goal flag and putting it down again, with an arm and gripper on the rover.

The arm and gripper are mujoco-sim's `lite6` arm (with its own gripper) framed on the rover. Arm
moves go through the motion service, planned in the rover's frame: RDK doesn't know the sim rover
has driven away from where it keeps it (see mujoco-sim's "Mounting on a base"), but a pose
relative to the rover is the same wherever the rover is. In that frame +x is right, +y is forward
and z is up, measured from the floor under the rover.

Everything you may need to tune after watching it in the sim is in the constants below.
"""

import asyncio
import math
from typing import Tuple

from viam.components.arm import Arm
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.common import Pose, PoseInFrame
from viam.proto.component.arm import JointPositions
from viam.services.motion import Motion

LOGGER = getLogger(__name__)

# The flag's pole in the goal_flag prop's own frame (assets/README.md: the pole stands 5 cm
# off-centre, towards -x, on the weighted disc).
POLE_OFFSET_M = (-0.05, 0.0)

# Rover-frame heights and distances, metres.
GRASP_Z = 0.30          # where on the pole the jaws close (the pole spans 0.2 to 0.85 m)
LIFT_M = 0.06           # how far the disc is raised off the floor while carried
APPROACH_M = 0.12       # the jaws start this far short of the pole, along the rover's forward
# How far past the pole's planned position the jaws reach, along the rover's forward, tried in
# turn until they hold it: the sim's fingertips fall a few centimetres short of the plan (seen on
# a close-up camera), and the pole should sit between the jaws, not at their tips.
GRASP_DEPTHS_M = (0.055, 0.075, 0.095, 0.115)
CARRY_Y = 0.18          # carried this far ahead of the rover's centre (its nose is at about 0.15)
CARRY_X = 0.0

# Hard-coded pickup. The arm always takes the same pose in front of the rover, the tool point at
# GRASP_TOOL (rover frame: right, forward, up; metres), and the flag is set exactly where that
# pose's jaws hold it: its pole at GRASP_TOOL + JAW_POLE. JAW_POLE was measured in the sim with
# the grip_calibrate command (jaws open at GRASP_TOOL, pole placed on a grid, kept where they hold).
GRASP_TOOL = (0.0, 0.30, 0.30)
JAW_POLE = (0.0, -0.01)
JAW_RETRIES = ((0.0, 0.0), (0.004, 0.0), (-0.004, 0.0), (0.0, 0.006), (0.0, -0.006))
# Carried high and close: the flag's base hangs about 0.29 m below the jaws, the rocks are 0.3 m
# tall and the corridors 0.5 m wide, so held low it hits a rock when the rover turns a corner.
# Up here its base clears the rocks. Tried in order until the arm can reach one.
CARRY_HIGH = ((0.0, 0.14, 0.66), (0.0, 0.14, 0.63), (0.0, 0.16, 0.60))
GRIP_THETA_DEG = 0.0    # roll of the jaws about the approach direction; 90 if they close vertically

# Lite6 folded home pose, degrees: the arm sits low over the rover and out of the LIDAR's way.
STOW_DEG = [0, 0, 90, 0, 90, 0]

GRIP_SETTLE_S = 1.0
ARM_MOUNT_MM = (0, -40, 120)  # where make_config.py frames the arm on the rover (x, y, z)


class CarryError(RuntimeError):
    pass


def rover_frame_xy(wx: float, wy: float, rx: float, ry: float, heading_deg: float) -> Tuple[float, float]:
    """A world point as (right, forward) metres from a rover at (rx, ry) facing heading_deg
    (counter-clockwise from east)."""
    h = math.radians(heading_deg)
    dx, dy = wx - rx, wy - ry
    forward = dx * math.cos(h) + dy * math.sin(h)
    right = dx * math.sin(h) - dy * math.cos(h)
    return right, forward


def pole_world_xy(prop_xy: Tuple[float, float], orientation_wxyz) -> Tuple[float, float]:
    """Where the flag's pole is in the world, from the goal_flag prop's pose."""
    w, x, y, z = orientation_wxyz
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    ox, oy = POLE_OFFSET_M
    return (prop_xy[0] + ox * math.cos(yaw) - oy * math.sin(yaw),
            prop_xy[1] + ox * math.sin(yaw) + oy * math.cos(yaw))


class Carrier:
    def __init__(self, arm: Arm, gripper: Gripper, motion: Motion, frame: str = "rover"):
        self.arm = arm
        self.gripper = gripper
        self.motion = motion
        self.frame = frame

    async def _move_tool(self, x: float, y: float, z: float, what: str):
        """Plan and move the gripper's tool point to (x, y, z) in the rover frame, jaws pointing
        forward."""
        pose = Pose(x=x * 1000, y=y * 1000, z=z * 1000, o_x=0, o_y=1, o_z=0, theta=GRIP_THETA_DEG)
        ok = await self.motion.move(self.gripper.name,
                                    PoseInFrame(reference_frame=self.frame, pose=pose))
        if not ok:
            raise CarryError(f"the arm couldn't plan a move to {what} ({x:.2f}, {y:.2f}, {z:.2f})")

    async def stow(self):
        await self.arm.move_to_joint_positions(JointPositions(values=STOW_DEG))

    async def grab(self, locate):
        """Reach the pole, close the jaws on it, and lift it to the carry pose. `locate()` returns
        the pole's (right, forward) from the rover right now: swinging the arm out twists the rover
        on its wheels, so the pole is located again before every reach. If the jaws close on
        nothing, open them and reach a little deeper (GRASP_DEPTHS_M): the sim's fingertips land
        a few centimetres short of the plan. Raises CarryError if no depth works."""
        await self.gripper.open()
        pole_right, pole_fwd = await locate()
        await self._move_tool(pole_right, pole_fwd + GRASP_DEPTHS_M[0] - APPROACH_M, GRASP_Z, "in front of the pole")
        held = None
        for depth in GRASP_DEPTHS_M:
            pole_right, pole_fwd = await locate()
            reach = pole_fwd + depth
            await self._move_tool(pole_right, reach, GRASP_Z, "the pole")
            await self.gripper.grab()
            await asyncio.sleep(GRIP_SETTLE_S)
            held = await self.gripper.is_holding_something()
            if held.meta.get("firm_grasp"):
                LOGGER.info(f"holding the flag, reaching {depth * 100:.1f} cm past the planned pole")
                break
            LOGGER.info(f"missed the pole reaching {depth * 100:.1f} cm past it; trying deeper")
            await self.gripper.open()
            await asyncio.sleep(0.5)
        else:
            tool = await self.arm.get_end_position()
            raise CarryError(
                f"the jaws closed on nothing at every depth: the pole wasn't between them (aimed at right {pole_right:.3f}, "
                f"fwd {pole_fwd:.3f}, z {GRASP_Z:.2f} m; tool is at x {tool.x:.0f}, y {tool.y:.0f}, z {tool.z:.0f} mm "
                f"in the arm frame, whose origin is {ARM_MOUNT_MM} in the rover frame; jaws {dict(held.meta)})")
        await self._move_tool(pole_right, reach, GRASP_Z + LIFT_M, "lifting the flag")
        await self._move_tool(CARRY_X, CARRY_Y, GRASP_Z + LIFT_M, "the carry pose")

    async def present(self):
        """Open the jaws and put them at GRASP_TOOL, coming in from behind."""
        x, y, z = GRASP_TOOL
        await self.gripper.open()
        await self._move_tool(x, y - APPROACH_M, z, "behind the grasp pose")
        await self._move_tool(x, y, z, "the grasp pose")

    async def close(self) -> bool:
        """Close the jaws; True if they hold something firmly."""
        await self.gripper.grab()
        await asyncio.sleep(GRIP_SETTLE_S)
        held = await self.gripper.is_holding_something()
        return bool(held.meta.get("firm_grasp"))

    async def lift(self):
        """Lift the flag off the floor, then up above rock height and in close to the rover."""
        x, y, z = GRASP_TOOL
        await self._move_tool(x, y, z + LIFT_M, "lifting the flag")
        last = None
        for cx, cy, cz in CARRY_HIGH:
            try:
                await self._move_tool(cx, cy, cz, "carrying the flag above the rocks")
                return
            except Exception as e:
                last = e
                LOGGER.warning(f"couldn't carry the flag at {cz} m: {e}")
        raise CarryError(f"couldn't lift the flag above the rocks: {last}")

    async def plant(self):
        """Lower the flag to the floor, let go, back the open jaws off the pole and fold the arm."""
        x, y, z = GRASP_TOOL
        await self._move_tool(x, y, z + LIFT_M, "lowering the flag")
        await self._move_tool(x, y, z, "putting the flag down")
        await self.gripper.open()
        await asyncio.sleep(GRIP_SETTLE_S)
        try:
            await self._move_tool(x, y - APPROACH_M, z, "backing off the pole")
        except Exception as e:
            LOGGER.warning(f"couldn't back off the pole: {e}")
        await self.stow()

    async def release(self):
        """Stand the flag on the floor ahead of the rover, let go and fold the arm away."""
        await self._move_tool(CARRY_X, CARRY_Y, GRASP_Z, "putting the flag down")
        await self.gripper.open()
        await asyncio.sleep(GRIP_SETTLE_S)
        await self._move_tool(CARRY_X, CARRY_Y - APPROACH_M, GRASP_Z, "backing off the pole")
        await self.stow()
