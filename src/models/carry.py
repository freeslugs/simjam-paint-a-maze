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
import os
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
CARRY_Y = 0.18          # carried this far ahead of the rover's centre (its nose is at about 0.15)
CARRY_X = 0.0
# Roll of the jaws about the approach direction, degrees; try 90 if they close vertically.
# CARRY_THETA overrides it, to try values without editing the code.
GRIP_THETA_DEG = float(os.environ.get("CARRY_THETA", 0.0))
# Extra reach past the pole, metres, to correct the gripper's tool point (CARRY_REACH overrides).
REACH_BIAS_M = float(os.environ.get("CARRY_REACH", 0.0))
# The (roll, reach, sideways) triples to try, in order: degrees, then metres, sideways positive
# to the rover's right. CARRY_TRIES="0:0.06:0,0:0.06:0.006" overrides.
def _tries():
    raw = os.environ.get("CARRY_TRIES")
    if not raw:
        # Found in the sim: the Lite6's fingertips sit 6 cm short of where the pole must be, and the
        # pole is about 12 mm to the right of where the rover's odometry puts it. The others are
        # fallbacks, tried if the first misses.
        return [(0.0, 0.06, 0.012), (0.0, 0.06, 0.0), (0.0, 0.06, 0.024), (0.0, 0.06, -0.012)]
    return [tuple((float(v) for v in t.split(":")) if t.count(":") == 2 else (*(float(v) for v in t.split(":")), 0.0))
            for t in raw.split(",")]


GRASP_TRIES = _tries()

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

    async def _move_tool(self, x: float, y: float, z: float, what: str, theta: float = None):
        """Plan and move the gripper's tool point to (x, y, z) in the rover frame, jaws pointing
        forward."""
        pose = Pose(x=x * 1000, y=y * 1000, z=z * 1000, o_x=0, o_y=1, o_z=0,
                    theta=GRIP_THETA_DEG if theta is None else theta)
        try:
            ok = await self.motion.move(self.gripper.name, PoseInFrame(reference_frame=self.frame, pose=pose))
        except Exception as e:  # e.g. "zero IK solutions": the pose is out of the arm's reach
            raise CarryError(f"the arm couldn't move to {what} ({x:.2f}, {y:.2f}, {z:.2f}): {e}") from e
        if not ok:
            raise CarryError(f"the arm couldn't plan a move to {what} ({x:.2f}, {y:.2f}, {z:.2f})")

    async def stow(self):
        await self.arm.move_to_joint_positions(JointPositions(values=STOW_DEG))

    async def grab(self, locate):
        """Reach the pole, close the jaws on it, and lift it to the carry pose. `locate` is an
        async function returning the pole's (right, forward) metres from the rover, called afresh
        for every attempt, since a missed grasp can nudge the flag. Tries each (roll, reach) in
        GRASP_TRIES until the jaws hold the pole; raises CarryError if none does."""
        errors = []
        for theta, reach, side in GRASP_TRIES:
            try:
                right, fwd = await locate()
                await self._try_grab((right + side, fwd), theta, reach)
                LOGGER.info(f"grasped the pole with roll {theta}, reach {reach}, sideways {side}")
                return (theta, reach, side)
            except CarryError as e:
                errors.append(f"[roll {theta:.0f}, reach {reach:+.3f}, side {side:+.3f}] {e}")
                await self.gripper.open()
                await asyncio.sleep(0.5)
        raise CarryError("no grasp worked: " + " | ".join(errors))

    async def _try_grab(self, pole, theta: float, reach: float):
        pole_right, pole_fwd = pole
        await self.gripper.open()
        await self._move_tool(pole_right, pole_fwd - APPROACH_M, GRASP_Z, "in front of the pole", theta)
        await self._move_tool(pole_right, pole_fwd + reach, GRASP_Z, "the pole", theta)
        before = (await self.gripper.is_holding_something()).meta
        LOGGER.info(f"jaws just before closing (roll {theta}, reach {reach}): jaw {before.get('jaw')}, "
                    f"open {before.get('open')}, closed {before.get('closed')}")
        await self.gripper.grab()
        await asyncio.sleep(GRIP_SETTLE_S)
        held = await self.gripper.is_holding_something()
        if not held.meta.get("firm_grasp"):
            raise CarryError(f"the jaws closed on nothing (they were at {before.get('jaw'):.4f} of "
                             f"{before.get('open')} open before closing)")
        await self._move_tool(pole_right, pole_fwd + reach, GRASP_Z + LIFT_M, "lifting the flag", theta)
        await self._move_tool(CARRY_X, CARRY_Y + reach, GRASP_Z + LIFT_M, "the carry pose", theta)

    async def release(self):
        """Stand the flag on the floor ahead of the rover, let go and fold the arm away."""
        await self._move_tool(CARRY_X, CARRY_Y, GRASP_Z, "putting the flag down")
        await self.gripper.open()
        await asyncio.sleep(GRIP_SETTLE_S)
        await self.stow()  # a joint move: the folded pose is clear of the pole, and nothing is planned
