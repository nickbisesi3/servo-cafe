"""Servo Cafe floor plan: every dimension the scene file and the task share.

World frame, metres, +Z up. The track is an H: two legs along Y at x = -LEG_X
(robot "a", west) and x = +LEG_X (robot "b", east), joined by a crossbar along
y = 0. Four tables stand outside each leg, and the kitchen fills the two
pockets of the H: the pickup pass (clean) to the north, the dish return
(dirty) to the south. scripts/build_scene.py turns this file into
assets/servo_cafe.xml; the simjam-test service reads the same numbers.
"""

import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

# --- track -----------------------------------------------------------------
LEG_X = 1.5            # each leg's distance from the centre line
LEG_HALF = 4.9         # a leg runs y = -LEG_HALF .. +LEG_HALF
DOCK_ADVANCE = 0.14    # how far a robot drives in from the leg line to serve
DOCK_EDGE = 0.40       # docked base centre to the edge of the table or counter
SURFACE_GAP = DOCK_ADVANCE + DOCK_EDGE   # leg line to that edge
SURFACE_Z = 0.78       # tabletops and counters share one height

# --- tables and seats ------------------------------------------------------
TABLE_DEPTH = 0.80                     # away from the aisle
TABLE_WIDTH = 0.92                     # along the aisle
TABLE_YS = (3.9, 1.3, -1.3, -3.9)  # north to south
SEAT_OFFSET_SIDE = 0.76                # table centre to a side seat's centre
SEAT_OFFSET_FAR = 0.70                 # table centre to the far seat's centre
SEAT_SIZE = 0.36
SEAT_Z = 0.50
SEATS = ("north", "far", "south")      # around the three sides away from the aisle

# --- kitchen ---------------------------------------------------------------
ISLAND_Y = (0.6, 3.3)      # |y| extent of each kitchen island
COUNTER_DEPTH = 0.46       # the pass counters that wrap each kitchen, front edge to kitchen wall
WALKWAY_X = 1.15           # guest walkway between the far seats and the side walls
WALKWAY_Y = 1.10           # and between the end tables and the end walls
ENTRY_WIDTH = 1.8          # the front door, in the middle of the south wall
PICKUP_Y = 1.6             # robots collect trays here (north island)
RETURN_Y = -1.6            # and bring them back here (south island)

# --- tray, cups, boba ------------------------------------------------------
TRAY_R = 0.17              # tray floor radius
TRAY_T = 0.012             # tray floor thickness
TRAY_RIM = 0.010           # rim height above the tray floor
HANDLE_X = 0.23            # handle web's distance from the tray centre
HANDLE_Z = 0.085           # grip centre above the tray's underside
HANDLE_GAP = 0.060         # clear height between a handle's two flanges
CUP_R = 0.034              # cup outer radius (across flats)
CUP_H = 0.09               # cup height
CUP_WALL = 0.004
CUP_FLOOR = 0.006
CUP_GRIP_Z = 0.06          # where the fingers hold a cup, above its base
BALL_R = 0.0105
BALLS_PER_CUP = 5
CUPS_PER_ROBOT = 8         # three ride on the tray at a time; the rest wait on the pass counter
# cup slots on the tray, in the tray's frame (+Y away from the robot holding it):
# left, right, then the middle one further out
TRAY_SLOTS = ((-0.108, 0.05), (0.108, 0.05), (0.0, 0.10))

# --- seat lights -----------------------------------------------------------
PUCK_R = 0.13
PUCK_T = 0.024

# --- where the robot's grippers hold the tray, in the base frame ------------
# (+Y forward, +X right, origin on the floor under the base)
GRIP_Y = 0.62              # grasp point ahead of the base centre
GRIP_SITE_OFFSET = 0.025   # grasp point sits this far past the handle's middle
TRAY_Y = GRIP_Y - GRIP_SITE_OFFSET   # tray centre ahead of the base centre

# a guest's coaster, in the docked robot's base frame: to its left, to its right, and past the tray
COASTER_LEFT = (-0.37, 0.64)
COASTER_RIGHT = (0.37, 0.64)
COASTER_FAR = (0.0, TRAY_Y + TRAY_R + 0.065)
# The far guest's drink goes on a small raised stand. Reaching over the tray, the waiter's forearm
# can't come down to table height without resting on the tray's handle; the stand keeps it clear.
FAR_STAND_H = 0.06
FAR_STAND_R = 0.05
COASTER_R = 0.06           # a served cup's centre must be this close to the coaster's

ROBOTS = ("a", "b")


def side_sign(robot: str) -> int:
    """-1 for robot a (west leg), +1 for robot b (east leg)."""
    return -1 if robot == "a" else 1


def leg_x(robot: str) -> float:
    return side_sign(robot) * LEG_X


def table_names(robot: str) -> List[str]:
    return [f"{robot}{i + 1}" for i in range(len(TABLE_YS))]


ALL_TABLES = [t for r in ROBOTS for t in table_names(r)]


def table_robot(table: str) -> str:
    return table[0]


def table_y(table: str) -> float:
    return TABLE_YS[int(table[1:]) - 1]


def table_center(table: str) -> Tuple[float, float]:
    s = side_sign(table_robot(table))
    return s * (LEG_X + SURFACE_GAP + TABLE_DEPTH / 2), table_y(table)


def seat_center(table: str, seat: str) -> Tuple[float, float]:
    cx, cy = table_center(table)
    s = side_sign(table_robot(table))
    if seat == "north":
        return cx, cy + SEAT_OFFSET_SIDE
    if seat == "south":
        return cx, cy - SEAT_OFFSET_SIDE
    return cx + s * SEAT_OFFSET_FAR, cy


def seat_name(table: str, seat: str) -> str:
    return f"{table}_{seat}"


ALL_SEATS = [(t, s) for t in ALL_TABLES for s in SEATS]


def dock_pose(robot: str, y: float, toward_tables: bool, advanced: bool = True) -> Tuple[float, float, float]:
    """A robot's base pose (world x, y, yaw degrees) facing a table or the kitchen at `y`.

    Yaw is the base frame's turn about +Z: 0 faces +Y (north), +90 faces -X (west).
    `advanced` is the serving position; otherwise it is on the leg line.
    """
    s = side_sign(robot)
    direction = s if toward_tables else -s
    yaw = -90.0 * direction
    x = leg_x(robot) + (direction * DOCK_ADVANCE if advanced else 0.0)
    return x, y, yaw


def base_to_world(base: Tuple[float, float, float], xb: float, yb: float) -> Tuple[float, float]:
    """A point in a base's frame (+X right, +Y forward) as world x, y."""
    x, y, yaw = base
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return x + c * xb - s * yb, y + s * xb + c * yb


def world_to_base(base: Tuple[float, float, float], xw: float, yw: float) -> Tuple[float, float]:
    x, y, yaw = base
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = xw - x, yw - y
    return c * dx + s * dy, -s * dx + c * dy


def table_dock(table: str) -> Tuple[float, float, float]:
    return dock_pose(table_robot(table), table_y(table), True)


def coaster_center(table: str, seat: str) -> Tuple[float, float]:
    """World x, y of the coaster where `seat`'s drink goes."""
    dock = table_dock(table)
    s = side_sign(table_robot(table))
    if seat == "far":
        return base_to_world(dock, *COASTER_FAR)
    # facing its tables, robot a (west) has north on its right; robot b has south on its right
    on_right = (seat == "north") == (s < 0)
    return base_to_world(dock, *(COASTER_RIGHT if on_right else COASTER_LEFT))


def coaster_z(seat: str) -> float:
    """Height of the surface a seat's drink stands on."""
    return SURFACE_Z + (FAR_STAND_H if seat == "far" else 0.0)


def tray_spot(dock: Tuple[float, float, float]) -> Tuple[float, float]:
    """Where a tray rests (world x, y) when a robot docked at `dock` sets it down."""
    return base_to_world(dock, 0.0, TRAY_Y)


def tray_on_table(table: str) -> Tuple[float, float]:
    return tray_spot(table_dock(table))


def pickup_dock(robot: str) -> Tuple[float, float, float]:
    return dock_pose(robot, PICKUP_Y, False)


def return_dock(robot: str) -> Tuple[float, float, float]:
    return dock_pose(robot, RETURN_Y, False)


def tray_at_pickup(robot: str) -> Tuple[float, float]:
    return tray_spot(pickup_dock(robot))


def tray_at_return(robot: str) -> Tuple[float, float]:
    return tray_spot(return_dock(robot))


def slot_world(tray_xy: Tuple[float, float], yaw: float, slot: int) -> Tuple[float, float]:
    """World x, y of cup slot `slot` on a tray at `tray_xy` turned `yaw` degrees."""
    return base_to_world((tray_xy[0], tray_xy[1], yaw), *TRAY_SLOTS[slot])


def cup_name(robot: str, i: int) -> str:
    return f"cup_{robot}{i + 1}"


def ball_name(robot: str, i: int, k: int) -> str:
    return f"boba_{robot}{i + 1}_{k + 1}"


def tray_name(robot: str) -> str:
    return f"tray_{robot}"


def puck_name(table: str, seat: str) -> str:
    return f"light_{table}_{seat}"


def cone_name(robot: str) -> str:
    return f"cone_{robot}"


def cone_park(robot: str) -> Tuple[float, float]:
    """Where a waiter's wet-floor cone waits when it isn't blocking the aisle: by the north wall."""
    return side_sign(robot) * 2.3, max(TABLE_YS) + SEAT_OFFSET_SIDE + SEAT_SIZE / 2 + WALKWAY_Y - 0.75


def cup_rack(robot: str, i: int) -> Tuple[float, float]:
    """Where cup i waits on the pickup counter, beside the tray."""
    s = side_sign(robot)
    return s * (LEG_X - SURFACE_GAP - COUNTER_DEPTH / 2), PICKUP_Y + 0.52 + i * 0.13


def ball_offsets() -> List[Tuple[float, float, float]]:
    """Where the boba sit in a cup, relative to the cup's base centre."""
    r = 0.013
    out = [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), CUP_FLOOR + BALL_R + 0.001)
           for a in (90, 210, 330)]
    out += [(-0.011, 0.0, CUP_FLOOR + 3 * BALL_R + 0.002), (0.011, 0.0, CUP_FLOOR + 3 * BALL_R + 0.002)]
    return out[:BALLS_PER_CUP]


@dataclass(frozen=True)
class Camera:
    position: Tuple[float, float, float]
    fov_deg: float
    width: int
    height: int


HEAD_CAM_FORWARD = 0.03     # the head camera sits this far in front of the head's camera mount (m)
HEAD_CAM = Camera(position=(0.0, 0.0, 0.0), fov_deg=70.0, width=640, height=480)   # rides each waiter's head
OVERHEAD = Camera(position=(0.0, 0.0, 7.0), fov_deg=80.0, width=1280, height=960)


def layout_summary() -> Dict[str, object]:
    return {
        "tables": {t: table_center(t) for t in ALL_TABLES},
        "seats": {seat_name(t, s): seat_center(t, s) for t, s in ALL_SEATS},
        "pickup": {r: tray_at_pickup(r) for r in ROBOTS},
        "return": {r: tray_at_return(r) for r in ROBOTS},
    }
