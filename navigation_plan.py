"""Validation for the optional navigation plan stored inside an Orion map."""

import math

from waypoint_names import validate_waypoint_name


def pose(point, grid):
    try:
        result = {key: float(point[key]) for key in ("x", "y", "heading_deg")}
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        raise ValueError("A waypoint needs a valid position and heading.") from error
    if (not all(math.isfinite(value) for value in result.values())
            or not grid.is_inside_world(result["x"], result["y"])):
        raise ValueError("Waypoint position or heading is outside the valid range.")
    result["heading_deg"] = (result["heading_deg"] + 180) % 360 - 180
    return result


def validate_plan(raw, grid, home):
    if not isinstance(raw, dict) or not isinstance(raw.get("waypoints"), list):
        raise ValueError("Invalid navigation plan.")
    if len(raw["waypoints"]) > 100:
        raise ValueError("A map supports up to 100 editable waypoints.")
    points, ids, names = [], set(), []
    for point in raw["waypoints"]:
        point_id = point.get("id") if isinstance(point, dict) else None
        if type(point_id) is not int or not 0 < point_id <= 2_000_000_000 or point_id in ids:
            raise ValueError("Waypoints must have distinct valid IDs.")
        if not isinstance(point.get("name"), str):
            raise ValueError("Enter a waypoint name.")
        name = validate_waypoint_name(point["name"], names)
        points.append({"id": point_id, "name": name, **pose(point, grid)})
        ids.add(point_id)
        names.append(name)
    mission = raw.get("mission")
    if mission is None:
        return {"waypoints": points, "mission": None}
    if not isinstance(mission, dict) or home is None or len(ids) < 2:
        raise ValueError("A mission needs Home and at least two normal waypoints.")

    def integer_table(key):
        raw_table = mission.get(key)
        if not isinstance(raw_table, dict):
            raise ValueError("Set a priority and stop time for every waypoint.")
        table = {}
        for key_id, value in raw_table.items():
            if type(value) is not int or not str(key_id).isdigit():
                raise ValueError("Priorities and stop times must be whole numbers.")
            table[int(key_id)] = value
        if set(table) != ids:
            raise ValueError("Set a priority and stop time for every waypoint.")
        return table

    priorities, durations = integer_table("priorities"), integer_table("durations")
    if set(priorities.values()) != set(range(1, len(ids) + 1)):
        raise ValueError("Use each mission priority once.")
    if any(not 0 <= value <= 86400 for value in durations.values()):
        raise ValueError("Stop times must be between 0 and 86400 seconds.")
    battery_enabled = mission.get("battery_enabled", False)
    loop_enabled = mission.get("loop_enabled", False)
    if type(battery_enabled) is not bool or type(loop_enabled) is not bool:
        raise ValueError("Invalid mission options.")
    voltage = None
    if battery_enabled:
        try:
            voltage = float(mission.get("battery_threshold"))
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError("Enter a return-to-Home voltage between 0 and 60 V.") from error
        if not 0 < voltage <= 60:
            raise ValueError("Enter a return-to-Home voltage greater than 0 and at most 60 V.")
    name = mission.get("name", "Mission")
    if not isinstance(name, str):
        raise ValueError("Enter a mission name.")
    return {"waypoints": points, "mission": {
        "name": validate_waypoint_name(name),
        "priorities": priorities,
        "durations": durations,
        "battery_enabled": battery_enabled,
        "battery_threshold": voltage,
        "loop_enabled": loop_enabled,
    }}
