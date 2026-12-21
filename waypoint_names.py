"""Validation helpers for user-defined waypoint labels.

Waypoints are identified by numeric IDs; labels are for UI and future commands.
"""

MAX_WAYPOINT_NAME_LENGTH = 32


def normalize_waypoint_name(value):
    """Trim and collapse whitespace without changing the user's capitalization."""
    return ' '.join(str(value).split())


def validate_waypoint_name(value, existing_names=()):
    """Return a clean, unique label, or raise ValueError with a user-facing reason."""
    name = normalize_waypoint_name(value)
    if not name:
        raise ValueError('Enter a waypoint name, such as Kitchen or Study Room.')
    if len(name) > MAX_WAYPOINT_NAME_LENGTH:
        raise ValueError(f'Waypoint names must be {MAX_WAYPOINT_NAME_LENGTH} characters or shorter.')
    if any(name.casefold() == normalize_waypoint_name(other).casefold()
           for other in existing_names):
        raise ValueError(f'A waypoint named "{name}" already exists. Choose a unique name.')
    return name


def default_waypoint_name(waypoint_id, existing_names=()):
    """Generate a non-colliding fallback name when the name dialog is cancelled."""
    base = f'Waypoint {int(waypoint_id)}'
    other_names = {normalize_waypoint_name(name).casefold() for name in existing_names}
    if base.casefold() not in other_names:
        return base
    suffix = 2
    while True:
        candidate = f'{base} ({suffix})'
        if candidate.casefold() not in other_names:
            return candidate
        suffix += 1
