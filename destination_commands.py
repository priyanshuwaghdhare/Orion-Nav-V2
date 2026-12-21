"""Strict, GUI-independent parsing for named-destination commands.

A command selects a known waypoint ID; it never produces wheel velocities.
"""

from dataclasses import dataclass

from waypoint_names import normalize_waypoint_name


@dataclass(frozen=True)
class DestinationCommand:
    action: str  # waypoint, home, stop
    waypoint_id: int | None = None


def parse_destination_command(text, waypoints):
    """Resolve a typed command against session waypoint names.

    No substring matching or automatic destination guesses: an unknown name
    must be rejected instead of sending the robot to the wrong location.
    """
    phrase = normalize_waypoint_name(text)
    if not phrase:
        raise ValueError('Enter a command such as "go to Kitchen", "go home", or "stop".')
    if len(phrase) > 128:
        raise ValueError('Commands must be no longer than 128 characters.')

    lowered = phrase.casefold()
    if lowered in ('stop', 'stop navigation', 'cancel navigation', 'cancel'):
        return DestinationCommand('stop')
    if lowered in ('home', 'go home', 'go to home', 'return home',
                   'navigate home', 'navigate to home'):
        return DestinationCommand('home')

    # Also accept an exact waypoint name by itself, which helps when the
    # eventual phone UI inserts a destination from a selection list.
    destination = phrase
    for prefix in ('navigate to ', 'move to ', 'go to ', 'go '):
        if lowered.startswith(prefix):
            destination = phrase[len(prefix):].strip()
            break
    if not destination or lowered in ('go', 'go to', 'navigate to', 'move to'):
        raise ValueError('Specify a destination after "go to".')
    if destination.casefold() == 'home':
        return DestinationCommand('home')

    matches = [point for point in waypoints
               if normalize_waypoint_name(point.get('name', '')).casefold()
               == destination.casefold()]
    if len(matches) == 1:
        return DestinationCommand('waypoint', int(matches[0]['id']))
    if len(matches) > 1:
        raise ValueError(f'Destination "{destination}" is ambiguous. Rename duplicate waypoints.')

    available = ', '.join(point['name'] for point in waypoints[:8])
    if len(waypoints) > 8:
        available += ', ...'
    raise ValueError(
        f'Unknown destination "{destination}". '
        + (f'Available: {available}.' if available else 'Add and name a waypoint first.')
    )
