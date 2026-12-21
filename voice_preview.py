"""Resolve model destinations against the current saved map."""
import re

NUMBER = re.compile(r"(?:(?:way\s*poin[t]?|poin[t]?)\s*(?:(?:no|number)\s*)?)?(\w+)$")
NUMBERS = ("zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten")


def key(text):
    return re.sub(r"[^\w]+", " ", text.casefold()).strip().removeprefix("the ")


def point_number(name):
    match = NUMBER.fullmatch(name)
    if match:
        value = match[1]
        if value.isdecimal() and len(value) <= 9:
            return int(value)
        if value in NUMBERS:
            return NUMBERS.index(value)
    return None


def numbered_label(text):
    text = key(text).replace(" s ", " ")
    text = re.sub(r"(?<=[a-z])(?=\d)|(?<=\d)(?=[a-z])", " ", text)
    words = text.split()
    words = ["point" if word in {"poin", "waypoint"} else word for word in words]
    words = [str(NUMBERS.index(word)) if word in NUMBERS else word for word in words]
    words = [word for word in words if word not in {"number", "no"}]
    return " ".join(words)


def match_destination(destination, points):
    name = numbered_label(destination)
    if name == "home":
        return [p for p in points if p[0] == "home"]
    exact = [p for p in points if numbered_label(p[1]) == name]
    number = point_number(key(destination))
    if number is not None:
        return [p for p in points if p in exact or p[0] == number or point_number(key(p[1])) == number]
    if exact:
        return exact
    return [p for p in points if name and set(name.split()) <= set(numbered_label(p[1]).split())]


class VoicePreview:
    @staticmethod
    def points(window):
        points = tuple((p["id"], p["name"]) for p in window.normal_waypoints)
        if window.home_waypoint is not None:
            points += (("home", "Home"),)
        return points

    def signature(self, window):
        return (
            window.map_manager.current_map_path,
            window.phone_map_feed._plan_revision(),
            window.phone_map_feed.motion_epoch,
            window.localization_request_id,
        )

