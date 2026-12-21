"""Separate action routing from conversational speech."""
import json
import re
from dataclasses import dataclass
from copy import deepcopy
from voice_preview import numbered_label


def action_schema(intents, fields=None):
    properties = {"intent": {"type": "string", "enum": list(intents)}}
    properties.update(fields or {})
    return {"type": "object", "properties": properties, "required": list(properties),
            "additionalProperties": False}


EXECUTE = {"type": "boolean"}
SCHEMA = {
    "type": "object",
    "properties": {"action": {"anyOf": [
        action_schema(("chat", "identity", "status", "battery", "confirm", "decline",
                       "retry", "skip", "wait")),
        action_schema(("stop",), {"scope": {"type": "string", "enum": ["task", "localization"]}}),
        action_schema(("localize",), {"execute": EXECUTE}),
        action_schema(("navigate",), {
            "destinations": {"type": "array", "minItems": 1, "maxItems": 16,
                             "items": {"type": "string", "minLength": 1}},
            "execute": EXECUTE}),
        action_schema(("mission",), {"run": {"anyOf": [
            {"type": "object", "properties": {
                "mode": {"type": "string", "enum": ["finite"]},
                "cycles": {"type": "integer", "minimum": 1}},
             "required": ["mode", "cycles"], "additionalProperties": False},
            {"type": "object", "properties": {
                "mode": {"type": "string", "enum": ["continuous"]}},
             "required": ["mode"], "additionalProperties": False},
        ]}, "execute": EXECUTE}),
        action_schema(("clarify",), {"question": {"type": "string", "maxLength": 480}}),
        action_schema(("unsupported",), {"reason": {"type": "string", "maxLength": 480}}),
    ]}},
    "required": ["action"], "additionalProperties": False,
}

INSTRUCTIONS = """
You are Orion, a small playful personal robot companion. Be warm, curious and
occasionally witty. Use short natural English, without baby talk or constant jokes.
Be calm and precise for safety and failures. Use the supplied live robot facts.
Keep unknown facts unknown. Never claim arrival, successful localization or
completed motion unless live facts confirm it. Delivery and arrival announcements
are unavailable. Usually answer in one or two short sentences.
"""

ROUTER_INSTRUCTIONS = """
Classify the latest user utterance into ONE action object. Return JSON only.
This step interprets commands; a later step writes conversational replies.
First resolve short yes/no answers to the current question as confirm/decline.
For example, a plain yes to a localization question is confirm. A plain yes
to a retry question is also confirm. It does not create a new independent action.
Map names are available labels, not a requested route. Include destinations ONLY
for navigate, and ONLY those the user requests, preserving order and repeated visits.
A request to find the robot's own pose, determine its position, or localize itself
is localize. A question asking whether it is localized is status.
A direct request to localize is an action even when voice execution is disabled;
execution permission is checked by the application, not by this classifier.
For any saved-mission request, intent is mission. Choose run mode by the request:
Continuous repetition, keep running until stopped, or indefinite looping uses
run {"mode":"continuous"}. A finite number uses run {"mode":"finite","cycles":N}.
An instruction to keep running until the user stops the mission has no finite
cycle count. It uses continuous mode even if a previous task ran a finite count.
The finite cycle count is the positive whole number requested, including
transcription variants such as "one mission two times". Only a mission with no
repetition instruction defaults to one finite cycle. Do not expand a saved mission
into map destinations. Negating localization is not a global stop. Use decline
when refusing the current localization question, otherwise chat for a negated
action. Use stop for a cancellation or stop request. Its scope is localization when
the user wants localization stopped or declines localization; otherwise scope
task means cancel the task. Cancelling localization preserves unfinished travel.
Yes/no answers resolve ONLY a pending operational question: confirm/decline.
When question_pending is false, a statement declining localization is chat.
An affirmative that also asks to localize can use localize; the retained task
will be preserved by the application. retry, skip and wait manage a pending task.
stop cancels. Do not create navigation from informational, hypothetical or negated
statements. For hypothetical action set execute false or use chat/clarify.
For clear current action requests set execute true, including polite questions.
Questions about current robot state use status, battery questions use battery,
name questions use identity, and ordinary conversation uses chat.
Delivery to other people, arrival announcements, phone calls and scheduling use
unsupported with a short reason. Missing or ambiguous destinations use clarify.
Do not answer robot-state questions, invent facts or generate acknowledgements.
Use only the fields belonging to the selected action variant.
Examples of mission modes (apply the meaning, not these exact words):
"Repeat my saved mission five times" -> {"action":{"intent":"mission","run":{"mode":"finite","cycles":5},"execute":true}}
"Keep doing the mission until I stop you" -> {"action":{"intent":"mission","run":{"mode":"continuous"},"execute":true}}
"Do not localize" -> {"action":{"intent":"chat"}}

"""
def routing_schema(context):
    schema = deepcopy(SCHEMA)
    if not context.get("question_pending"):
        choices = schema["properties"]["action"]["anyOf"][0]["properties"]["intent"]["enum"]
        choices.remove("confirm")
        choices.remove("decline")
    return schema


def routing_messages(prompt, context, correction=None):
    messages = [
        {"role": "system", "content": ROUTER_INSTRUCTIONS +
         "\nAction schema:\n" + json.dumps(routing_schema(context))},
        {"role": "user", "content": "Context data: " + json.dumps(context) +
         "\nLatest utterance: " + prompt},
    ]
    if correction:
        messages.append({"role": "system", "content": correction})
    return messages


POSSIBLE_TRIP = re.compile(r"\b(?:go|return|head|drive|move|navigate|come|mission|localize)\b", re.I)


def mentioned(destination, sources):
    name = numbered_label(destination)
    return bool(name) and any(" " + name + " " in " " + numbered_label(text) + " "
                              for text in sources)


def short_answer(text):
    """Resolve ordinary acknowledgements only against the controller's question."""
    words = " ".join(re.findall(r"\w+", text.casefold())).removeprefix("orion ")
    if words in {"yes", "yeah", "yeh", "yep", "yes please", "yeah please",
                  "sure", "okay", "ok", "go ahead", "do it", "yes go ahead", "yeah go ahead",
                 "sure go ahead", "okay go ahead"}:
        return "confirm"
    if words in {"no", "nope", "no thanks", "not now", "no thank you"}:
        return "decline"
    if words in {"wait", "wait here", "pause", "pause here", "hold on", "hold position"}:
        return "wait"
    return None


@dataclass(frozen=True)
class VoiceIntent:
    intent: str
    destinations: tuple = ()
    repeat: int | None = None
    loop: bool = False
    execute: bool = True
    reply: str = ""
    scope: str = "task"

    @classmethod
    def from_json(cls, content):
        data = json.loads(content)
        if not isinstance(data, dict) or set(data) != {"action"} or not isinstance(data["action"], dict):
            raise ValueError("Expected one action object")
        action = data["action"]
        kind = action.get("intent")
        variants = SCHEMA["properties"]["action"]["anyOf"]
        schema = next((v for v in variants if kind in v["properties"]["intent"]["enum"]), None)
        if schema is None or set(action) != set(schema["required"]):
            raise ValueError("Fields do not match the selected action")
        execute = action.get("execute", True)
        if type(execute) is not bool:
            raise ValueError("Invalid execution decision")
        places = action.get("destinations", [])
        if (not isinstance(places, list) or len(places) > 16
                or any(not isinstance(p, str) or not p.strip() or len(p) > 120 for p in places)
                or kind == "navigate" and not places):
            raise ValueError("Invalid destinations")
        count, loop = None, False
        if kind == "mission":
            run = action["run"]
            if not isinstance(run, dict):
                raise ValueError("Invalid mission mode")
            if run.get("mode") == "finite" and set(run) == {"mode", "cycles"}:
                count = run["cycles"]
                if type(count) is not int or count < 1:
                    raise ValueError("Mission cycles must be a positive whole number")
            elif run.get("mode") == "continuous" and set(run) == {"mode"}:
                loop = True
            else:
                raise ValueError("Invalid mission mode")
        reply = action.get("question", action.get("reason", ""))
        if not isinstance(reply, str) or len(reply) > 480:
            raise ValueError("Invalid clarification")
        scope = action.get("scope", "task")
        if scope not in {"task", "localization"}:
            raise ValueError("Invalid stop scope")
        return cls(kind, tuple(p.strip() for p in places), count, loop, execute, reply.strip(), scope)
