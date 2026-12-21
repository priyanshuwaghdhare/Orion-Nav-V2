"""Retained assistant tasks. Called only by the Qt thread, never performs search."""
from contextlib import contextmanager
from copy import deepcopy
import time


class CompanionTasks:
    def __init__(self, window, notify, enabled, clock=time.monotonic):
        self.window, self.notify, self.enabled, self.clock = window, notify, enabled, clock
        self.internal = 0
        self.generation = 0
        self.last_result = None
        self.reset()

    def reset(self):
        self.kind = None
        self.route = ()
        self.index = 0
        self.state = "IDLE"
        self.question = None
        self.reason = ""
        self.checkpoint = None
        self.repeat, self.loop = 1, False
        self.auto_retries = 0
        self.map_key = None
        self.expected_epoch = self.window.phone_map_feed.motion_epoch
        self.owned_localization = False
        self.last_completed = None

    @contextmanager
    def transition(self):
        self.internal += 1
        try:
            yield
        finally:
            self.internal -= 1
            self.expected_epoch = self.window.phone_map_feed.motion_epoch

    def key(self):
        return (self.window.map_manager.current_map_path,
                self.window.phone_map_feed._plan_revision())

    @property
    def active(self):
        return self.kind is not None

    def cancel(self):
        if self.internal:
            return
        self.generation += 1
        if self.owned_localization:
            self.window._cancel_saved_localization()
        self.reset()

    def stop(self):
        self.cancel()
        with self.transition():
            self.window.set_manual_mode()
        return "Stopped. The remaining task is cancelled."

    def stop_localization(self):
        localizing = self.window.localization_process_active
        if localizing:
            self.window._cancel_saved_localization()
        self.owned_localization = False
        awaiting = self.question and self.question[0] == "localize"
        if self.state == "LOCALIZING" or awaiting:
            self.question = None
            self.state = "PAUSED"
            return "Localization paused. Your unfinished task is still saved."
        return "Localization stopped." if localizing else "There’s no localization request running."

    def _check(self):
        window = self.window
        if not self.enabled():
            raise PermissionError("Enable phone voice driving before carrying out tasks.")
        if window.current_mode == "MAPPING":
            raise PermissionError("Finish mapping before starting an assistant task.")
        if self.active and self.map_key != self.key():
            self.stop()
            raise PermissionError("The saved map or its task settings changed. Please give me a new task.")
        if not window.map_manager.has_map_file:
            raise PermissionError("Open a saved map first.")
        if window.communication is None or not window.communication.is_connected():
            raise PermissionError("Connect the robot first.")
        if window.manual_controller is None or window.manual_controller.emergency_stopped:
            raise PermissionError("Reset the emergency stop before continuing.")
        if window.phone_manual_drive.gesture is not None:
            raise PermissionError("Release the phone joystick first.")
        manual = window.manual_controller
        if any((manual.forward_pressed, manual.reverse_pressed, manual.left_pressed,
                manual.right_pressed, manual.current_linear_velocity, manual.current_angular_velocity)):
            raise PermissionError("Release the manual driving controls first.")
        if (window._direct_goal or {}).get("battery_return") or window.home_navigation_active:
            raise PermissionError("I’m returning Home for charging. Stop that return explicitly first.")

    def request(self, route=(), *, mission=False, repeat=1, loop=False, localize=False):
        # Validate a replacement before disturbing the existing task.
        self._check()
        window = self.window
        if route:
            window.phone_map_feed.validate_voice_route(route)
        if mission:
            window.phone_map_feed.validate_voice_mission()
        with self.transition():
            window.set_manual_mode()
        self.cancel()
        self.kind = "localize" if localize else "mission" if mission else "route"
        self.route = tuple(route)
        self.repeat, self.loop = repeat, loop
        self.map_key = self.key()
        self.expected_epoch = window.phone_map_feed.motion_epoch
        if localize:
            return self._localize()
        if not window.localization_active:
            return self._ask("localize", "I’m not localized yet. Shall I localize and continue your task?")
        return self._start()

    def _ask(self, action, text):
        self.question = (action, self.clock() + 90, self.generation)
        self.state = "AWAITING_REPLY"
        return text

    def answer(self, action):
        self._check()
        if action in ("confirm", "decline"):
            if (self.question is None or self.clock() > self.question[1]
                    or self.question[2] != self.generation):
                self.question = None
                return "I don’t have a current question waiting for yes or no. You can ask me to retry or cancel."
            pending = self.question[0]
            self.question = None
            if action == "decline":
                self.state = "PAUSED"
                return "Okay, I’ll wait here. Your unfinished task is still saved."
            return self._localize() if pending == "localize" else self._start()
        self.question = None
        if not self.active:
            return "There’s no unfinished task to resume."
        if action == "wait":
            if self.kind == "mission" and self.window.mission_manager.active:
                self.checkpoint = deepcopy(self.window.mission_manager.__dict__)
                if self.checkpoint["state"] == "WAITING":
                    self.checkpoint["_assistant_wait_remaining"] = max(
                        0, self.checkpoint["wait_until"] - self.window.mission_manager.clock())
            if self.owned_localization:
                self.window._cancel_saved_localization()
                self.owned_localization = False
            with self.transition():
                self.window.set_manual_mode()
            self.state = "PAUSED"
            return "I’ll wait here. Ask me to continue when you’re ready."
        if action == "skip":
            if self.kind == "localize":
                return "There’s no travel stop to skip."
            if self.kind == "mission":
                return self._skip_mission()
            if self.owned_localization:
                self.window._cancel_saved_localization()
                self.owned_localization = False
            with self.transition():
                self.window.set_manual_mode()
            self.index += 1
            self.auto_retries = 0
            return self._start()
        if action == "retry":
            if self.kind == "localize" or not self.window.localization_active:
                return self._localize()
            return self._start()
        raise ValueError("Unknown task decision.")

    def _localize(self):
        self._check()
        window = self.window
        if window.localization_process_active:
            # Keep ownership when this is the same worker we already started.
            pass
        else:
            with self.transition():
                window.set_manual_mode()
                window.localize_robot()
            self.owned_localization = bool(window.localization_process_active)
        if not window.localization_process_active:
            self.reason = window.statusBar().currentMessage()
            return self._ask("localize", "Localization could not start. " + self.reason + " Shall I retry?")
        self.localization_id = window.localization_request_id
        self.localization_deadline = self.clock() + 65
        self.state = "LOCALIZING"
        return "Holding still while I find my place on the map."

    def localize_task(self):
        if not self.active:
            return self.request(localize=True)
        self._check()
        if self.kind == "mission" and self.window.mission_manager.active:
            self.checkpoint = deepcopy(self.window.mission_manager.__dict__)
            if self.checkpoint["state"] == "WAITING":
                self.checkpoint["_assistant_wait_remaining"] = max(
                    0, self.checkpoint["wait_until"] - self.window.mission_manager.clock())
        with self.transition():
            self.window.set_manual_mode()
        return self._localize()

    def _start(self):
        self._check()
        self.question = None
        if not self.window.localization_active:
            return self._ask("localize", "I need localization before continuing. Shall I localize and resume?")
        if self.kind == "localize":
            self.reset()
            return "Localization is verified. Ready for our next adventure."
        if self.kind == "route" and self.index >= len(self.route):
            self.last_result = dict(kind="route", map_path=self.map_key[0],
                completed=["Home" if target == "home" else
                           self.window.phone_map_feed._waypoint(target)["name"] for target in self.route])
            self.reset()
            return "All requested stops are complete. What shall we do next?"
        self.state = "MOVING"
        try:
            with self.transition():
                if self.kind == "mission":
                    if self.checkpoint is None:
                        self.window.phone_map_feed.start_voice_mission(self.repeat, self.loop)
                    else:
                        self.window.phone_map_feed.resume_voice_mission(self.checkpoint)
                else:
                    self.window.phone_map_feed.start_voice_destination(self.route[self.index])
        except (PermissionError, ValueError) as error:
            self.state = "PAUSED"
            self.reason = str(error)
            return self._ask("retry", "I couldn’t start. " + str(error) + " Shall I try again?")
        self.reason = ""
        if self.kind == "mission":
            return "Mission started. Little wheels, big plans."
        target = self.route[self.index]
        name = "Home" if target == "home" else self.window.phone_map_feed._waypoint(target)["name"]
        return f"I’m planning a route to {name}."

    def reached(self):
        if not self.active or self.kind != "route" or self.state != "MOVING":
            return
        self.last_completed = self.route[self.index]
        with self.transition():
            self.window.set_manual_mode()
        self.index += 1
        self.auto_retries = 0
        self.state = "NEXT"
        # The next Qt task tick starts the next stop after this arrival callback finishes.

    def mission_finished(self):
        if self.kind != "mission":
            return
        self.last_result = dict(kind="mission", map_path=self.map_key[0],
                                cycles=self.window.mission_manager.completed_cycles)
        with self.transition():
            self.window.set_manual_mode()
        self.reset()
        self.notify("Mission complete. What shall we tackle next?")

    def failed(self, reason, *, planning=False):
        if not self.active:
            return False
        if self.kind == "mission" and self.window.mission_manager.active:
            self.checkpoint = deepcopy(self.window.mission_manager.__dict__)
        with self.transition():
            self.window.set_manual_mode()
        self.reason = str(reason)
        self.failure_scan = self._scan_id()
        if planning and self.auto_retries == 0:
            self.retry_at = self.clock() + 1.5
            self.retry_until = self.clock() + 3.5
            self.state = "RETRY_PENDING"
            self.notify("Planning paused. I’ll check a fresh scan for one more attempt.")
        else:
            self.notify(self._ask("retry", f"I’ve stopped. {self.reason} Shall I try again?"))
        return True

    def _scan_id(self):
        if self.window.communication is None or not self.window.communication.is_connected():
            return None
        scan = self.window.communication.lidar_processor.get_completed_scan()
        if scan is None or not 0 <= self.clock() - scan.end_time <= .5:
            return None
        return scan.scan_id

    def _skip_mission(self):
        if self.window.mission_manager.active:
            self.checkpoint = deepcopy(self.window.mission_manager.__dict__)
        if self.checkpoint is None:
            return "Pause the current mission before skipping a failed stop."
        manager = self.window.mission_manager
        with self.transition():
            self.window.set_manual_mode()
            manager.__dict__.update(deepcopy(self.checkpoint))
            manager.state = "WAITING"
            manager.wait_until = manager.clock()
            event = manager.tick()
            if event and event[0] in ("finished", "finished_home"):
                self.reset()
                return "The mission’s remaining stops are complete. What next?"
            self.checkpoint = deepcopy(manager.__dict__)
            self.checkpoint["state"] = "NAVIGATING"
            self.window.set_manual_mode()
        return self._start()

    def tick(self):
        if not self.active:
            return
        if self.map_key != self.key() or not self.enabled():
            self.stop()
            return
        if self.window.phone_map_feed.motion_epoch != self.expected_epoch:
            self.cancel()
            return
        if self.state == "MOVING" and (
                self.window.communication is None
                or not self.window.communication.is_connected()
                or not self.window.localization_active):
            self.failed("Localization or the robot connection is unavailable.")
            return
        if self.question and self.clock() > self.question[1]:
            self.question = None
            self.state = "PAUSED"
        if self.state == "LOCALIZING":
            window = self.window
            if window.localization_request_id != self.localization_id:
                self.owned_localization = False
                self.notify(self._ask("localize", "Localization was rejected or replaced. Shall I try again?"))
            elif not window.localization_process_active:
                self.owned_localization = False
                if window.localization_active:
                    self.state = "NEXT"
                else:
                    self.notify(self._ask("localize", "I couldn’t verify my position. Shall I try localization again?"))
            elif self.clock() >= self.localization_deadline:
                if self.owned_localization:
                    window._cancel_saved_localization()
                self.owned_localization = False
                self.notify(self._ask("localize", "Localization timed out. Shall I retry?"))
        elif self.state == "NEXT":
            try:
                self.notify(self._start())
            except (PermissionError, ValueError) as error:
                self.state = "PAUSED"
                self.notify(str(error))
        elif self.state == "RETRY_PENDING" and self.clock() >= self.retry_at:
            scan_id = self._scan_id()
            if scan_id is not None and scan_id != self.failure_scan:
                self.auto_retries += 1
                try:
                    self.notify(self._start())
                except (PermissionError, ValueError) as error:
                    self.notify(self._ask("retry", str(error) + " Shall I retry?"))
            elif self.clock() >= self.retry_until:
                self.notify(self._ask("retry", f"{self.reason} Shall I try again?"))

    def snapshot(self):
        manager = self.window.mission_manager
        completed_cycles = (self.checkpoint.get("completed_cycles", 0)
                            if self.checkpoint and not manager.active else manager.completed_cycles)
        return dict(kind=self.kind, state=self.state, remaining=list(self.route[self.index:]),
                    completed=list(self.route[:self.index]), failure=self.reason,
                    question=self.question[0] if self.question else None,
                    mission_cycles=self.repeat, completed_cycles=completed_cycles,
                    last_completed_task=deepcopy(self.last_result), loop=self.loop)
