#!/usr/bin/env python3
"""订阅 RobotCup 任务指令，按配置执行导航和运控步骤。"""

from collections import OrderedDict, deque
from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue
import re
import sys
import threading
import time
import unicodedata

sys.path.append(str(Path(__file__).resolve().parents[1]))
import dds_options
from example_runtime import load_sdk, stop_event, wait_for

TASK_FIELDS = ("action", "object", "location")
POSE_NAV_API = 1806
RPC_RESPONSE_TIMEOUT = 3104
MAX_MESSAGE_SIZE = 65536
MAX_TASKS = 32


def text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty string")
    return value.strip()


def keyword(value, name):
    return unicodedata.normalize("NFKC", text(value, name)).casefold()


def dds_topic(value):
    topic = text(value, "topic")
    if re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", topic):
        return "rt" + topic
    if not re.fullmatch(r"rt/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", topic):
        raise ValueError(f"invalid ROS or DDS topic: {topic}")
    return topic


def arm_name(value):
    name = text(value, "arm")
    if name not in ("left", "right"):
        raise ValueError("arm must be left or right")
    return name




def number(value, name, limit):
    if type(value) not in (int, float) or not -limit <= value <= limit:
        raise ValueError(f"{name} must be a finite number in {-limit}..{limit}")
    return float(value)


@dataclass(frozen=True)
class Waypoint:
    scene_id: str
    navigation_model: str
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Step:
    kind: str
    target: str = ""
    return_model: str | None = None
    grasp_model: str | None = None
    arm: str | None = None


@dataclass(frozen=True)
class Rule:
    match: dict
    steps: tuple[Step, ...]


@dataclass(frozen=True)
class SortSkill:
    placement: str
    arm: str


@dataclass(frozen=True)
class TableSort:
    arm_by_object: dict[str, str]
    handoff_placement: str


@dataclass
class Inventory:
    ready: bool = False
    remaining: deque = field(default_factory=deque)
    check: tuple[str, int] | None = None

    def clear(self):
        self.ready = False
        self.remaining.clear()
        self.check = None


@dataclass(frozen=True)
class Config:
    instruction_topic: str
    navigation_result_topic: str
    execute: bool
    rpc_timeout: float
    navigation_timeout: float
    action_timeout: float
    detection_timeout: float
    grasp_timeout: float
    place_timeout: float
    waypoints: dict
    placements: dict
    rules: tuple[Rule, ...]
    sort_models: dict[str, Step]
    sort_skills: dict[str, SortSkill]
    table_sort: TableSort | None
    receive_instruction: bool
    completion_voice: str | None
    startup_steps: tuple[Step, ...] = ()

    @property
    def needs_navigation(self):
        return any(step.kind == "navigate" for rule in self.rules for step in rule.steps)

def place_payload(spec, name):
    if not isinstance(spec, dict) or set(spec) - {"position", "orientation", "hold_sec", "frame_id"}:
        raise ValueError(f"{name} placement fields must be position, orientation, hold_sec or frame_id")
    position = spec["position"]
    if isinstance(position, list) and len(position) == 3:
        position = [number(coordinate, f"{name}.position", 1e6) for coordinate in position]
    elif position is not None:
        raise ValueError(f"{name}.position requires three coordinates [x, y, z]")
    payload = {"position": position}
    if "orientation" in spec:
        orientation = spec["orientation"]
        if not isinstance(orientation, list) or len(orientation) != 4:
            raise ValueError(f"{name}.orientation must be [qx, qy, qz, qw]")
        orientation = [number(component, f"{name}.orientation", 1.0) for component in orientation]
        if not any(orientation):
            raise ValueError(f"{name}.orientation must not be the zero quaternion")
        payload["orientation"] = orientation
    if "hold_sec" in spec:
        hold = number(spec["hold_sec"], f"{name}.hold_sec", sys.float_info.max)
        if hold < 0:
            raise ValueError(f"{name}.hold_sec must be nonnegative")
        payload["hold_sec"] = hold
    if "frame_id" in spec:
        payload["frame_id"] = text(spec["frame_id"], f"{name}.frame_id")
    return payload


def load_config(path):
    root = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(root, dict):
        raise ValueError("config must be a JSON object")
    execute = root.get("execute", False)
    if type(execute) is not bool:
        raise ValueError("execute must be true or false")
    default_arm = root.get("arm", "right")
    if default_arm != "both":
        default_arm = arm_name(default_arm)
    receive_instruction = root.get("receive_instruction", True)
    if type(receive_instruction) is not bool:
        raise ValueError("receive_instruction must be true or false")
    voice = root.get("completion_voice")
    if voice is not None:
        voice = text(voice, "completion_voice")

    def site_value(value, name):
        value = text(value, name)
        if execute and value.startswith("REPLACE_WITH_"):
            raise ValueError(f"{name}: fill in the site value before enabling execution")
        return value

    topics = root.get("topics", {})
    if not isinstance(topics, dict):
        raise ValueError("topics must be a JSON object")
    instruction = dds_topic(topics["instruction"]) if receive_instruction or "instruction" in topics else ""
    result = dds_topic(topics.get("navigation_result", "/rpc/slam/response"))
    if instruction == result:
        raise ValueError("instruction and navigation result topics must be distinct")

    waypoints = {}
    for name, spec in root.get("waypoints", {}).items():
        values = tuple(number(spec[field], f"{name}.{field}", limit)
                       for field, limit in (("x", 1e6), ("y", 1e6), ("yaw", math.pi)))
        waypoints[name] = Waypoint(site_value(spec["scene_id"], f"{name}.scene_id"),
                                   site_value(spec["navigation_model"], f"{name}.navigation_model"), *values)

    placements = {name: place_payload(spec, name)
                  for name, spec in root.get("placements", {}).items()}

    def placement(value):
        name = text(value, "placement")
        if name not in placements:
            raise ValueError(f"unknown placement: {name}")
        return name

    table_sort = None
    if "table_sort" in root:
        table = root["table_sort"]
        by_object = {}
        bins = table["bins"]
        if not isinstance(bins, dict) or bins.keys() != {"left", "right"}:
            raise ValueError("table_sort.bins must contain left and right")
        for arm, objects in bins.items():
            if not isinstance(objects, list):
                raise ValueError(f"{arm}: object classes must be an array")
            for object_type in objects:
                key = keyword(object_type, "object")
                if key in by_object:
                    raise ValueError(f"duplicate class across bins: {object_type}")
                by_object[key] = arm
        table_sort = TableSort(by_object, placement(table["handoff_placement"]))

    def grasp_step(spec):
        model = site_value(spec["model"], "grasp.model") if "model" in spec else None
        return Step("grasp", site_value(spec["object"], "object"), grasp_model=model,
                    arm=arm_name(spec.get("arm", default_arm)))

    rules = []
    for entry in root["rules"]:
        filters = entry["match"]
        if not isinstance(filters, dict) or "action" not in filters or filters.keys() - set(TASK_FIELDS):
            raise ValueError("match must contain action and may contain object or location")
        match = {}
        for field, value in filters.items():
            aliases = value if isinstance(value, list) else [value]
            if not aliases:
                raise ValueError(f"match.{field} requires at least one keyword")
            match[field] = frozenset(None if alias is None and field != "action" else keyword(alias, field)
                                     for alias in aliases)
        for rule in rules:
            if len(rule.match) == len(match) and all(
                    rule.match[field] & match[field] for field in rule.match.keys() & match.keys()):
                raise ValueError(f"ambiguous keyword rules: {filters}")

        steps = []
        for spec in entry["steps"]:
            kind = spec["type"]
            if kind == "navigate" and spec.keys() == {"type", "waypoint"}:
                target = text(spec["waypoint"], "waypoint")
                if target not in waypoints:
                    raise ValueError(f"unknown waypoint: {target}")
                steps.append(Step(kind, target))
            elif kind == "model" and spec.keys() <= {"type", "model", "return_model"}:
                model = site_value(spec["model"], "model")
                return_model = site_value(spec["return_model"], "return_model") if "return_model" in spec else None
                if return_model == model:
                    raise ValueError("return_model must differ from model")
                steps.append(Step(kind, model, return_model))
            elif kind == "grasp" and spec.keys() <= {"type", "object", "model", "arm"}:
                steps.append(grasp_step(spec))
            elif kind == "place" and spec.keys() <= {"type", "placement", "arm"}:
                steps.append(Step(kind, placement(spec["placement"]), arm=arm_name(spec.get("arm", default_arm))))
            elif kind in ("detect", "identify", "sort", "organize_table") and spec.keys() == {"type"}:
                if kind == "organize_table" and table_sort is None:
                    raise ValueError("organize_table requires table_sort")
                steps.append(Step(kind))
            else:
                raise ValueError("invalid step: use navigate, model, detect, identify, grasp, place, sort or organize_table")
        if not steps:
            raise ValueError("a rule requires one or more steps")
        rules.append(Rule(match, tuple(steps)))
    if not rules:
        raise ValueError("config must contain at least one rule")

    sort_models = {}
    for name, spec in root.get("sort_models", {}).items():
        target = keyword(name, "detected class")
        if target in sort_models:
            raise ValueError(f"duplicate detected class: {name}")
        model = site_value(spec["model"], f"{name}.model")
        return_model = site_value(spec["return_model"], f"{name}.return_model")
        if return_model == model:
            raise ValueError(f"{name}: return_model must differ from model")
        sort_models[target] = Step("model", model, return_model)

    sort_skills = {}
    for name, spec in root.get("sort_skills", {}).items():
        target = keyword(name, "detected class")
        if target in sort_skills or not {"placement"} <= spec.keys() <= {"object", "placement", "arm"}:
            raise ValueError(f"invalid or duplicate sorting skill: {name}")
        sort_skills[target] = SortSkill(placement(spec["placement"]), arm_name(spec.get("arm", default_arm)))
    if sort_skills and sort_models:
        raise ValueError("sort_skills and sort_models cannot be used together")
    if not (sort_skills or sort_models) and any(step.kind == "sort" for rule in rules for step in rule.steps):
        raise ValueError("sort requires sort_skills or sort_models")

    timeouts = []
    for key, default, ceiling in (("rpc_timeout_s", 3, 30), ("navigation_timeout_s", 120, 3600),
                                  ("action_timeout_s", 30, 600), ("detection_timeout_s", 10, 60),
                                  ("grasp_timeout_s", 60, 900), ("place_timeout_s", 30, 900)):
        value = number(root.get(key, default), key, ceiling)
        if value <= 0:
            raise ValueError(f"{key} must be positive")
        timeouts.append(value)
    config = Config(instruction, result, execute,
                    *timeouts, waypoints, placements, tuple(rules), sort_models,
                    sort_skills, table_sort, receive_instruction, voice)
    if "startup_tasks" in root or not receive_instruction:
        _, steps = resolve_tasks({"tasks": root["startup_tasks"]}, config)
        validate_order(steps, False)
        config = replace(config, startup_steps=tuple(steps))
    return config


def resolve_tasks(payload, config):
    if not isinstance(payload, dict):
        raise ValueError("instruction must be a JSON object")
    if "event_type" in payload:
        if payload["event_type"] != "task_command":
            return None
        event_id = text(payload.get("event_id"), "event_id")
        instruct = payload.get("instruct")
        tasks = instruct.get("tasks") if isinstance(instruct, dict) else None
    else:
        event_id = text(payload["event_id"], "event_id") if "event_id" in payload else None
        tasks = payload.get("tasks")
    if event_id is not None and len(event_id.encode("utf-8")) > 128:
        raise ValueError("event_id exceeds 128 bytes")
    if not isinstance(tasks, list) or not 1 <= len(tasks) <= MAX_TASKS:
        raise ValueError(f"tasks must contain 1..{MAX_TASKS} task objects")

    steps = []
    for index, task in enumerate(tasks, start=1):
        if not isinstance(task, dict):
            raise ValueError(f"task {index} must be a JSON object")
        fields = {"action": keyword(task.get("action"), "action")}
        for field in ("object", "location"):
            value = task.get(field)
            fields[field] = None if value is None else keyword(value, field)
        matches = [r for r in config.rules if all(fields[k] in aliases for k, aliases in r.match.items())]
        if not matches:
            raise ValueError(f"task {index} has no matching rule: {fields}")
        for step in max(matches, key=lambda r: len(r.match)).steps:
            if step.kind == "grasp" and step.target == "match":
                if fields["object"] is None:
                    raise ValueError(f"task {index}: grasp requires an object from the instruction")
                step = replace(step, target=fields["object"])
            if config.execute:
                validate_step_placements(step, config)
            steps.append(step)
    return event_id, steps


def validate_step_placements(step, config):
    if step.kind == "place":
        names = (step.target,)
    elif step.kind == "organize_table":
        names = (config.table_sort.handoff_placement,)
    elif step.kind == "sort":
        names = (skill.placement for skill in config.sort_skills.values())
    else:
        return
    for name in names:
        if config.placements[name]["position"] is None:
            raise ValueError(f"{name}.position requires three coordinates [x, y, z]")


def validate_order(steps, has_inventory):
    for step in steps:
        if step.kind == "identify":
            has_inventory = True
        elif step.kind == "sort":
            if not has_inventory:
                raise ValueError("no sorting inventory; execute identify first")
            has_inventory = False


SKILL_SUCCESS = 0
SKILL_UNREACHABLE = -1
SKILL_FAILED = -2


class RobotActions:
    def __init__(self, sdk, config, stopped):
        self.sdk = sdk
        self.config = config
        self.stopped = stopped
        self.loco = sdk.LocoClient()
        self.loco.Init()
        self.loco.SetTimeout(config.rpc_timeout)
        self.slam = None
        self.results = None
        self.hand = sdk.HandSkillClient()
        self._results = OrderedDict()
        self._lock = threading.Lock()
        try:
            if config.needs_navigation:
                self.slam = sdk.SlamClient()
                self.slam.Init()
                self.slam.SetTimeout(config.rpc_timeout)
                self.results = sdk.ChannelSubscriber_Response_(config.navigation_result_topic)
                self.results.InitChannel(self._on_navigation_result, queue_len=64)
        except Exception:
            self.close()
            raise

    def close(self):
        if self.results is not None:
            self.results.CloseChannel()
            self.results = None

    def _request_grasp(self, object_type, arm):
        if self.stopped.is_set():
            raise RuntimeError("stopped")
        if keyword(object_type, "object") == "stop":
            raise ValueError("stop is reserved for skill cancellation")
        timeout = self.config.grasp_timeout
        self._prepare_skill_rpc(timeout)
        return self.hand.Grasp(arm, object_type, timeout)

    def grasp(self, object_type, arm, model=None):
        if model is not None and self._robot_model() != model:
            self.model(model, None)
        code, data = self._request_grasp(object_type, arm)
        if code != SKILL_SUCCESS:
            raise RuntimeError(f"grasp {arm} failed: {code} {data}")

    def place(self, placement, arm):
        self._place_target(self.config.placements[placement], arm)

    def _place_target(self, target, arm):
        if self.stopped.is_set():
            raise RuntimeError("stopped")
        timeout = self.config.place_timeout
        self._prepare_skill_rpc(timeout)
        code, data = self.hand.Place(arm, target, timeout)
        if code != SKILL_SUCCESS:
            raise RuntimeError(f"place {arm} failed: {code} {data}")

    def _on_navigation_result(self, msg):
        identity = msg.header_.identity_
        if identity.api_id_ != POSE_NAV_API:
            return
        try:
            result = json.loads(msg.data_)
            code = result.get("success")
            if type(code) is bool:
                code = 1 if code else 2
            if type(code) is not int or code not in (1, 2):
                return
        except (ValueError, AttributeError):
            return
        with self._lock:
            self._results[str(identity.id_)] = (code, result.get("message", ""))
            if len(self._results) > 64:
                self._results.popitem(last=False)

    def _wait(self, predicate, timeout, label):
        if not wait_for(predicate, timeout, self.stopped, poll_interval=0.1):
            raise RuntimeError("stopped" if self.stopped.is_set() else f"{label} timed out")

    def _read_status(self, query):
        # The first read can time out just after DDS discovery. Retry read-only RPCs once.
        result = query()
        code = result[0] if isinstance(result, tuple) else result
        if code == RPC_RESPONSE_TIMEOUT and not self.stopped.is_set():
            return query()
        return result

    def _robot_model(self):
        state = self.sdk.LocoState()
        code = self._read_status(lambda: self.loco.GetRobotState(state))
        if code != 0:
            raise RuntimeError(f"GetRobotState failed: {code}")
        if state.faultActive:
            raise RuntimeError(f"robot fault: {state.faultReason}")
        return state.activeModel

    def navigate(self, name):
        waypoint = self.config.waypoints[name]
        self._wait(lambda: self.results.GetMatchedPublisherCount() > 0,
                   self.config.rpc_timeout, "navigation result topic discovery")
        code, state, scene = self._read_status(lambda: self.slam.GetState(include_scene=True))
        if code not in (0, 1) or state != "NAV_READY" or scene != waypoint.scene_id:
            raise RuntimeError(f"{name}: expected NAV_READY on scene {waypoint.scene_id}, got {state} ({scene}), code={code}")
        if self._robot_model() != waypoint.navigation_model:
            raise RuntimeError(f"{name}: expected navigation model {waypoint.navigation_model}")
        target = self.sdk.NavPose()
        target.position.x = waypoint.x
        target.position.y = waypoint.y
        target.euler.y = waypoint.yaw
        if self.stopped.is_set():
            raise RuntimeError("stopped")
        with self._lock:
            self._results.clear()
        code, raw = self.slam.PoseNav(False, target)
        if code == 1:
            return
        if code != 0:
            raise RuntimeError(f"PoseNav failed: {code} {raw}")

        terminal = None
        try:
            response = json.loads(raw)
            request_id = text(response.get("request_id") if isinstance(response, dict) else None, "request_id")

            def take_result():
                nonlocal terminal
                with self._lock:
                    terminal = self._results.pop(request_id, None)
                return terminal is not None

            self._wait(take_result, self.config.navigation_timeout, f"navigation to {name}")
            if terminal[0] != 1:
                raise RuntimeError(f"navigation to {name} failed: {terminal[1]}")
        finally:
            if terminal is None:
                try:
                    cancel_code, _ = self.slam.CancelNav()
                    emit("navigation_cancel", waypoint=name, code=cancel_code)
                except Exception as error:
                    emit("navigation_cancel_failed", waypoint=name, error=str(error))

    def _prepare_skill_rpc(self, timeout):
        self.hand.SetTimeout(timeout + self.config.rpc_timeout + 1)

    def detect(self):
        if self.stopped.is_set():
            raise RuntimeError("stopped")
        timeout = self.config.detection_timeout
        self._prepare_skill_rpc(timeout)
        return self.hand.DetectObjects(timeout)

    def organize_table(self, event_id):
        table = self.config.table_sort
        objects = self.detect()
        placed = 0
        for item in objects:
            key = keyword(item.name, "detected class")
            arm = table.arm_by_object.get(key)
            if arm is None:
                continue
            emit("table_item", event_id=event_id, object=item.name, bin=arm, arm=arm)
            outcome, _ = self._request_grasp(item.name, arm)
            if outcome == SKILL_UNREACHABLE:
                alternate = "right" if arm == "left" else "left"
                emit("table_handoff", event_id=event_id, object=item.name,
                     arm=alternate, placement=table.handoff_placement)
                self.grasp(item.name, alternate)
                self.place(table.handoff_placement, alternate)
                if self._count(self.detect(), key) != 1:
                    raise RuntimeError(f"cannot uniquely identify the transferred object: {item.name}")
                self.grasp(item.name, arm)
            elif outcome != SKILL_SUCCESS:
                raise RuntimeError(f"table grasp failed: {item.name}, result {outcome}")
            self._place_target({"use_default": True}, arm)
            placed += 1
        emit("table_organized", event_id=event_id, detected=len(objects), placed=placed)

    def sort(self, inventory, event_id):
        skills = self.config.sort_skills
        if not skills:
            self.sort_models(inventory.remaining, event_id)
            return
        missing = sorted({item.name for item in inventory.remaining
                          if keyword(item.name, "detected class") not in skills})
        if missing:
            raise ValueError(f"sorting skills missing for: {', '.join(missing)}")
        visible = self.detect()
        self._verify_sort(inventory, visible, event_id)
        while inventory.remaining:
            item = inventory.remaining[0]
            key = keyword(item.name, "detected class")
            count = self._count(visible, key)
            if count == 0:
                raise RuntimeError(f"sorting station did not detect required object: {item.name}")
            skill = skills[key]
            emit("sort_item", event_id=event_id, name=item.name,
                 object=item.name, placement=skill.placement, arm=skill.arm)
            self.grasp(item.name, skill.arm)
            self.place(skill.placement, skill.arm)
            # Keep the verification pending if the camera cannot confirm this transfer.
            inventory.check = (key, count - 1)
            inventory.remaining.popleft()
            visible = self.detect()
            self._verify_sort(inventory, visible, event_id)

    @staticmethod
    def _count(visible, category):
        return sum(keyword(item.name, "detected class") == category for item in visible)

    def _verify_sort(self, inventory, visible, event_id):
        if inventory.check is None:
            return
        category, max_remaining = inventory.check
        remaining = self._count(visible, category)
        if remaining > max_remaining:
            raise RuntimeError(f"sorting check failed: visible count did not decrease for {category}")
        emit("sort_verified", event_id=event_id, object=category, visible_count=remaining)
        inventory.check = None

    def sort_models(self, detections, event_id):
        models = self.config.sort_models
        items = [(item, keyword(item.name, "detected class")) for item in detections]
        unknown = sorted({item.name for item, key in items if key not in models})
        if unknown:
            raise ValueError(f"sorting models missing for: {', '.join(unknown)}")
        for item, key in items:
            if self.stopped.is_set():
                raise RuntimeError("stopped")
            action = models[key]
            emit("sort_item", event_id=event_id, name=item.name, child_frame_id=item.child_frame_id,
                 model=action.target)
            self.model(action.target, action.return_model)

    def model(self, name, return_model):
        self._robot_model()
        if self.stopped.is_set():
            raise RuntimeError("stopped")
        code = self.loco.SetModel(name)
        if code != 0:
            raise RuntimeError(f"SetModel({name}) failed: {code} {self.loco.GetLastErrorMessage()}")
        self._wait(lambda: self._robot_model() == name, self.config.action_timeout, f"model {name}")
        if return_model is not None:
            if self.stopped.is_set():
                raise RuntimeError("stopped")
            code = self.loco.FinishLoop()
            if code != 0:
                raise RuntimeError(f"FinishLoop({name}) failed: {code}")
            self._wait(lambda: self._robot_model() == return_model,
                       self.config.action_timeout, f"return to model {return_model}")

    def announce(self, event_id):
        if self.config.completion_voice is None or self.stopped.is_set():
            return
        try:
            audio = self.sdk.AudioRkClient()
            audio.Init()
            audio.SetTimeout(self.config.rpc_timeout)
            code, result = audio.PublishRequest(3, self.config.completion_voice, 100, False)
            if code != 0 or not result.success:
                raise RuntimeError(f"audio_rk request failed: {code} {result.message}")
            emit("completion_voice_accepted", event_id=event_id)
        except (RuntimeError, ValueError) as error:
            emit("completion_voice_failed", event_id=event_id, error=str(error))


def emit(status, **fields):
    print(json.dumps(dict(status=status, **fields), ensure_ascii=False), flush=True)


def run_plan(steps, event_id, actions, stopped, inventory, *, announce=True):
    validate_order(steps, inventory.ready)
    for index, step in enumerate(steps, start=1):
        if stopped.is_set():
            raise RuntimeError("stopped")
        fields = dict(event_id=event_id, index=index, type=step.kind, target=step.target)
        if step.arm is not None:
            fields["arm"] = step.arm
        emit("step", **fields)
        if actions is None:
            if step.kind in ("identify", "sort"):
                inventory.ready = step.kind == "identify"
            continue
        if step.kind == "navigate":
            actions.navigate(step.target)
        elif step.kind == "model":
            actions.model(step.target, step.return_model)
        elif step.kind == "grasp":
            actions.grasp(step.target, step.arm, step.grasp_model)
        elif step.kind == "place":
            actions.place(step.target, step.arm)
        elif step.kind == "organize_table":
            actions.organize_table(event_id)
        elif step.kind in ("detect", "identify"):
            if step.kind == "identify":
                inventory.clear()
            detections = actions.detect()
            emit("detected", event_id=event_id,
                 objects=[dict(name=o.name, child_frame_id=o.child_frame_id) for o in detections])
            if not detections:
                raise RuntimeError("no objects detected")
            if step.kind == "identify":
                inventory.remaining.extend(detections)
                inventory.ready = True
        else:
            actions.sort(inventory, event_id)
            inventory.clear()
    if stopped.is_set():
        raise RuntimeError("stopped")
    if actions is not None and announce:
        actions.announce(event_id)
    status = "completed" if actions is not None else "matched"
    emit(status if announce else f"startup_{status}", event_id=event_id, steps=len(steps))


def listen(sdk, config, stopped, actions, inventory):
    inbox = Queue(maxsize=32)
    overflow = threading.Event()

    def receive(sample):
        raw = sample.data_
        if len(raw.encode("utf-8")) > MAX_MESSAGE_SIZE:
            overflow.set()
            return
        try:
            inbox.put_nowait(raw)
        except Full:
            overflow.set()

    seen = OrderedDict()
    subscriber = sdk.ChannelSubscriber_String_(config.instruction_topic)
    try:
        subscriber.InitChannel(receive, queue_len=32)
        emit("subscribed", topic=config.instruction_topic, execute=config.execute)
        while not stopped.is_set():
            if overflow.is_set():
                overflow.clear()
                emit("instruction_dropped", reason="message too large or queue full")
            try:
                raw = inbox.get(timeout=0.2)
            except Empty:
                continue
            event_id = None
            try:
                payload = json.loads(raw)
                received_id = payload.get("event_id") if isinstance(payload, dict) else None
                if isinstance(received_id, str) and 0 < len(received_id) <= 128:
                    event_id = received_id.strip()
                result = resolve_tasks(payload, config)
                if result is None:
                    continue
                event_id, steps = result
                if event_id is not None:
                    if event_id in seen:
                        emit("duplicate", event_id=event_id)
                        continue
                    seen[event_id] = None
                    if len(seen) > 1024:
                        seen.popitem(last=False)
                run_plan(steps, event_id, actions, stopped, inventory)
            except (ValueError, RuntimeError, OSError) as error:
                emit("failed", event_id=event_id, error=str(error))
    finally:
        subscriber.CloseChannel()


def run(sdk, config, stopped):
    actions = RobotActions(sdk, config, stopped) if config.execute else None
    inventory = Inventory()
    try:
        if config.startup_steps:
            emit("startup", steps=len(config.startup_steps))
            run_plan(config.startup_steps, None, actions, stopped, inventory, announce=not config.receive_instruction)
        if config.receive_instruction:
            listen(sdk, config, stopped, actions, inventory)
    finally:
        if actions is not None:
            actions.close()


def main():
    parser = dds_options.parser(__doc__)
    default = Path(__file__).resolve().parents[2] / "examples/config/robotcup_home.json"
    parser.add_argument("--config", type=Path, default=default, help="指定家庭赛或工业赛配置，默认使用家庭赛")
    parser.add_argument("--check", action="store_true", help="校验任务配置后退出")
    args = parser.parse_args()
    try:
        config = load_config(args.config)
        if args.check:
            emit("config_ok", topic=config.instruction_topic, execute=config.execute,
                 rules=len(config.rules), receive_instruction=config.receive_instruction)
            return 0
        stopped = stop_event()
        sdk = None
        if config.receive_instruction or config.execute:
            sdk = load_sdk()
            dds_options.init(sdk, args)
        run(sdk, config, stopped)
        return 0
    except (ValueError, KeyError, TypeError, AttributeError, OSError, ImportError, RuntimeError) as error:
        emit("startup_failed", error=str(error))
        return 1


if __name__ == "__main__":
    sys.exit(main())
