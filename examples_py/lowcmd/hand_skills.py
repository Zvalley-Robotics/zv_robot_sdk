"""查询 IK、物品检测和 TF，执行抓放，控制 Revo2 手指并查询位置。"""

import argparse
import json
import math
from pathlib import Path
import sys
import threading

sys.path.append(str(Path(__file__).resolve().parents[1]))

import dds_options
from example_runtime import load_sdk, stop_event, wait_for


def integer(minimum, maximum):
    def parse(text):
        value = int(text)
        if not minimum <= value <= maximum:
            raise argparse.ArgumentTypeError(f"expected an integer in {minimum}..{maximum}")
        return value
    return parse


def array(text, size, parse):
    values = [parse(value) for value in text.split(",")]
    if len(values) != size or any(not math.isfinite(value) for value in values):
        raise ValueError(f"expected {size} finite comma-separated values")
    return values


def emit(value):
    print(json.dumps(value, ensure_ascii=False), flush=True)


def retry_discovery(send, timeout, stopped):
    """A successful send ends the retry loop."""
    def ready():
        try:
            result.append(send())
            return True
        except RuntimeError as error:
            message = str(error)
            if not message.startswith("no matched subscriber: "):
                raise
            return False

    result = []
    if wait_for(ready, timeout, stopped):
        return result[0]
    if not stopped.is_set():
        raise RuntimeError("DDS discovery timed out")
    return None


def stream_states(zv, args, stopped):
    client = zv.Revo2Client()
    hands = (args.hand,) if args.hand else ("Left", "Right")
    def read():
        states = {}
        for hand in hands:
            try:
                states[hand] = client.GetPositions(getattr(zv.HandSide, hand), args.max_age_ms)
            except RuntimeError:
                pass  # The other hand may already have fresh feedback.
        return states

    stream_positions(read, "Hand feedback timed out", args, stopped)


def monitor_commands(zv, args, stopped):
    lock = threading.Lock()
    positions = {}
    subscriber = zv.ChannelSubscriber_ToolCmd_("rt/robot/tool_control/tool_cmd")

    def receive(frame):
        with lock:
            for target in frame.cmds_:
                name = target.name_
                values = target.tar_pos_
                if (name in ("Left", "Right") and (not args.hand or args.hand == name)
                        and len(values) == 6 and all(0 <= value <= 1000 for value in values)):
                    positions[name] = values

    def read():
        with lock:
            return positions.copy()

    try:
        subscriber.InitChannel(receive, queue_len=32, reliable=False)
        stream_positions(read, "Hand command timed out", args, stopped)
    finally:
        subscriber.CloseChannel()


def stream_positions(read, timeout_error, args, stopped):
    positions = {}

    def ready():
        nonlocal positions
        positions = read()
        return bool(positions)

    emitted = 0
    while not stopped.is_set() and (args.count == 0 or emitted < args.count):
        if args.count == 0:
            positions = read()
        elif not wait_for(ready, args.timeout_ms / 1000, stopped):
            if stopped.is_set():
                return
            raise RuntimeError(timeout_error)
        emit({"hands": positions})
        emitted += 1
        if args.count == 0 or emitted < args.count:
            stopped.wait(args.period_ms / 1000)


def run_skill(zv, args, timeout):
    client = zv.HandSkillClient()
    client.SetTimeout(timeout + 4)
    if args.command == "ik":
        target = zv.HandPose()
        target.position = array(args.position, 3, float)
        target.orientation = array(args.orientation, 4, float)
        result = client.Solve(getattr(zv.HandSide, args.hand), target, args.frame, timeout)
        emit({"code": 0, **{key: getattr(result, key) for key in
             ("reachable", "reused_plan", "error_code", "message", "joint_names", "positions")}})
        return 0

    if args.command == "grasp":
        code, data = client.Grasp(args.hand.lower(), args.object, timeout, args.dispatch_mode)
    elif args.command == "place":
        code, data = client.Place(args.hand.lower(), args.place_target, timeout, args.dispatch_mode)
    elif args.command == "set_positions_rpc":
        if args.preset is not None:
            code, data = client.SetPreset(args.hand.lower(), args.preset)
        else:
            positions = array(args.positions, 6, integer(0, 1000))
            code, data = client.SetPositions(args.hand.lower(), positions)
    else:
        code, data = client.Detect(timeout)
    try:
        result = json.loads(data)
    except ValueError:
        result = {}
    if not isinstance(result, dict):
        result = {}
    result["code"] = code
    if code != 0 and "error" not in result and "message" not in result:
        result["error"] = {-1: "抓取目标不可达", -2: "技能执行失败"}.get(code, "技能 RPC 失败")
    emit(result)
    return 0 if code == 0 else 1


def main():
    parser = dds_options.parser(__doc__)
    parser.add_argument("--command", required=True,
                        choices=("state", "monitor_positions", "set_positions", "set_positions_rpc",
                                 "grasp", "place", "ik", "detect", "tf"), help="执行的手部命令")
    parser.add_argument("--hand", choices=("Left", "Right"), help="选择左手或右手")
    parser.add_argument("--positions", help="Revo2 六路目标位置，逗号分隔的 0～1000 整数")
    parser.add_argument("--preset", choices=("file_open", "five_close", "three_open", "three_close"),
                        help="手型预设，仅适用于 set_positions_rpc，与 --positions 二选一")
    parser.add_argument("--position", help="IK 目标位置 x,y,z，单位为米")
    parser.add_argument("--orientation", help="IK 目标姿态四元数 x,y,z,w")
    parser.add_argument("--frame", default="torso_link", help="IK 目标参考坐标系")
    parser.add_argument("--object", help="要抓取的物品类别，例如 orange")
    parser.add_argument("--dispatch_mode", choices=("cancel_then_send", "force_direct"), default="cancel_then_send",
                        help="抓放发送方式，默认取消并收尾后再发，也可强制直发")
    parser.add_argument("--place_target", help='放置目标 JSON，例如 {"use_default":true}，也可指定坐标、姿态及保持时间')
    parser.add_argument("--target_frame", help="TF 目标参考坐标系")
    parser.add_argument("--source_frame", help="待转换的 TF 源坐标系")
    parser.add_argument("--timeout_ms", type=integer(1, 900000),
                        help="超时毫秒数，默认抓取 60000、放置 30000、检测 5000，其余 3000")
    parser.add_argument("--max_age_ms", type=integer(1, 60000), default=1000, help="数据有效期，单位为毫秒")
    parser.add_argument("--count", type=integer(0, 1000000), default=1, help="适用于 state、monitor_positions，0 表示持续输出")
    parser.add_argument("--period_ms", type=integer(10, 60000), default=200, help="位置输出间隔，单位为毫秒")
    if len(sys.argv) == 1:
        parser.print_help()
        return 0
    args = parser.parse_args()
    if args.timeout_ms is None:
        args.timeout_ms = {"grasp": 60000, "place": 30000, "detect": 5000}.get(args.command, 3000)
    if args.preset is not None and args.command != "set_positions_rpc":
        parser.error("--preset 仅适用于 set_positions_rpc")
    if args.command == "set_positions_rpc" and ((args.preset is None) == (args.positions is None)):
        parser.error("--preset 和 --positions 必须且只能指定一个")
    required = {"set_positions": ("hand", "positions"), "set_positions_rpc": ("hand",),
                "grasp": ("hand", "object"), "place": ("hand", "place_target"),
                "ik": ("hand", "position", "orientation"),
                "tf": ("target_frame", "source_frame")}
    for name in required.get(args.command, ()):
        if not getattr(args, name):
            parser.error(f"missing --{name}")

    stopped = stop_event()
    try:
        zv = load_sdk()
        dds_options.init(zv, args)
        timeout = args.timeout_ms / 1000
        if args.command == "set_positions":
            positions = array(args.positions, 6, integer(0, 1000))
            side, client = getattr(zv.HandSide, args.hand), zv.Revo2Client()
            sent = retry_discovery(lambda: client.SetPositions(side, positions), timeout, stopped)
            if sent is not None:
                emit({"sent": sent})
        elif args.command == "state":
            stream_states(zv, args, stopped)
        elif args.command == "monitor_positions":
            monitor_commands(zv, args, stopped)
        elif args.command == "tf":
            client = zv.HandTransformClient()
            poses = []

            def lookup():
                try:
                    poses.append(client.LookupTransform(args.target_frame, args.source_frame, args.max_age_ms))
                except RuntimeError:
                    return False
                return True

            if wait_for(lookup, timeout, stopped):
                pose = poses[0]
                emit(dict(target_frame=args.target_frame, source_frame=args.source_frame,
                          position=pose.position, orientation=pose.orientation))
            elif not stopped.is_set():
                raise RuntimeError("TF lookup timed out")
        else:
            return run_skill(zv, args, timeout)
    except (ImportError, ValueError, RuntimeError, OSError, argparse.ArgumentTypeError) as error:
        if not stopped.is_set():
            print(error, file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
