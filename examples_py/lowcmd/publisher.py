# Resolve the packaged SDK and this Python example's connection options.
import pathlib as _sdk_pathlib
import sys
sys.path.append(str(_sdk_pathlib.Path(__file__).resolve().parents[1]))

import math
import time

import dds_options
from example_runtime import load_sdk, stop_event, wait_for


def parse_upper_body_positions(positions):
    error = "upper_body_target requires --positions with 14 comma-separated finite joint angles"
    if not positions or positions.endswith(","):
        raise ValueError(error)
    fields = positions.split(",")
    if len(fields) != 14:
        raise ValueError(error)
    angles = []
    for field in fields:
        try:
            angle = float(field)
        except ValueError:
            raise ValueError(error)
        if not math.isfinite(angle):
            raise ValueError(error)
        angles.append(angle)
    return angles


def main():
    parser = dds_options.parser("发布 HeadControl、Twist 或 upper_body_target 的 DDS 消息")
    parser.add_argument("--topic", choices=("head", "velocity", "upper_body_target"), default="head")
    parser.add_argument("--yaw", type=float, default=0)
    parser.add_argument("--pitch", type=float, default=0)
    parser.add_argument("--is_relative", type=int, choices=(0, 1), default=0)
    parser.add_argument("--linear_x", type=float, default=0)
    parser.add_argument("--linear_y", type=float, default=0)
    parser.add_argument("--linear_z", type=float, default=0)
    parser.add_argument("--angular_x", type=float, default=0)
    parser.add_argument("--angular_y", type=float, default=0)
    parser.add_argument("--angular_z", type=float, default=0)
    parser.add_argument("--count", type=int, default=1, help="0 表示持续发布，直到手动停止")
    parser.add_argument("--period_ms", type=int, default=50)
    parser.add_argument(
        "--positions",
        help="14 个逗号分隔的关节角（单位 rad），左臂 7 轴在前、右臂 7 轴在后，"
        "每臂依次为肩 pitch/roll/yaw、肘、腕 yaw/pitch/roll，仅发送一次",
    )
    if len(sys.argv) == 1:
        parser.print_help()
        return 0
    args = parser.parse_args()
    try:
        dds_options.validate(args)
        if not 0 <= args.count <= 1000000 or not 10 <= args.period_ms <= 60000:
            raise ValueError("invalid count or period_ms")
        if args.topic == "upper_body_target":
            if args.count != 1:
                raise ValueError("upper_body_target requires count=1")
            positions = parse_upper_body_positions(args.positions)
        else:
            if args.positions is not None:
                raise ValueError("--positions is only supported with --topic=upper_body_target")
            if args.topic == "head" and args.is_relative and args.count != 1:
                raise ValueError("relative head control requires count=1")
            if not all(abs(v) <= 3.4028234663852886e38 for v in (args.yaw, args.pitch)):
                raise ValueError("head angles must be finite float32 values")
    except (ValueError, OverflowError) as error:
        parser.error(str(error))

    zv = load_sdk(prefer_bundled=True)
    if args.topic == "upper_body_target":
        topic = "rt/robot/t4_balance/upper_body_target"
        message = zv.Float64MultiArray_()
        message.data_ = positions
        publisher = zv.ChannelPublisher_Float64MultiArray_(topic)
    elif args.topic == "head":
        topic = "rt/robot/external/head_control"
        message = zv.HeadControl_()
        message.yaw_ = args.yaw
        message.pitch_ = args.pitch
        message.is_relative_ = bool(args.is_relative)
        publisher = zv.ChannelPublisher_HeadControl_(topic)
    else:
        topic = "rt/cmd_vel"
        message = zv.Twist_()
        linear = zv.Vector3_()
        linear.x_ = args.linear_x
        linear.y_ = args.linear_y
        linear.z_ = args.linear_z
        message.linear_ = linear
        angular = zv.Vector3_()
        angular.x_ = args.angular_x
        angular.y_ = args.angular_y
        angular.z_ = args.angular_z
        message.angular_ = angular
        publisher = zv.ChannelPublisher_Twist_(topic)
    dds_options.init(zv, args)
    publisher.InitChannel()
    stopped = stop_event()
    try:
        if args.topic == "upper_body_target":
            if not wait_for(lambda: publisher.GetMatchedSubscriberCount() > 0, 2, stopped):
                raise RuntimeError("upper_body_target 发布取消或 2 秒内未匹配到订阅端")
            publisher.Write(message)
            print(f"Published {publisher.GetChannelName()} count=1", flush=True)
            time.sleep(0.1)
            return 0
        stopped.wait(0.5)
        sent = 0
        while not stopped.is_set() and (args.count == 0 or sent < args.count):
            publisher.Write(message)
            sent += 1
            print(f"Published {topic} count={sent}", flush=True)
            if args.count == 0 or sent < args.count:
                stopped.wait(args.period_ms / 1000)
        if args.topic == "velocity" and (args.count == 0 or stopped.is_set()):
            publisher.Write(zv.Twist_())
            print("Stopped; sent zero velocity on rt/cmd_vel", flush=True)
        time.sleep(0.1)
    finally:
        publisher.CloseChannel()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
