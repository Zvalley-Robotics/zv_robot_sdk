"""Send one T4 dexterous-hand command and read its correlated state."""

import json
from pathlib import Path
import sys
import threading
import time

sys.path.append(str(Path(__file__).resolve().parents[1]))

import dds_options
from example_runtime import load_sdk, stop_event, wait_for


def parse_targets(text, minimum, maximum):
    targets = [int(value) for value in text.split(",")]
    if len(targets) != 6 or any(not minimum <= value <= maximum for value in targets):
        raise ValueError(f"expected six comma-separated integers in {minimum}..{maximum}")
    return targets


def main():
    parser = dds_options.parser(__doc__)
    parser.add_argument("--command_topic", required=True)
    parser.add_argument("--state_topic", required=True)
    parser.add_argument("--hand", required=True, choices=("Left", "Right"))
    parser.add_argument("--positions", required=True, help="six comma-separated values in 0..1000")
    parser.add_argument("--forces", required=True, help="six comma-separated int16 values")
    parser.add_argument("--durations", required=True, help="six comma-separated uint16 values in milliseconds")
    args = parser.parse_args()
    if not args.command_topic or not args.state_topic or args.command_topic == args.state_topic:
        parser.error("provide distinct nonempty command and state DDS topics")
    try:
        positions = parse_targets(args.positions, 0, 1000)
        forces = parse_targets(args.forces, -32768, 32767)
        durations = parse_targets(args.durations, 0, 65535)
    except ValueError as error:
        parser.error(str(error))

    zv = load_sdk()
    stopped = stop_event()
    received = threading.Event()
    trace_id = time.time_ns()

    def print_state(frame):
        if frame.trace_id_ != trace_id or received.is_set():
            return
        for state in frame.states_:
            if state.name_ == args.hand:
                print(json.dumps({
                    "trace_id": trace_id,
                    "name": state.name_,
                    "enable_state": state.enable_state_,
                    "description": state.description_,
                    "current_force": state.current_force_,
                    "actpos": state.actpos_,
                }, ensure_ascii=False), flush=True)
                received.set()
                break

    dds_options.init(zv, args)
    publisher = zv.ChannelPublisher_ToolCmd_(args.command_topic)
    subscriber = zv.ChannelSubscriber_ToolStates_(args.state_topic)
    try:
        subscriber.InitChannel(print_state, queue_len=5, reliable=False)
        publisher.InitChannel()
        matched = wait_for(
            lambda: publisher.GetMatchedSubscriberCount() and subscriber.GetMatchedPublisherCount(),
            5, stopped,
        )
        if stopped.is_set():
            return 0
        if not matched:
            print("Timed out waiting for the tool DDS endpoints", file=sys.stderr)
            return 1

        target = zv.ToolControl_()
        target.name_ = args.hand
        target.tar_pos_ = positions
        target.tar_force_ = forces
        target.tar_duration_ = durations
        command = zv.ToolCmd_()
        command.trace_id_ = trace_id
        command.cmds_ = [target]
        stamp = zv.Time_()
        stamp.sec_, stamp.nanosec_ = divmod(time.time_ns(), 1_000_000_000)
        header = zv.Header_()
        header.stamp_ = stamp
        command.header_ = header
        publisher.Write(command)

        if not wait_for(received.is_set, 5, stopped) and not stopped.is_set():
            print(f"Timed out waiting for tool feedback, trace_id={trace_id}", file=sys.stderr)
            return 1
    finally:
        subscriber.CloseChannel()
        publisher.CloseChannel()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
