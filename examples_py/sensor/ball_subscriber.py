"""Subscribe to the T4 ball detection topic."""

from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[1]))

import dds_options
from example_runtime import load_sdk, stop_event


def print_detection(ball):
    stamp = ball.header_.stamp_
    print(f"stamp_sec={stamp.sec_} stamp_nanosec={stamp.nanosec_} frame_id={ball.header_.frame_id_} "
          f"x={ball.x_} y={ball.y_} confidence={ball.confidence_}", flush=True)


def main():
    parser = dds_options.parser(__doc__)
    parser.add_argument("--topic", required=True, help="native DDS topic from the robot configuration")
    args = parser.parse_args()
    if not args.topic:
        parser.error("--topic cannot be empty")

    zv = load_sdk()
    stopped = stop_event()
    dds_options.init(zv, args)
    subscriber = zv.ChannelSubscriber_Ball_(args.topic)
    try:
        subscriber.InitChannel(print_detection, queue_len=1, reliable=False)
        stopped.wait()
    finally:
        subscriber.CloseChannel()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
