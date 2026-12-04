"""订阅 Livox CustomMsg 点云。"""

import json
import math
from pathlib import Path
import sys
import time

sys.path.append(str(Path(__file__).resolve().parents[1]))

import dds_options
from example_runtime import load_sdk, stop_event

DEFAULT_TOPIC = "rt/livox/lidar"


def main():
    parser = dds_options.parser(__doc__)
    parser.add_argument("--topic", default=DEFAULT_TOPIC, help="DDS 话题")
    parser.add_argument("--period_ms", type=int, default=1000, help="摘要输出间隔，单位为毫秒")
    args = parser.parse_args()
    if not args.topic or not 10 <= args.period_ms <= 60000:
        parser.error("provide a nonempty topic and --period_ms in 10..60000")

    zv = load_sdk()
    stopped = stop_event()
    dds_options.init(zv, args)
    subscriber = zv.ChannelSubscriber_CustomMsg_(args.topic)
    next_log = 0.0

    def report(cloud):
        nonlocal next_log
        now = time.monotonic()
        if now < next_log:
            return
        next_log = now + args.period_ms / 1000
        header = cloud.header_
        count = cloud.points_count
        first = None
        if count:
            point = cloud.GetPoint(0)  # Avoid materializing the full cloud as a Python list.
            first = {}
            for key in ("x", "y", "z", "reflectivity", "tag", "line", "offset_time"):
                value = getattr(point, key + "_")
                first[key] = value if math.isfinite(value) else None
        print(json.dumps({
            "frame_id": header.frame_id_, "stamp_sec": header.stamp_.sec_,
            "stamp_nanosec": header.stamp_.nanosec_, "timebase": cloud.timebase_,
            "lidar_id": cloud.lidar_id_, "point_num": cloud.point_num_,
            "points_count": count, "first_point": first,
        }, ensure_ascii=False), flush=True)

    try:
        subscriber.InitChannel(report, queue_len=1, reliable=False)
        stopped.wait()
    finally:
        subscriber.CloseChannel()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
