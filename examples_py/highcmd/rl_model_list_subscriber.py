"""Read the full RL model catalog for the current robot platform."""

import json
from pathlib import Path
import sys
import threading

sys.path.append(str(Path(__file__).resolve().parents[1]))

import dds_options
from example_runtime import load_sdk, stop_event, wait_for

MODEL_LIST_TOPIC = "rt/robot/rl_manager/models"


def main():
    parser = dds_options.parser(__doc__)
    parser.add_argument("--topic", default=MODEL_LIST_TOPIC, help="native DDS topic (default: %(default)s)")
    parser.add_argument("--timeout_ms", type=int, default=5000)
    parser.add_argument("--transient_local", type=int, choices=(0, 1), default=0)
    parser.add_argument("--watch", type=int, choices=(0, 1), default=0)
    args = parser.parse_args()
    if not args.topic or not 1 <= args.timeout_ms <= 60000:
        parser.error("provide a nonempty --topic and --timeout_ms in 1..60000")

    zv = load_sdk()
    stopped = stop_event()
    received = threading.Event()

    def print_model_list(message):
        if not args.watch and received.is_set():
            return
        print(json.dumps({
            "runtime_platform": message.runtime_platform_,
            "default_model_name": message.default_model_name_,
            "source": args.topic,
            "all_models": [
                {"name": model.name_, "alias": model.alias_, "category": model.category_,
                 "backend": model.backend_, "duration_sec": model.duration_sec_, "has_duration": model.has_duration_}
                for model in message.models_
            ],
        }, ensure_ascii=False), flush=True)
        received.set()

    dds_options.init(zv, args)
    subscriber = zv.ChannelSubscriber_RlModelList_(args.topic)
    try:
        subscriber.InitChannel(print_model_list, queue_len=1, transient_local=bool(args.transient_local))
        if args.watch:
            stopped.wait()
        elif not wait_for(received.is_set, args.timeout_ms / 1000, stopped) and not stopped.is_set():
            print("Timed out waiting for the full RL model list", file=sys.stderr)
            return 1
    finally:
        subscriber.CloseChannel()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
