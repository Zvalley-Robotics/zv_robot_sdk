"""提交 audio_rk 播报请求并按需查看播放状态。"""

import json
from pathlib import Path
import sys
import time

sys.path.append(str(Path(__file__).resolve().parents[1]))
from example_runtime import load_sdk, stop_event

AUDIO_RK_RESPONSE_TOPIC = "rt/rpc/audio_rk/response"
DDS_CONFIG_PATH = Path(__file__).resolve().parents[1] / "config/dds.json"

from dds_options import ChineseArgumentParser


def parse_bool(value):
    if value not in ("true", "false"):
        raise ValueError("选项须为 true 或 false")
    return value == "true"


def parse_args(argv=None):
    parser = ChineseArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--network-interface", "--network_interface", default="")
    parser.add_argument("--use-config", "--use_config", action="store_true")
    parser.add_argument("--kind", type=int, choices=(1, 2, 3), default=3,
                        help="1=提示音，2=音频文件，3=文本播报")
    parser.add_argument("--name", help="提示音 key、机器人端文件名或待播报文本")
    parser.add_argument("--priority", type=int, default=100, help="优先级，范围 0..255")
    parser.add_argument("--interrupt", nargs="?", const=True, default=False, type=parse_bool, help="中断当前播报")
    parser.add_argument("--watch-only", "--watch_only", nargs="?", const=True, default=False, type=parse_bool)
    parser.add_argument("--duration", type=int, default=10, help="订阅时长，取 1～86400 秒")
    parser.add_argument("--json", nargs="?", const=True, default=False, type=parse_bool, help="逐行输出 JSON 事件")
    args = parser.parse_args(argv)
    if not 0 <= args.priority <= 255:
        parser.error("priority must be between 0 and 255")
    if not 1 <= args.duration <= 86400:
        parser.error("duration must be between 1 and 86400")
    if not args.watch_only and not args.name:
        parser.error("--name is required unless --watch-only is set")
    return args


def main(argv=None):
    args = parse_args(argv)
    zv = load_sdk()
    stopped = stop_event()

    if args.use_config:
        zv.ChannelFactory.Instance().Init(str(DDS_CONFIG_PATH))
    else:
        zv.ChannelFactory.Instance().Init(0, args.network_interface)

    subscriber = None
    if args.watch_only or not args.json:
        def on_status(message):
            if message.header_.identity_.api_id_ != 0:
                return
            try:
                status = json.loads(message.data_)
                if not isinstance(status, dict):
                    raise ValueError("status event must be a JSON object")
            except (json.JSONDecodeError, ValueError) as error:
                print(f"invalid audio_rk status event: {error}", file=sys.stderr, flush=True)
                return

            if args.json:
                status["event"] = "status"
                print(json.dumps(status, ensure_ascii=False), flush=True)
            else:
                print(
                    f"status={status.get('status', 0)}, "
                    f"current_text={status.get('current_text', '')}, "
                    f"queue_size={status.get('queue_size', 0)}",
                    flush=True,
                )

        subscriber = zv.ChannelSubscriber_Response_(AUDIO_RK_RESPONSE_TOPIC)
        subscriber.InitChannel(on_status, 10, True)

    try:
        if not args.watch_only:
            if stopped.wait(0.5):
                return 0
            client = zv.AudioRkClient()
            client.Init()
            ret, result = client.PublishRequest(args.kind, args.name, args.priority, args.interrupt)
            accepted = ret == zv.RPC_OK and result.success
            output = sys.stdout if accepted else sys.stderr
            if args.json:
                print(json.dumps({
                    "event": "request",
                    "rpc_code": ret,
                    "success": result.success,
                    "message": result.message,
                }, ensure_ascii=False), flush=True)
            else:
                print(
                    f"audio_rk request: rpc_code={ret}, success={result.success}, "
                    f"message={result.message}",
                    file=output,
                    flush=True,
                )
            if not accepted or args.json:
                return 0 if accepted else 1

        deadline = time.monotonic() + args.duration
        while not stopped.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            stopped.wait(min(remaining, 0.05))
        return 0
    finally:
        if subscriber is not None:
            subscriber.CloseChannel()


if __name__ == "__main__":
    raise SystemExit(main())
