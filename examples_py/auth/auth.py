# Resolve the packaged SDK when this example is run directly.
import pathlib as _sdk_pathlib
import sys as _sdk_sys
_sdk_sys.path.insert(0, str(_sdk_pathlib.Path(__file__).resolve().parents[2] / "libs" / "python"))
_sdk_sys.path.append(str(_sdk_pathlib.Path(__file__).resolve().parents[1]))

DDS_CONFIG_PATH = _sdk_pathlib.Path(__file__).resolve().parents[1] / "config/dds.json"

import math
import sys

import zv_robot_sdk_python as zv

from dds_options import ChineseArgumentParser


def parse_args(argv=None):
    parser = ChineseArgumentParser(description="SDK 文件访问鉴权示例", allow_abbrev=False)
    parser.add_argument("--network-interface", "--network_interface", default="")
    parser.add_argument("--use-config", "--use_config", action="store_true",
                        help="使用 examples_py/config/dds.json 中的域 ID 和网络设置")
    parser.add_argument("--timeout", type=float, default=10.0)
    commands = parser.add_mutually_exclusive_group(required=True)
    commands.add_argument(
        "--request-access", "--request_access",
        nargs="?",
        const="file",
        metavar="TYPE",
        help="请求原始访问凭据，默认类型为 file",
    )
    commands.add_argument(
        "--request-file-access", "--request_file_access",
        action="store_true",
        help="解析文件访问凭据并撤销授权",
    )
    commands.add_argument(
        "--download",
        nargs=2,
        metavar=("REMOTE_PATH", "LOCAL_PATH"),
        help="获取文件访问凭据并下载，随后撤销授权",
    )
    argv = sys.argv[1:] if argv is None else argv
    args = []
    for arg in argv:
        if arg.startswith("--download="):
            paths = arg.partition("=")[2].split()
            if len(paths) != 2:
                parser.error("--download 需要远端和本地路径")
            args.extend(["--download", *paths])
        else:
            args.append(arg)
    return parser.parse_args(args or ["--help"])


def report_error(operation, ret):
    print(
        f"{operation} failed: code={ret}, message={zv.RpcErrorDescription(ret)}",
        file=sys.stderr,
    )


def main():
    args = parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        print("timeout must be positive", file=sys.stderr)
        return 1

    if args.use_config:
        zv.ChannelFactory.Instance().Init(str(DDS_CONFIG_PATH))
    else:
        zv.ChannelFactory.Instance().Init(0, args.network_interface)
    client = zv.AuthClient()
    client.Init()
    client.SetTimeout(args.timeout)

    if args.request_access is not None:
        ret, response = client.RequestAccess(args.request_access)
        if ret != zv.RPC_OK:
            report_error("RequestAccess", ret)
            return 1
        print(
            f"RequestAccess succeeded: type={args.request_access}, "
            f"response_bytes={len(response)}"
        )
        if client.HasValidToken():
            revoke_ret = client.RevokeAccess()
            if revoke_ret != zv.RPC_OK:
                report_error("RevokeAccess", revoke_ret)
                return 1
            print("Access revoked.")
        return 0

    ret, access = client.RequestFileAccess()
    if ret != zv.RPC_OK:
        report_error("RequestFileAccess", ret)
        return 1

    print(
        f"Access granted: token_received={bool(access.token)}, "
        f"base_url={client.base_url}, expires_at={access.expires_at}, "
        f"ttl_seconds={access.ttl_seconds}"
    )

    exit_code = 0
    if args.download is not None:
        remote_path, local_path = args.download
        last_percent = -1

        def progress(downloaded, total):
            nonlocal last_percent
            if total <= 0:
                return
            percent = downloaded * 100 // total
            if percent != last_percent:
                print(f"\rDownloading: {percent}%", end="", flush=True)
                last_percent = percent

        ret = client.DownloadFile(remote_path, local_path, progress)
        if last_percent >= 0:
            print()
        if ret != zv.RPC_OK:
            print(f"DownloadFile failed: code={ret}", file=sys.stderr)
            exit_code = 1
        else:
            print(f"Downloaded to {local_path}")

    revoke_ret = client.RevokeAccess()
    if revoke_ret != zv.RPC_OK:
        report_error("RevokeAccess", revoke_ret)
        exit_code = 1
    else:
        print("Access revoked.")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
