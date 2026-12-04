"""Connection options shared by the standalone Python topic examples."""

import argparse
from pathlib import Path
import re


class ChineseArgumentParser(argparse.ArgumentParser):
    def __init__(self, *args, add_help=True, **kwargs):
        super().__init__(*args, add_help=False, **kwargs)
        self._positionals.title = "位置参数"
        self._optionals.title = "选项"
        if add_help:
            self.add_argument("-h", "--help", action="help", help="显示此帮助并退出")

    def format_usage(self):
        return super().format_usage().replace("usage: ", "用法：", 1)

    def format_help(self):
        return super().format_help().replace("usage: ", "用法：", 1)


def split_cpp_command(parser, argv, commands):
    """Extract one C++ --command[=value] invocation while preserving its other options."""
    options = []
    command = None
    payload = ""
    for arg in argv:
        name, _, value = arg.partition("=")
        if name not in commands:
            options.append(arg)
        else:
            if command is not None:
                parser.error("一次请选择一个命令")
            command, payload = name, value
    return options, command, payload


def parser(description):
    result = ChineseArgumentParser(description=description, allow_abbrev=False)
    result.add_argument("--use_config", "--use-config", action="store_true",
                        help="使用 examples_py/config/dds.json 中的 DDS 配置")
    result.add_argument("--network_interface", "--network-interface", default="", metavar="网卡",
                        help="指定 DDS 网卡")
    return result


def validate(args):
    if args.network_interface and not re.fullmatch(r"[A-Za-z0-9_.:-]{1,15}", args.network_interface):
        raise ValueError("invalid network interface")


def init(zv, args):
    validate(args)
    if args.use_config:
        zv.ChannelFactory.Instance().Init(str(Path(__file__).resolve().parent / "config/dds.json"))
    else:
        zv.ChannelFactory.Instance().Init(0, args.network_interface)
