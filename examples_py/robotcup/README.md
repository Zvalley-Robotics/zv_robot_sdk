# RobotCup 任务执行（Python）

Python 与 C++ 共用 [RobotCup 说明及赛题配置](../../examples/robotcup/README.md)。
家庭赛先从第一点位导航至第二点位，再接收指令。工业赛启动后直接接收指令。

```bash
python3 examples_py/robotcup/robotcup.py --check
python3 examples_py/robotcup/robotcup.py --config=examples/config/robotcup_home.json --use_config
python3 examples_py/robotcup/robotcup.py --config=examples/config/robotcup_industrial.json --use_config
```

省略 `--config` 时使用家庭赛配置。原有混合配置 `examples_py/robotcup/config.json` 仍可显式指定。

`wait`、`finish_loop`、`nav_mode` 和 `cmd_vel` 使用与 C++ 相同的步骤配置。`--check` 可离线校验共用的赛题配置。
