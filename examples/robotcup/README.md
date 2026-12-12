# RobotCup 任务执行

C++ 示例从 `examples/config/` 读取赛题配置。流程为可选接收指令、按配置执行动作、可选完成播报。
可编排的动作包括导航、切换运控模型、视觉检测、抓取和放置。指令先完整匹配规则，再依次执行步骤。

| 配置 | 开场 | 收到指令后的流程 |
| --- | --- | --- |
| `robotcup_home.json` | 从已定位的第一点位启动，自动导航到第二点位。到达后订阅指令 | 支持取物交付，以及到茶几后检测物品并按类别放入两个筐 |
| `robotcup_industrial.json` | 启动后直接订阅指令 | 工位一识别样品类别，工位二重新识别现场物品，按排序结果逐件抓放匹配物品 |

日志出现 `subscribed` 后即可发后续指令。开场导航失败时，程序退出。开场导航成功后直接进入接收阶段。

下例以 SDK 制品的 `examples/build/robotcup` 为例。从 SDK 源码根目录按默认路径构建时，程序位于 `build/examples/robotcup`。

```bash
./examples/build/robotcup --check
./examples/build/robotcup --config=examples/config/robotcup_industrial.json --use_config
```

配置设 `execute: false` 时只输出任务匹配与步骤。现场运行前，确认 SLAM 场景、点位坐标、行走模型和放置箱位。程序复用已经就绪的定位，导航坐标单位为米，航向单位为弧度。

两份配置通过 `zv_api` 的 `/rpc/hand/request` 和 `/rpc/hand/response` 调用抓取、放置和排序。ROS 2 话题和 QoS 在 `zv_api.yaml` 的 `hand_skill_api` 下配置。

## 指令与步骤

默认接收 ROS 2 `/robot/task/instruction`（`std_msgs/msg/String`，DDS 名为 `rt/robot/task/instruction`），消息 `data` 携带 JSON。

家庭赛取物，`object` 可取 `water`（矿泉水）或 `tea_pi`（茶π）。抓取步骤的 `object: "match"` 会使用匹配到的指令物品类型。

```json
{"tasks":[{"action":"fetch","object":"water","location":"delivery"}]}
```

视觉检测由程序根据任务需要触发。需要检测时，在对应任务的 `steps` 中加入检测步骤，例如安排在导航到拍摄点之后。

```json
{"type":"detect"}
```

工业赛可在同一条指令提交工位一识别和工位二分拣，也可以分两条指令发送。下例将两个阶段放在一条指令中。

```json
{
  "tasks": [
    {"action":"recognize","object":"object","location":"first"},
    {"action":"pick","object":"recognized object","location":"second"}
  ]
}
```

工位一通过 `identify` 识别样品，工位二通过 `sort` 将去重后的样品类别传给排序接口。抓取顺序和每类的分拣数量取自工位二当次的匹配结果。工位一只有一个网线样品时，工位二检测到三根网线就逐根分拣。
识别结果保存在进程内。开始新一轮识别时清空旧结果，分拣完成后也会清空。
`object_labels` 定义本场景的英文标签与中文名称，用于识别阶段的类别过滤。任务的 `object` 也可填写配置的中文名称。

同时支持 `{"event_type":"task_command","event_id":"...","instruct":{"tasks":[...]}}`。裸消息可在顶层加 `event_id`，最近 1024 条带 ID 的指令按 ID 去重。多条指令排队执行。

| 配置 | 含义 |
| --- | --- |
| `startup_tasks` | 可选开场任务，与收到的指令使用同一规则。配置后先执行一次，再进入订阅阶段 |
| `receive_instruction` | 默认 `true`。为 `false` 时仅执行 `startup_tasks`，完成后退出 |
| `completion_voice` | 成功执行完整任务后提交一次 RK 文本播报，可省略或设为 `null`。随后仍有接收阶段时，开场任务不播报。播报被服务接受时打印 `completion_voice_accepted` |
| `grasp_retract_pose` | 抓取后收臂姿态，`1` 下垂持物（默认），`2` 抬臂持物 |
| `allow_grasp_failure` | 家庭赛和工业赛示例设为 `true`。抓取返回未检出（10）、不可达（11）或抓空（12）时，跳过当前物品及其放置，继续下一件。省略或设为 `false` 时中止任务。其他错误中止任务 |
| `sort_mode` | 排序策略，`0` 使用节点默认，`1` 从左到右，`2` 从右到左，`3` 从近到远 |
| `box_arms` | 彩色箱位到同侧手臂的映射，例如 `{"blue_box":"left"}`。使用彩色箱位前按现场配置。通用箱位 `box` 沿用箱筐或分拣规则配置的手臂 |
| `result_voice` | 对象中的 `detect_enabled` 和 `grasp_enabled` 可分别开关检测和抓取播报，省略时均为 `true`。可分别配置 `detect_success`（检测成功）、`detect_empty`（未检出）、`detect_failed`（检测请求失败）、`grasp_success`（抓取成功）、`grasp_failed`（抓取失败）和 `grasp_skipped`（未满足单件抓取条件）。各项设为 `null` 或省略则关闭该项。`detect_success` 中的 `{objects}` 替换为物品名单，`grasp_success` 和 `grasp_failed` 中的 `{object}` 替换为抓取对象。兼容原来的 `true`（使用默认文案）和 `false`（关闭结果播报，默认值）。空结果复检结束后只播报最终检测结果。语音提交失败会打印 `result_voice_failed` |
| `arm` | 可取 `left`、`right` 或 `both`。双臂模式下，单次抓放步骤和分拣类别须指定手臂，茶几整理按左右筐选择 |
| `topics` | 指令、导航和底盘控制等 RobotCup 话题，支持 ROS 绝对话题或 DDS 名 |
| `rules[].match` | 必填 `action`，可按 `object` 和 `location` 进一步匹配。字段支持关键词数组，`null` 匹配空值。优先使用匹配字段更多的规则 |
| `navigate` | 使用 `waypoint` 引用地图点位，检查导航模型，等待同一请求的导航终态后继续 |
| `model` | 调用 `SetModel` 并确认模型生效。有 `return_model` 时，以 `FinishLoop` 请求完成一轮，并等待回到该模型 |
| `wait` | 等待 `seconds` 秒，范围为 0 到 3600，支持小数和中断 |
| `cmd_vel` | 按给定速度和时长直接发布 `geometry_msgs/msg/Twist`，结束或中断时发送零速度 |
| `nav_mode` | 提交运控导航模式切换，`mode` 可填 `auto`、`manual` 或 `follow` |
| `finish_loop` | 在当前模型上发送可靠 `finish_loop` 意图，收到同一请求的 Gateway ACK 后继续 |
| `detect` | 流程运行到此步骤时调用排序接口，查询并输出 `detected` |
| `identify` | 执行视觉检测并保存识别结果。可选 `retry_on_empty`，检测正常返回空结果时按配置横移后复检 |
| `grasp` | `object` 可填物品类型名、用 `"match"` 取指令里的物品，或用 `"identified"` 抓取前面 `identify` 保存的唯一物品。配置 `model` 时先确认模型生效，再触发抓取 |
| `place` | `placement` 引用 `placements` 中的 `place_location` 和 `put_type`。箱位支持 `box`、`blue_box`、`yellow_box`、`green_box`，交付用 `hand`。`put_type` 默认为 `1`（到位后释放），`2` 为等待触发 |
| `organize_table` | 对茶几上的全部物品排序一次，按 `table_sort.bins` 的目标筐和手臂分组抓放 |
| `sort` | 在工位二按样品类别排序一次，按当次返回顺序逐件抓放匹配物品 |

工位二的摄像头应对准待拣区域。检测无匹配物品时，会记录 `sort_no_match` 并结束本次分拣。

工业配置进入工位二后在 `t4_balance` 模型下执行 `sort`。`分拣区1` 默认发送 `box` 并使用配置中的右臂。任务可以携带 `place_location` 覆盖箱位，例如在 `box_arms` 已配置的现场发送 `"place_location":"yellow_box"`。

工位一的 `retry_on_empty.moves` 按顺序尝试横移，每项填写 `vy`（m/s，正值向左）和 `seconds`。横移停止后等待 `settle_seconds`（默认 0.5 秒）再检测。检测到样品就保存识别结果并继续，连续空结果会用完所配次数后结束任务。检测 RPC 报错会直接结束任务。横移沿用 `topics.cmd_vel`，运控需处于 `auto` 导航模式。

对于支持 `finish_loop` 切换踏步的行走模型，可以按 `[ {"type":"finish_loop"}, {"type":"wait","seconds":3}, {"type":"finish_loop"} ]` 编排。每个步骤使用新的请求 ID，同一步超时重试时复用原请求 ID。Gateway ACK 确认意图已经转发，踏步开始和停止时间由运控决定。ACK 最终超时后，本进程会拒绝后续 `finish_loop`，现场确认踏步状态后再恢复任务。

`topics.intent_reliable` 和 `topics.intent_ack` 默认分别为 `/robot/input/intent_reliable` 和 `/robot/input/intent_ack`。跨 DDS 域时，桥接需要双向放行这对请求和回执话题。ACK 超时沿用 `rpc_timeout_s`。

在 `steps` 中写 `{"type":"cmd_vel","vx":-0.1,"seconds":3}` 可按 `0.1 m/s` 后退 3 秒。`vx`、`vy` 的单位为 m/s，范围为 `[-0.6, 0.6]`，`vyaw` 的单位为 rad/s，范围为 `[-1, 1]`。省略的速度分量为 0，`seconds` 须大于 0 且不超过 60。速度按约 10 Hz 发布，`topics.cmd_vel` 默认为 `/cmd_vel`。

执行时运控须处于行走状态和 `auto` 导航模式。可先配置 `{"type":"nav_mode","mode":"auto"}` 提交切换请求，RPC 返回表示请求已提交。等自动导航结束后再执行 `cmd_vel`，避免与导航节点同时发布速度。`--check` 只校验配置，`execute: false` 时输出预演日志。

## 茶几双筐整理

发送 `{"tasks":[{"action":"organize","object":"table"}]}`。程序到茶几后切换运控模型，
整理时发送空的 `target_classes`，对桌面全部物品排序一次。`table_sort.bins.left` 与 `table_sort.bins.right` 各自配置 `place_location` 和 `objects`。随附配置以 `box` 发送，水果归左筐、饮品归右筐。未配置归筐的类别只计入检测数。

`table_sort.strategy` 可选择以下策略：

- `by_box`（省略时的默认值）按目标筐和对应手臂分组，各组按首次出现在排序结果中的先后处理。
- `recommended_arm_first`（家庭赛示例启用）先完成推荐臂与目标筐同侧的物品，再处理推荐臂位于对侧或推荐值为 `0` 的物品。两个阶段各自按目标筐和对应手臂分组，组内沿用排序结果的顺序。

推荐臂 `1` 表示左臂，`2` 表示右臂，`0` 表示未知或不可达。第二阶段依然向底层请求目标筐对应的手臂，由底层处理跨臂动作。抓取成功后才请求放置，抓取失败按 `allow_grasp_failure` 处理。

## 抓取、放置和排序话题

| 接口 | 默认请求话题 | 默认响应话题 | ROS 2 类型（请求／响应） |
| --- | --- | --- | --- |
| 抓取 | `/hand_task/grasp/request` | `/hand_task/grasp/response` | `hand_task_interfaces/msg/GraspRequest` / `GraspResponse` |
| 放置 | `/hand_task/put/request` | `/hand_task/put/response` | `hand_task_interfaces/msg/PutRequest` / `PutResponse` |
| 排序 | `/hand_task/seq/request` | `/hand_task/seq/response` | `hand_task_interfaces/msg/SeqRequest` / `SeqResponse` |

默认 QoS 为可靠、易失、深度 10。响应通过 `request_id` 匹配，执行结果取自 `success` 和 `error_code`。抓取与放置等待时间分别由 `grasp_timeout_s`、`place_timeout_s` 配置，默认 60 秒与 30 秒。排序等待时间由 `detection_timeout_s` 配置。
SDK 提供 `PutTrigger` 的原始 C++ 消息类型，DDS IDL 由 `zv_robot_idl` 生成。

C++ 和 Python 的手部 CLI 都支持 `grasp`、`place`、`seq`。以下在 SDK 源码根目录运行，C++ 示例使用默认构建目录。

```bash
./build/examples/handSkills --use_config --command=seq --target_classes='["orange","water"]' --sort_mode=3
./build/examples/handSkills --use_config --command=grasp --hand=Left --object=orange --retract_pose=1
./build/examples/handSkills --use_config --command=place --hand=Left --place_location=box --put_type=1

python3 examples_py/lowcmd/hand_skills.py --use_config --command=seq --target_classes='["orange","water"]' --sort_mode=3
python3 examples_py/lowcmd/hand_skills.py --use_config --command=grasp --hand=Left --object=orange --retract_pose=1
python3 examples_py/lowcmd/hand_skills.py --use_config --command=place --hand=Left --place_location=box --put_type=1
```
