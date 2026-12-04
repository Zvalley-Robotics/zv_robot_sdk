# RobotCup 任务执行

C++ 示例从 `examples/config/` 读取赛题配置。流程为可选接收指令、按配置执行动作、可选完成播报。
可编排的动作包括导航、切换运控模型、视觉检测、抓取和放置。指令先完整匹配规则，再依次执行步骤。

| 配置 | 开场 | 收到指令后的流程 |
| --- | --- | --- |
| `robotcup_home.json` | 从已定位的第一点位启动，自动导航到第二点位。到达后订阅指令 | 支持取物交付，以及到茶几后检测物品并按类别放入两个筐 |
| `robotcup_industrial.json` | 启动后直接订阅指令 | 工位一识别并保存待拣清单。到工位二按清单抓放，每次放置成功后复检待拣区域 |

日志出现 `subscribed` 后即可发后续指令。开场导航失败时，程序退出。开场导航成功后直接进入接收阶段。

下例以 SDK 制品的 `examples/build/robotcup` 为例。从 SDK 源码根目录按默认路径构建时，程序位于 `build/examples/robotcup`。

```bash
./examples/build/robotcup --check
./examples/build/robotcup --config=examples/config/robotcup_industrial.json --use_config
```

两份配置的 `execute` 默认为 `false`，只输出任务匹配与步骤。现场运行前，填写实际 SLAM 场景、点位坐标、行走模型及待用技能的物品类别。程序复用已经就绪的定位，导航坐标单位为米，航向单位为弧度。放置坐标缺失时，引用该坐标的任务会在执行任何步骤前被拒绝。

两份配置通过 `zv_api` 的 `/rpc/hand/request` 和 `/rpc/hand/response` 调用抓取、放置和检测。
底层抓放与视觉话题由 `zv_api.yaml` 配置。

## 指令与步骤

默认接收 ROS 2 `/robot/task/instruction`（`std_msgs/msg/String`，DDS 名为 `rt/robot/task/instruction`），消息 `data` 携带 JSON。

家庭赛取物，`object` 可取 `water` 或 `drink`。抓取步骤的 `object: "match"` 会使用匹配到的指令物品类型。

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
    {"action":"identify","location":"workstation_1"},
    {"action":"sort","object":"identified_items","location":"workstation_2"}
  ]
}
```

`sort` 的 `object` 可省略或填写 `identified_items`，均表示使用前序 `identify` 保存的物品及数量。
现场的 `recognize / object / first` 和 `pick / recognized object / second` 使用相同流程。
清单保存在进程内。开始新一轮识别时清空旧清单，成功后保存新结果。清单用完并通过复检后清空。
家庭赛茶几整理和工业赛分拣都直接把检测结果的 `name` 作为抓取物品名。
放置目标取自 `placements` 或该臂默认放置位，两个技能均不传递检测结果的 `frame_id`、`child_frame_id`。

同时支持 `{"event_type":"task_command","event_id":"...","instruct":{"tasks":[...]}}`。裸消息可在顶层加 `event_id`，最近 1024 条带 ID 的指令按 ID 去重。多条指令排队执行。

| 配置 | 含义 |
| --- | --- |
| `startup_tasks` | 可选开场任务，与收到的指令使用同一规则。配置后先执行一次，再进入订阅阶段 |
| `receive_instruction` | 默认 `true`。为 `false` 时仅执行 `startup_tasks`，完成后退出 |
| `completion_voice` | 成功执行完整任务后提交一次 RK 文本播报，可省略或设为 `null`。随后仍有接收阶段时，开场任务不播报。播报被服务接受时打印 `completion_voice_accepted` |
| `arm` | 可取 `left`、`right` 或 `both`。双臂模式下，单次抓放步骤和分拣类别须指定手臂，茶几整理按左右筐选择 |
| `topics` | 指令、导航终态、视觉和抓放的话题。支持 ROS 绝对话题或 DDS 名；四个抓放话题须包含 `{arm}` 占位符 |
| `rules[].match` | 必填 `action`，可按 `object` 和 `location` 进一步匹配。字段支持关键词数组，`null` 匹配空值。优先使用匹配字段更多的规则 |
| `navigate` | 使用 `waypoint` 引用地图点位，检查导航模型，等待同一请求的导航终态后继续 |
| `model` | 调用 `SetModel` 并确认模型生效。有 `return_model` 时，以 `FinishLoop` 请求完成一轮，并等待回到该模型 |
| `detect` | 流程运行到此步骤时调用检测 RPC，查询并输出 `detected` |
| `identify` | 执行视觉检测，将物品类别和数量保存为后续分拣的待拣清单 |
| `grasp` | `object` 可填物品类型名，也可用 `"match"` 取本条任务匹配到的物品。在配置了 `model` 时，先切换并确认模型生效，再触发抓取 |
| `place` | `placement` 引用 `placements`。`position: [x,y,z]` 是机械臂末端目标，可选 `orientation`、`hold_sec` 和 `frame_id`。底盘位姿配置在 `waypoints` |
| `organize_table` | 主动检测茶几，按 `table_sort.bins` 的物品类别选择筐及手臂 |
| `sort` | 使用待拣清单，按 `sort_skills` 配置各类别的手臂和放置点。先检测工位二待拣区域，每次抓放成功后复检，确认对应类别数量下降才继续。复检超时或数量未下降时结束本次任务，下次分拣会先补做复检 |

分拣复检的摄像头应对准工位二待拣区域。最后一件移走后，视觉服务应回复空数组以确认区域已无目标。

## 茶几双筐整理

发送 `{"tasks":[{"action":"organize","object":"table"}]}`。程序到茶几后切换运控模型，
触发一次视觉检测，然后按识别类别逐件抓放。`table_sort.bins.left` 与 `table_sort.bins.right` 只列各筐物品类别，同一类别只能归入一个筐。入筐使用技能节点配置的该臂默认放置关节位。检测区域应覆盖待抓物品，排除已入筐的物品。
`table_sort.handoff_placement` 引用 `placements` 中的中转点。随附 `torso_link` 下的 `[0.45,0,0.02]` 是示例，正式运行前按现场确认两臂都能到达。

优先用归属筐的手臂抓取。该臂在抓取结果话题上返回 `-1`（不可达）时，由另一臂抓取并放到中转点。
程序再次检测，确认该类物品能唯一识别后，由原手臂抓取并放入归属筐。每次抓放都等待各自的终态。
抓取失败、放置失败或等待超时会结束本次任务。

## 抓取和放置话题

以下方向以技能节点为准，`{arm}` 为 `left` 或 `right`。

| 方向 | 话题 | 消息 | 数据 |
| --- | --- | --- | --- |
| 订阅 | `/robocup/{arm}/grasp/target` | `std_msgs/String` | 物品类型名，例如 `orange` |
| 发布 | `/robocup/{arm}/grasp/result` | `std_msgs/Int32` | `0` 成功，`-1` 不可达，`-2` 抓取失败。发布端以 transient local 保留最新一条 |
| 订阅 | `/robocup/{arm}/place/target` | `std_msgs/String` | 显式末端坐标，或 `{"use_default":true}` 使用该臂默认放置关节位。两种方式均可指定 `hold_sec` |
| 发布 | `/robocup/{arm}/place/result` | `std_msgs/Bool` | 放置结果 |

`hold_sec` 表示末端到达放置目标后、松手前保持的时间，单位为秒，技能默认 0.5 秒。省略 `orientation` 时，技能采用末端 x 轴朝下、yaw 沿肩膀参考帧到放置点连线方位的标称姿态。

右臂沿用已标定航点。左臂起手航点待标定，当前请求会在启动手臂运动前返回失败。
示例每次调用只发一次触发。抓取成功码为 `0`，放置成功值为 `true`。完成语音仅在整条任务成功后提交。
抓取超时在对应手臂的 `grasp/target` 发一次 `stop`，放置超时在 `place/target` 发一次
`{"name":"stop"}`。这两种停止消息由技能节点接收，停止后通过对应的结果话题返回原技能终态。

结果消息没有请求 ID，现场由一个任务执行器串行调用同一套抓放话题。示例以 volatile 订阅结果，忽略抓取发布端保留的上一条结果。超时后若仍未收到该次结果，后续任务暂不执行，避免把延迟结果归到下一次。抓取等待时间由 `grasp_timeout_s` 配置，默认 60 秒。放置等待时间由 `place_timeout_s` 配置，默认 30 秒。
