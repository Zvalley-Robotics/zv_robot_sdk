# 应用开发

[中文](README.md) | [English](README_EN.md)

## **SDK 概述**

Zvalley Robot SDK是基于DDS（数据分发服务）的高性能机器人控制软件开发工具包，专为机器人系统提供标准化的通信和控制接口。SDK采用现代化的C++架构设计，支持ROS2兼容的数据格式。

## **获取SDK**

### SDK介绍

Zvalley Robot SDK是中科云谷为新一代机器人推出的开发套件，对底层电机控制和高层运动控制进行了统一封装。SDK 提供标准化接口与示例工程，方便开发者快速完成机器人功能扩展与二次开发。 开发者可基于Zvalley Robot SDK高效构建移动平台、控制算法及应用系统。

### SDK 下载地址

https://github.com/Zvalley-Robotics/zv_robot_sdk.git

参考仓库中的 README 文档，在开发者计算机上完成 SDK 的安装。

## 快速开发

### 环境依赖

| 计算机硬件 | 推荐配置        |
| :--------- | :-------------- |
| OS         | Ubuntu 22.04LTS |
| CPU        | x86_64 / ARM64  |
| CPU 核心数 | 4 核            |
| RAM        | 16 GB           |

SDK 内置 MCAP 读取，若使用sdk进行数采需安装 LZ4、Zstd 运行库：

```bash
sudo apt-get install liblz4-1 libzstd1
```

### SDK使用

要使用该 SDK 构建自己的应用程序，您可以进入example目录，编写example程序并编译，运行编译后的可执行文件来验证功能。

```
cd examples
mkdir build && cd build
cmake ..
make
```

编译完成后，可执行文件会生成在 `build` 目录下，直接运行即可验证功能。

高层服务操作还需要机器人端相应服务在线。

# 服务介绍

Zvalley Robot SDK的软件接口同时提供 **高层服务** 与 **底层服务** 两种能力，并分别采用不同的通信模式以满足不同的实时性需求。高层服务用于控制机器人的整体行为，如模式切换、全向移动、复合动作或头部控制等，这类指令以 RPC 的请求/响应方式调用，更适合一次性或低频的功能指令。底层服务则面向实时数据与底层控制，包括电机、IMU 等高频传感器数据的获取及电机的直接驱动控制，这部分接口基于 DDS 的订阅/发布模式，实现持续、高速的数据交互。

高层与底层运控接口适配版本：`v1.2.26`。

## 高层服务接口

### DDS 通信接口

####  **Cyclone DDS简介**

DDS 是一种分布式通信框架，由 OMG DDS 规范实现。通过发布/订阅方式让不同节点在没有中心服务器的情况下直接交换数据，并依靠 QoS 策略保证通信的可靠性与实时性。

![](images/dds.png)

#### 接口说明

`zv::robot` 提供 DDS 通信能力，用于在机器人系统内部或外部应用之间发送和接收消息。  主要类：`ChannelFactory`、`ChannelPublisher`、`ChannelSubscriber` 。  

---

**zv:: robot::ChannelFactory**

ChannelFactory 提供单例，用于创建基于 DDS Topic 的通道。使用前必须调用初始化接口，对底层 DDS 配置进行初始化。  

| 函数名     | Instance |
|-----------|------|
| 函数原型   | static zv:: robot::ChannelFactory*   zv:: robot::ChannelFactory::Instance() |
| 功能概述   | 获取单个实例静态指针 |
| 参数       | 无 |
| 返回值     | zv::/robot::ChannelFactory 单例静态指针 |
| 备注       | 无 |

| 函数名     | Release |
|-----------|------|
| 函数原型   | void Release() |
| 功能概述   | 释放 ChannelFactory 静态资源 |
| 参数       | 无 |
| 返回值     | 无 |
| 备注       | zv::/robot::ChannelFactory::Instance()->Release() |

| 函数名     | Init |
|-----------|------|
| 函数原型   | void Init(const nlohmann::json &config) |
| 功能概述   | 初始化工厂，并根据配置初始化内部 DDS 工厂 |
| 参数       | config：JSON 配置信息，必须包含 domain_id（0–232 的整数）和非空字符串 dds_uri；dds_uri 为完整 DDS XML 配置内容或配置文件 URI |
| 返回值     | 无 |
| 备注       | 直接传入 JSON 对象时，文件 URI 应使用绝对路径；domain_id 为 0 时使用域 0，不读取 ZV_DDS_DOMAIN_ID |

| 函数名     | Init |
|-----------|------|
| 函数原型   | void Init(int32_t domainId, const std::string& networkInterface = "") |
| 功能概述   | 指定 Domain Id 和网络接口，对 ChannelFactory 初始化 |
| 参数       | domainId：DDS 通信域 id；networkInterface：指定网卡名，默认为空 |
| 返回值     | 无 |
| 备注       | 如果 networkInterface 为空，由 DDS 自动选择网络接口；domainId 为 0 时读取 ZV_DDS_DOMAIN_ID，未设置时使用域 0 |

| 函数名     | Init |
|-----------|------|
| 函数原型   | void Init(const std::string& configPath) |
| 功能概述   | 读取配置文件，对 ChannelFactory 初始化 |
| 参数       | configPath：JSON 配置文件路径；文件中 domain_id 为域 id（0–232），dds_uri 为完整 DDS XML 配置内容或配置文件 URI（如 file:///etc/cyclonedds.xml） |
| 返回值     | 无 |
| 备注       | 域 id 和网络配置以文件内容为准；文件中的域 id 为 0 时使用域 0，不读取 ZV_DDS_DOMAIN_ID；相对 file:// 引用按 JSON 文件所在目录解析；配置文件不存在或内容无效时抛出异常 |

配置文件示例：

```json
{
  "domain_id": 10,
  "dds_uri": "file://./cyclonedds_localhost.xml"
}
```

`cyclonedds_localhost.xml` 与 JSON 文件放在同一目录。

示例配置位于 `examples/config/`，包含 JSON 和 XML 文件。随附 `dds.json` 的域 id 为 `10`，
XML 绑定本机 `lo` 网卡并使用单播，适用于同主机通信；跨主机时需按实际网络修改配置。
使用 T4 DDS 桥接时，`domain_id` 设为 `100`，`dds_uri` 使用 `file://./cyclonedds_bridge_whitelist.xml`。
XML 中配置的地址需与本机桥接网卡一致。

网卡方式初始化时，域 id 通过环境变量 `ZV_DDS_DOMAIN_ID` 设置，未设置时使用域 0；使用配置文件时以文件中的域 id 为准。

C++ 配置文件初始化：

```cpp
// 从 JSON 文件读取域 id 和 DDS 配置，初始化进程级 Channel 工厂
zv::robot::ChannelFactory::Instance()->Init(std::string("examples/config/dds.json"));
```

| 函数名     | CreateSendChannel |
|-----------|------|
| 函数原型   | 模板通道指针 CreateSendChannel(const std::string& name) |
| 功能概述   | 指定名称，创建一个指定消息类型为 MSG 的用于发送数据的通道 |
| 参数       | name：通道名称 |
| 返回值     | 模板通道指针 |
| 备注       | 无 |

| 函数名     | CreateRecvChannel |
|-----------|------|
| 函数原型   | 模板通道指针 CreateRecvChannel(const std::string& name, std::function<void(const void*)> callback, int32_t queue_len = 0, bool reliable = true, bool transient_local = false) |
| 功能概述   | 指定名称，创建一个指定消息类型为 MSG 的用于接收数据的通道 |
| 参数       | name：通道名；callback：消息到达时的回调函数；queue_len：大于 0 时设置 DDS KeepLast 历史深度，为 0 时沿用默认历史策略；reliable：true 为可靠传输，false 为尽力传输。transient_local 为 true 时可接收兼容发布端保留的样本 |
| 返回值     | 模板通道指针 |
| 备注       | 回调在 DDS 接收线程执行，应避免耗时处理；queue_len 仅调整 DDS 历史深度，不创建独立处理线程 |

---

**zv:: robot::ChannelPublisher**

实现指定类型的消息发布功能。  

| 类名       | 构造与析构 |
|-----------|------|
| template ChannelPublisher | explicit ChannelPublisher(const std::string& channelName); ~ChannelPublisher() |

| 函数名     | InitChannel |
|-----------|------|
| 函数原型   | void InitChannel() |
| 功能概述   | 初始化 Channel，准备用于发送消息 |
| 参数       | 无 |
| 返回值     | 无 |
| 备注       | 无 |

| 函数名     | CloseChannel |
|-----------|------|
| 函数原型   | void CloseChannel() |
| 功能概述   | 关闭 Channel |
| 参数       | 无 |
| 返回值     | 无 |
| 备注       | 无 |

| 函数名     | Write |
|-----------|------|
| 函数原型   | void Write(const MSG& msg,int64_t wait_microsec =0) |
| 功能概述   | 发送指定类型的消息 |
| 参数       | msg：发送类型为 MSG 的消息 |
| 返回值     | 无 |
| 备注       | 无 |

**DDS 发布示例 - Hello World**

示例路径：`examples/helloworld/publisher.cpp`

该示例演示了如何使用SDK 的ChannelPublisher API 发布一个简单的字符串消息

```cpp
#include <unistd.h>

#include <zv/robot/channel/channel_publisher.hpp>

#include "String_.hpp"

// 发布的话题名
static const std::string HELLO_WORLD_TOPIC = "rt/hello_world";

using namespace zv::robot;
using namespace zv::common;

int main()
{
    // 初始化 Channel 工厂（进程级一次）
    ChannelFactory::Instance()->Init(0);

    // 创建并初始化 Publisher
    ChannelPublisher<std_msgs::msg::dds_::String_> publisher(HELLO_WORLD_TOPIC);
    publisher.InitChannel();
    int count = 0;
    while (true) {
        // 构造消息并写入 Channel
        std_msgs::msg::dds_::String_ msg("HelloWorld. " + std::to_string(count++));
        publisher.Write(msg);
        // 1Hz 发布
        sleep(1);
    }
    return 0;
}
```

---

**zv:: robot::ChannelSubscriber**

实现指定类型的消息订阅功能。  

| 类名       | 构造与析构 |
|-----------|------|
| template ChannelSubscriber | explicit ChannelSubscriber(const std::string& channelName); ~ChannelSubscriber() |

| 函数名     | InitChannel |
|-----------|------|
| 函数原型   | void InitChannel(const std::function<void(const void*)>& handler, int64_t queue_len = 0, bool reliable = true, bool transient_local = false) |
| 功能概述   | 初始化 Channel，准备用于接收或处理消息 |
| 参数       | handler：消息到达时的回调函数；queue_len：大于 0 时设置 DDS KeepLast 历史深度，为 0 时沿用默认历史策略；reliable：true 为可靠传输，false 为尽力传输。transient_local 为 true 时可接收兼容发布端保留的样本 |
| 返回值     | 无 |
| 备注       | 回调在 DDS 接收线程执行，应避免耗时处理；queue_len 仅调整 DDS 历史深度，不创建独立处理线程 |

| 函数名     | CloseChannel |
|-----------|------|
| 函数原型   | void CloseChannel() |
| 功能概述   | 关闭 Channel |
| 参数       | 无 |
| 返回值     | 无 |
| 备注       | 无 |

| 函数名     | GetLastDataAvailableTime |
|-----------|------|
| 函数原型   | int64_t GetLastDataAvailableTime() const |
| 功能概述   | 获取最后一次收到消息的时间 |
| 参数       | 无 |
| 返回值     | Channel 未初始化时返回-1；否则返回从系统启动开始单调递增的时间戳，精确到微秒 |
| 备注       | 无 |

**DDS 订阅示例 - Hello World**

示例路径：`examples/helloworld/subscriber.cpp`

该示例演示了如何使用SDK 的 ChannelSubscriber API 订阅一个字符串消息，并通过回调函数读取消息内容。

```cpp
#include <iostream>
#include <zv/robot/channel/channel_subscriber.hpp>

#include "String_.hpp"

// 订阅的话题名
static const std::string HELLO_WORLD_TOPIC = "rt/chatter";

using namespace zv::robot;
using namespace zv::common;

// 1.消息回调函数，当有消息到达指定话题时，会被 SDK 自动调用
void Handler(const void * msg)
{
    // 将通用指针转换为具体的 String_ 消息类型
    const std_msgs::msg::dds_::String_ * hello_world_msg = (const std_msgs::msg::dds_::String_ *)msg;

    // 打印接收到的消息内容
    std::cout << "message:" << hello_world_msg->data_() << std::endl;
}

int main()
{
    //2.初始化 Channel 工厂，负责管理 SDK 底层通信资源
    ChannelFactory::Instance()->Init(0);

    // 3. 创建 subscriber 对象，绑定话题和消息类型
    ChannelSubscriber<std_msgs::msg::dds_::String_> subscriber(HELLO_WORLD_TOPIC);

    // 4. 初始化通信通道并注册回调函数，注册 Handler 处理接收到的消息
    subscriber.InitChannel(Handler);

    // 5. 保持进程运行，subscriber 会在内部线程调用回调函数
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(10));
    }
    return 0;
}
```

---

<div style="page-break-after: always;"></div>

## 高层运控接口

#### 整体设计

![status 状态切换示意图](images/yk.svg)

图中仅展示主要状态及切换方向，实际状态通过 `/robot/state` 确认。

#### 控制接⼝说明

**1. /robot/input/intent 运动控制接口**

用于向机器人下发统一控制意图，包含状态切换、动作模型切换、动作暂停/恢复与连续运动控制。

**Topic**

```
/robot/input/intent
```

**Message 类型**

```RobotIntent.msg
std_msgs/Header header
string source
string intent_type
string command
string action
float32 linear_x_mps
float32 linear_y_mps
float32 angular_z_radps
uint8 priority
```

**参数说明**

| 参数            | 类型           | 说明                                                                 |
| --------------- | -------------- | -------------------------------------------------------------------- |
| header          | std_msgs/Header| 标准消息头，stamp 用于判断意图是否过期                               |
| source          | string         | 意图来源，填 `sdk`      |
| intent_type     | string         | 意图类型：`status`、`motion`、`mode`、`model`、`config`、`reset`     |
| command         | string         | 具体命令，例如 `ready`、`walk`、`switch_model`、`speed`                      |
| action          | string         | 命令对象或参数；model 用模型名，mode 用 `rl`/`rule`，config 用配置值 |
| linear_x_mps    | float32        | 期望前进速度（m/s）                                                  |
| linear_y_mps    | float32        | 期望侧向速度（m/s）                                                  |
| angular_z_radps | float32        | 期望偏航角速度（rad/s）                                              |
| priority                                                                                                                                                           | uint8          | 意图优先级，填`50`                                                           |

**intent_type 与 command 组合**

| intent_type | command        | action   | 说明                                                       |
| ----------- | -------------- | -------- | ---------------------------------------------------------- |
| status      | `ready`/`walk`/`damp`/`reinit` | —        | 切换运动状态                                               |
| motion      | `walk`         | —        | 下发连续运动速度，速度写入 `linear_x_mps`/`linear_y_mps`/`angular_z_radps` |
| model       | `switch_model` | 模型名   | 切换动作模型                                               |
| model       | `motion_stop`  | `stop`   | 暂停当前动作（模型）的执行                                 |
| model       | `motion_stop`  | `resume` | 恢复当前动作（模型）的执行                                 |
| model       | `finish_loop`  | —        | 请求循环动作完成当前一轮后结束                             |
| config      | `getup`        | `stand` / `lie` / `face` | 设置准备姿态：站立起身 / 躺起起身 / 趴起起身             |
| config      | `nav`          | `manual` / `auto` / `follow` | 设置导航模式                           |
| config      | `speed`        | `std` / `high` | 设置速度模式                                         |
| config      | `mode`         | `rl` / `spec` / `mocap` / `app` | 设置控制模式               |
| reset       | `reset_fault`  | —        | 提交故障复位意图                                           |

**status 参数说明**

| 值      | 说明       |
| ------- | ---------- |
| ready   | 就绪状态   |
| walk    | 行走控制   |
| damp    | 阻尼状态   |
| reinit  | 重新初始化 |

**model 参数说明**

用于切换机器人动作模型，以及暂停和恢复当前动作（模型）的执行。

可用模型：

| 模型 | 说明 |
| ---- | ---- |
| z01_std_walk | 行走 |
| z01_pa_walk | 行走 |
| t4_walk | 行走 |
| t4_sprint | 快走 |
| t4_depth | 视觉行走 |
| t4_heart | 比心 |
| t4_salute | 敬礼 |
| t4_hello | 挥手 |
| t4_introduce | 自我介绍 |
| t4_introduce_left | 自我介绍（左） |
| t4_introduce_right | 自我介绍（右） |
| t4_high_five | 击掌 |
| t4_zl1 | 展览1 |
| t4_zl2 | 展览2 |
| t4_zl3 | 展览3 |
| t4_zl4 | 展览4 |
| t4_zl5 | 展览5 |
| t4_zl6 | 展览6 |
| t4_standby | 待机 |
| t4_clap | 鼓掌 |
| t4_handshake | 握手 |
| t4_rhello | 右手挥手 |
| t4_rintroduce_left | 自我介绍（左）（持续） |
| t4_rintroduce_right | 自我介绍（右）（持续） |
| t4_yb1 | 迎宾1 |
| t4_yb2 | 迎宾2 |
| t4_yb2_left | 左迎宾2 |
| t4_yb3 | 迎宾3 |
| t4_yb3_left | 左迎宾3 |
| t4_yb4 | 迎宾4 |
| t4_taichi | 动太极 |
| t4_taichi_w | 静太极 |
| t4_mj_dance | 滑步舞 |
| t4_xqxa123_dance | 相亲相爱舞 |
| t4_apt | APT舞 |
| t4_rhythm | 节奏舞 |

**motion 参数说明**

`motion` 为连续运动指令，推荐以 10Hz 持续下发；停止时下发三个速度均为 0 的意图。

| 参数            | 类型    | 说明                          |
| --------------- | ------- | ----------------------------- |
| linear_x_mps    | float32 | 前后方向线速度(m/s)，正值前进 |
| linear_y_mps    | float32 | 左右方向线速度(m/s)，正值左移 |
| angular_z_radps | float32 | 角速度(rad/s)，正值左转       |

**2. /robot/state 状态查询接口**

⽤于查询机器⼈当前系统状态、活动模式、活动模型及故障信息。

**Topic**

```
/robot/state
```

**Message 类型**

```RobotState.msg
std_msgs/Header header
uint8 state
string state_name
string active_mode
string active_control_source
string active_rl_model
bool fault_active
string fault_reason
```

**参数说明**

| 参数                  | 类型           | 说明                                                       |
| --------------------- | -------------- | ---------------------------------------------------------- |
| header                | std_msgs/Header| 标准消息头，stamp 为状态生成时间                           |
| state                 | uint8          | 当前系统状态，取 `STATE_*` 常量                            |
| state_name            | string         | 状态名称，例如 `READY`、`RL_ACTIVE`                        |
| active_mode           | string         | 当前活动模式，例如 `idle`、`rl`、`rule`、`debug`           |
| active_control_source | string         | 当前获得控制权的来源，例如 `teleop`、`api`、`rl_manager`   |
| active_rl_model       | string         | 当前活动 RL 模型名称；非 RL 模式可为空                     |
| fault_active          | bool           | 当前是否处于故障状态                                       |
| fault_reason          | string         | 当前主要故障原因；无故障时可为空                           |

**state 参数说明**

| 值                      | 说明           |
| ----------------------- | -------------- |
| STATE_BOOTING (0)       | 启动中         |
| STATE_INIT (1)          | 初始化         |
| STATE_IDLE (2)          | 空闲           |
| STATE_DO_READY (3)      | 准备就绪中     |
| STATE_READY (4)         | 就绪           |
| STATE_RL_STANDBY (5)    | RL 待命        |
| STATE_RL_ACTIVE (6)     | RL 运行        |
| STATE_RULE_STANDBY (7)  | 规则待命       |
| STATE_RULE_ACTIVE (8)   | 规则运行       |
| STATE_TRANSITIONING (9) | 切换中         |
| STATE_FAULT (10)        | 故障           |
| STATE_DAMP (11)         | 阻尼           |
| STATE_SHUTDOWN (12)     | 关闭           |

**可靠意图请求与确认**

`robot_interfaces/msg/RobotIntentRequest` 由 `request_id` 和原始 `RobotIntent` 组成。
每次逻辑请求使用唯一的非空 ID，重发沿用同一 ID。Gateway 返回
`robot_interfaces/msg/RobotIntentAck`，包含 `request_id`、`source`、`status` 和 `detail`。
`status` 为 `RECEIVED（0）`、`DUPLICATE（1）` 或 `REJECTED（2）`，
表示 Gateway 的处理结果。动作结果通过机器人状态确认。
SDK 的 `ReliableIntentClient` 接收固件配置中的请求与确认 DDS topic，
按请求 ID 和来源匹配确认，并在等待超时前重发同一请求。
T4 可靠意图请求与确认分别使用 ROS2 话题 `/robot/input/intent_reliable` 和 `/robot/input/intent_ack`，
对应的 DDS 话题为 `rt/robot/input/intent_reliable` 和 `rt/robot/input/intent_ack`。

**全部模型与受控模型**

- 全部模型清单通过 ROS2 话题 `/robot/rl_manager/models` 获取，对应 DDS 话题 `rt/robot/rl_manager/models` 和消息类型 `robot_interfaces/msg/RlModelList`。`models` 包含当前平台全部已注册的 RL 模型，另提供 `runtime_platform` 和 `default_model_name`。C++ 示例位于 `examples/highcmd/rl_model_list_subscriber.cpp`。
- 受控模型清单通过 sport RPC 7002 和 `LocoClient::GetControlledModels` 查询，返回 `zv_apid` 配置的模型名称。原方法 `GetSupportedModels` 也返回受控模型。

**3. 发布 RobotIntent 示例**

示例路径：`examples/highcmd/intent_publisher.cpp`

该示例通过 SDK 的 `ChannelPublisher` 发布选定的 `RobotIntent_` 意图，支持状态切换、模型切换与运动控制。默认意图为 `status` / `ready`，发送 1 次，周期为 50 ms。每次发布更新时间戳，停止连续运动控制时补发零速度。

以下摘录源文件的消息构造和发布逻辑，省略参数解析及等待、退出处理函数。`value` 读取选定字段，`options` 保存 DDS 连接配置，`count` 为发送次数（`0` 表示持续发布），`period` 为发送间隔（毫秒）。

```cpp
// 1. 设置发送次数和周期；默认发送 1 次，count=0 表示持续发送，周期单位为毫秒
const int count = example::ParseInteger(value("count", "1"), 0, 1000000);
const int period = example::ParseInteger(value("period_ms", "50"), 10, 60000);

// 2. 构造选定的高层控制意图，直接设置消息字段
robot_interfaces::msg::dds_::RobotIntent_ intent;
// 意图来源与优先级，默认分别为 sdk 和 50
intent.source_(value("source", "sdk"));
intent.priority_(example::ParseInteger(value("priority", "50"), 0, 255));
// 意图类型、命令及目标；默认 status / ready，action 为空
intent.intent_type_(value("intent_type", "status"));
intent.command_(value("command", "ready"));
intent.action_(value("action", ""));
// 前后、左右线速度单位为 m/s，偏航角速度单位为 rad/s
intent.linear_x_mps_(std::stof(value("linear_x_mps", "0")));
intent.linear_y_mps_(std::stof(value("linear_y_mps", "0")));
intent.angular_z_radps_(std::stof(value("angular_z_radps", "0")));

// 3. 按网卡或配置文件初始化 DDS，并创建 RobotIntent 发布者；网卡模式的域 id 由环境变量设置
example::InitDds(options.network_interface, options.use_config);
zv::robot::ChannelPublisher<robot_interfaces::msg::dds_::RobotIntent_> publisher("rt/robot/input/intent");
publisher.InitChannel();

// 4. 注册停止信号并等待 DDS 发现。
example::InstallStopHandler();
example::SleepFor(std::chrono::milliseconds(500));

// 5. 每次发送前更新消息时间戳，分别写入秒和纳秒
const auto stamp = [&] {
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(now);
    intent.header_().stamp_().sec_(static_cast<int32_t>(seconds.count()));
    intent.header_().stamp_().nanosec_(
        static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now - seconds).count()));
};

// 6. 按设定次数和周期发布同一类意图；count=0 时持续发送，直到收到停止信号
for (int sent = 0; !example::StopRequested() && (count == 0 || sent < count); ++sent) {
    stamp();
    publisher.Write(intent);
    std::cout << "Published rt/robot/input/intent count=" << sent + 1 << std::endl;
    if (count == 0 || sent + 1 < count) example::SleepFor(std::chrono::milliseconds(period));
}

// 7. 持续发布结束或收到停止信号时，运动意图补发一帧零速度
if ((count == 0 || example::StopRequested()) && intent.intent_type_() == "motion") {
    intent.linear_x_mps_(0);
    intent.linear_y_mps_(0);
    intent.angular_z_radps_(0);
    stamp();
    publisher.Write(intent);
    std::cout << "Stopped; sent zero velocity on rt/robot/input/intent" << std::endl;
}

// 8. 短暂等待消息发送，再关闭发布通道
std::this_thread::sleep_for(std::chrono::milliseconds(100));
publisher.CloseChannel();
```

**4. 订阅 RobotState 示例**

示例路径：`examples/highcmd/state_subscriber.cpp`

该示例演示如何使用 SDK 的 `ChannelSubscriber` 订阅 `RobotState_` 消息，读取机器人当前状态、活动模式与模型。

该示例默认域 id 为 0；传入 0 时，SDK 会读取 ZV_DDS_DOMAIN_ID，未设置时使用域 0。使用 DDS 配置文件时，域 id 以文件内容为准。以下代码保留订阅和状态读取的核心逻辑。

```cpp
#include <unistd.h>

#include <iostream>
#include <zv/robot/channel/channel_subscriber.hpp>

#include "RobotState_.hpp"

static const std::string STATE_TOPIC = "rt/robot/state";
// 桥接配置：reliability=best_effort, history=keep_last, depth=5。
static constexpr int64_t STATE_QUEUE_LEN = 5;
static constexpr bool STATE_RELIABLE = false;

using namespace zv::robot;
using namespace zv::common;

// 1. 消息回调函数，当有 RobotState_ 消息到达指定话题时，SDK 自动调用该函数
void Handler(const void * msg)
{
    const auto * state = static_cast<const robot_interfaces::msg::dds_::RobotState_ *>(msg);

    // 2. 读取状态字段并打印
    std::cout << "state: " << static_cast<int>(state->state_()) << ", state_name: " << state->state_name_()
              << ", active_mode: " << state->active_mode_() << ", active_rl_model: " << state->active_rl_model_()
              << std::endl;
}

int main()
{
    // 3. 初始化 Channel 工厂
    ChannelFactory::Instance()->Init(0);

    // 4. 创建 Subscriber 对象，绑定话题和消息类型
    ChannelSubscriber<robot_interfaces::msg::dds_::RobotState_> subscriber(STATE_TOPIC);

    // 5. 初始化通信通道并注册回调函数（QoS 与 robot_external_bridge 保持一致）
    subscriber.InitChannel(Handler, STATE_QUEUE_LEN, STATE_RELIABLE);

    // 6. 保持进程运行，Subscriber 在内部线程接收消息并调用 Handler
    while (true) {
        sleep(10);
    }
    return 0;
}
```

**5. 订阅电池信息示例**

ROS2 话题 `/robot/battery/info` 对应 DDS 话题 `rt/robot/battery/info`，
消息类型为 `robot_interfaces::msg::dds_::BatteryInfo_`。使用与电池发布端一致的域 ID 和网卡，
经 DDS 桥接时确保该话题已配置桥接。订阅仅接收数据，不发送运动指令。

```cpp
#include <unistd.h>
#include <iostream>
#include <zv/idl/t4/BatteryInfo_.hpp>
#include <zv/robot/channel/channel_subscriber.hpp>

int main()
{
    using namespace zv::robot;
    using BatteryInfo = robot_interfaces::msg::dds_::BatteryInfo_;
    // 初始化与机器人相同的 DDS 域和网络接口。
    ChannelFactory::Instance()->Init(0);
    ChannelSubscriber<BatteryInfo> subscriber("rt/robot/battery/info");
    subscriber.InitChannel([](const void * message) {
        const auto & battery = *static_cast<const BatteryInfo *>(message);
        // 总压、电流、SOC 的原始分辨率分别为 0.1 V、0.1 A、0.1%。
        std::cout << "SOC: " << battery.soc_() / 10.0 << " %, voltage: "
                  << battery.total_volt_() / 10.0 << " V, current: "
                  << battery.current_() / 10.0 << " A" << std::endl;
    }, 5, false);
    while (true) sleep(1);
}
```

Python 对应提供 `BatteryInfo_` 与 `ChannelSubscriber_BatteryInfo_` 类型。

| 字段 | 单位与含义 |
|---|---|
| `total_volt_`、`current_`、`limit_current_` | 原始值除以 10，分别为 V、A、A；电流保留正负号 |
| `soc_`、`soh_` | 原始值除以 10，分别为剩余电量和健康度（%） |
| `life_`、`power_`、`energy_` | 寿命（%）、功率（W）、总能量（Wh） |
| `mos_temp_`、`board_temp_`、`heat_temp_`、`max_temp_`、`min_temp_` | 摄氏度；当前 SDK 使用 uint8 存储，负温度需按 int8 原始字节解释 |
| `max_volt_`、`min_volt_`、`diff_volt_` | 最高/最低单体电压及压差（mV） |
| `remain_capacity_`、`cycle_count_`、`rest_charge_time_` | 剩余容量（mAh）、循环次数、剩余充电时间（min） |
| `bat_state_` | 0 静止、1 充电、2 放电；其他值保留原状态码 |
| `chg_mos_`、`dis_mos_`、`chg_detect_`、`load_detect_` | 充放电 MOS、充电器/负载接入状态；0 关闭/未接入、1 开启/已接入 |

其余电芯/温度编号、预充/加热/风扇 MOS、输入输出、唤醒源、限流和 PWM 等信息由消息原始字段提供。

## 数据采集接口

`zv::robot::DataCollectionClient` 用于控制机器人端开始和结束数据录制。
使用前需初始化 DDS 通信，并确保机器人端数据采集及相应 RPC 服务在线。

| 接口 | 说明 |
| ---- | ---- |
| `StartRecording()` | 开始录制 |
| `StopRecording(RecordingInfo& recording)` | 结束录制，并返回录制文件信息及消息数量 |

接口返回 `0` 表示成功，非 `0` 表示失败，错误详情可通过 `GetLastErrorMessage()` 获取。
`StopRecording()` 仅结束录制并返回文件信息，不自动下载文件。

**开始/结束录制示例**

```cpp
#include <iostream>
#include <zv/robot/channel/channel_factory.hpp>
#include <zv/robot/data_collection/data_collection_client.hpp>

int main()
{
    // 1. 初始化通信和数据采集客户端，Domain ID 和网卡按实际环境设置
    zv::robot::ChannelFactory::Instance()->Init(0);
    zv::robot::DataCollectionClient client;
    client.Init();
    client.SetTimeout(30.0f);

    // 2. 开始录制
    int32_t result = client.StartRecording();
    if (result != 0) {
        std::cerr << "开始录制失败，code=" << result << ": " << client.GetLastErrorMessage() << '\n';
        return 1;
    }
    std::cout << "录制已开始，按 Enter 结束录制。" << std::endl;
    std::cin.get();

    // 3. 结束录制，获取机器人端文件信息
    zv::robot::RecordingInfo recording;
    result = client.StopRecording(recording);
    if (result != 0) {
        std::cerr << "结束录制失败，code=" << result << ": " << client.GetLastErrorMessage() << '\n';
        return 1;
    }
    std::cout << "文件名：" << recording.file.name << "\n远端路径：" << recording.file.path
              << "\n文件大小（字节）：" << recording.file.size << "\n消息数量：" << recording.message_count << '\n';
    return 0;
}
```

录制文件下载及 MCAP 读取、解析请参考
[examples/data_collection/data_collection.cpp](examples/data_collection/data_collection.cpp)：
其中 `DownloadRecording()` 演示文件下载，`ReadMcapFile()` 演示逐条读取消息，
并通过 `McapMessage::DecodeJson()` 获取业务字段预览。
`McapReader::OpenRange()` 支持按日志时间区间（纳秒，左闭右开）及话题筛选读取；
`McapMessage::DecodeSchemaJson()` 支持基于内嵌 ROS2 消息定义解析 CDR1，不按话题名做业务分类。
`DownloadRecording()` 与 `StopAndDownload()` 同时下载 MCAP 和机器人端同目录的 `metadata.yaml`，
元数据保存到本地 MCAP 同目录；每份录制应使用独立目录，两份文件都成功下载才返回成功。

## 音频播放接口

`zv::robot::AudioRkClient::PublishRequest` 用于提交 RK 播放请求（`audio_rk` RPC 6101）。
服务端将请求发布到 ROS2 话题 `/robot/audio/request`，消息类型为 `robot_interfaces/msg/AudioRequest`。
`kind` 为 1 时播放提示音、为 2 时播放文件、为 3 时播报文本，`name` 对应提示音标识、文件路径或文本。
`priority` 默认为 100，`interrupt` 默认为 false。

RPC 返回 0 且 `success=true` 表示请求已提交。播放状态来自 `/robot/audio/status`（`robot_interfaces/msg/SpeakStatus`），
以 `api_id=0` 的事件转发到 DDS 话题 `rt/rpc/audio_rk/response`，包含 `status`、`current_text` 和 `queue_size`。
C++ 示例路径：`examples/sensor/audio_rk.cpp`。

## SLAM 导航接口

`zv::robot::SlamClient` 提供建图、定位、导航及地图管理接口。
使用前需初始化 `ChannelFactory`，并确保机器人端 SLAM 及相应 RPC 服务在线。
示例路径：`examples/slam/slam.cpp`。

#### 建图、定位与导航

| 接口 | 业务信息 |
| ---- | ---- |
| `StartMapping(scene_id, slam_type, data)` | 开始建图；仅 `IDLE` 状态可用，`scene_id` 为场景 ID，`slam_type` 为建图类型 |
| `StopMapping(scene_id, data)` | 停止建图并保存地图 |
| `TerminateMapping(scene_id, data)` | 强制终止建图，不保存地图 |
| `InitPose(scene_id, auto_init, pose, data)` | 加载场景并初始化定位；`auto_init=true` 时自动定位，`false` 时使用 `pose` 手动初始化 |
| `PoseNav(relative, target_pose, data)` | 导航到目标位姿；`relative` 选择相对或绝对目标 |
| `PauseNav(data)` / `ResumeNav(data)` | 暂停或恢复导航 |
| `CancelNav(data)` | 取消当前导航目标 |
| `Close(data)` | 关闭 SLAM |

位姿参数 `NavPose` 的 `position.x/y/z` 单位为米，`euler.r/p/y` 分别为 Roll、Pitch、Yaw，单位为弧度。
也可设置四元数 `orientation.q_x/q_y/q_z/q_w`；四元数全为 `0` 时 SDK 使用欧拉角，
否则使用四元数。无旋转姿态的单位四元数应设置 `q_x=q_y=q_z=0`、`q_w=1`。

异步操作返回 `0` 仅表示请求已接收，不代表建图、定位或导航已完成。
当前进度应通过状态查询接口确认，接口响应不能代替异步任务的最终结果。
SLAM 控制与状态查询的返回值 `1` 表示本次响应成功，`2` 表示应用处理失败；
通信异常时返回 SDK RPC 错误码。地图列表与下载接口另有结果解析，返回值以各接口说明为准。

#### 状态与当前场景

![导航状态切换示意图](images/nav.svg)

图中展示主要导航状态及切换方向，完整状态以 `GetState` 查询结果为准。

| 查询接口 | 业务信息 |
| --- | --- |
| `GetState(std::string& state)` | 查询当前 SLAM 状态 |
| `GetState(std::string& state, std::string& scene_id)` | 一次调用 1815，同时返回状态与场景 ID；未初始化时场景 ID 为空，`MAPPING_*` 为建图场景，`NAV_*` 为当前生效导航地图 |
| `GetPoseState(std::string& pose_state)` | 返回位姿 JSON 字符串，包含 `global_pose` 位置、四元数、欧拉角，以及 `pose_error` 定位误差 |
| `GetNavState(std::string& nav_state)` | 返回导航进度 JSON 字符串，包含 `goal_pose` 绝对目标位姿、`navigation_time` 已导航秒数、`distance_remaining` 剩余米数；仅 `NAV_RUNNING` 有效 |

`GetState` 返回的 `state` 为状态字符串；`GetPoseState`、`GetNavState` 的输出需解析为 JSON 后读取业务字段。

| 状态 | 说明 |
| ---- | ---- |
| `IDLE` | 空闲，未建图、未定位 |
| `MAPPING_STARTING` / `MAPPING_RUNNING` | 正在启动建图 / 正在建图 |
| `MAPPING_STOPPING` / `MAPPING_TERMINATING` | 正在停止并保存建图 / 正在终止建图 |
| `NAV_STARTING` / `NAV_READY` | 正在启动定位与导航 / 已定位、等待导航目标 |
| `NAV_RUNNING` | 正在导航 |
| `NAV_PAUSING` / `NAV_PAUSED` | 正在暂停导航 / 已暂停 |
| `NAV_STOPPING` | 正在结束导航 |

**状态与场景查询示例**

```cpp
#include <iostream>
#include <string>
#include <zv/robot/channel/channel_factory.hpp>
#include <zv/robot/slam/slam_client.hpp>

int main()
{
    // 1. 初始化通信和 SLAM 客户端；域 ID 默认读取环境变量，未设置时为 0
    zv::robot::ChannelFactory::Instance()->Init(0);
    zv::robot::SlamClient client;
    client.Init();
    client.SetTimeout(10.0f);

    // 2. 一次 1815 请求同时获取状态和场景 ID，无需分别查询
    std::string state, scene_id;
    const int32_t result = client.GetState(state, scene_id);
    if (result != 0 && result != 1) {
        std::cerr << "查询 SLAM 状态失败，code=" << result << '\n';
        return 1;
    }
    std::cout << "状态：" << state << "，场景：" << scene_id << '\n';

    // 3. NAV_* 状态中的场景 ID 才表示当前生效导航地图
    if (state.rfind("NAV_", 0) == 0 && !scene_id.empty())
        std::cout << "当前生效地图：" << scene_id << '\n';
    return 0;
}
```

#### 配置化导览

导览示例 `examples/tour/tour.cpp` 将导航、语音播放和运控动作组合为顺序执行的点位讲解流程，
配置文件为 `examples/config/tour.json`。场景 ID、点位顺序与坐标、WAV 路径和讲解动作均可修改。

| 配置 | 业务信息 |
| --- | --- |
| `scene_id` | 导览场景 ID，随附配置为 `2112734270341910528` |
| `waypoints` | 按数组顺序访问的点位；`enabled=false` 时跳过该点 |
| `coordinateX` / `coordinateY` / `coordinateA` | 地图绝对坐标 X、Y（米）及 Yaw（弧度），Z 为 0 |
| `wav_file` | WAV 在所选播放器主机上的绝对路径 |
| `audio_backend` | 默认 `rk`，使用 RK 播放接口。设为 `nx` 时使用 NX 的 WAV 文件播放接口 |
| `audio_timeout_s` | 播放等待总超时，默认 120 秒 |
| `actions` | 语音期间按数组顺序下发的动作编排；每项可使用不同模型，空数组表示只播放语音 |
| `actions[].model` | 本步骤的 `t4_zl*` 一次性动作模型，同一模型可在多个步骤中出现 |
| `actions[].delay_s` | 下发前等待间隔，默认 0 秒，不能为负。RK 首项从播放器报告开始播放计时，NX 首项从播放调用开始计时，后续项从上一动作请求开始计时 |
| `action_model` / `action_once` | 兼容旧单模型配置，不与 `actions` 同时使用；`t4_zl*` 转为一个立即下发的步骤，其他循环动作按 `action_once` 控制并等待返回行走模型 |
| `wait_after_s` | 讲解流程结束后的额外停留秒数 |
| `navigation_timeout_s` | 等待本次导航最终结果的超时，默认 300 秒 |

可选动作包括 `t4_zl2` 交互型解释(表现逻辑性较强的思考)、`t4_zl1` 介绍讲解(无展示物)、
`t4_zl5` 右后方介绍、`t4_zl4` 正后方介绍(先右手，后左手)、`t4_zl6` 左后方介绍。
具体支持情况以机器人返回的模型列表为准。各点通过 `actions` 编排讲解动作，
WAV 路径以各点的 `wav_file` 为准，不按点位名称推导，需提前将对应音频文件部署到播放器主机。

导览需事先满足机器人导航的运控条件；程序可在 SLAM 空闲时加载指定场景自动定位，
复用已有定位时要求场景一致且导航就绪。导航结果 `0` 表示接受，继续等待同一请求的最终结果；
`1` 表示成功，此时开始讲解；`2` 表示失败，打印后端原始响应并结束。

#### 配置化任务执行

任务示例 `examples/robotcup/robotcup.cpp` 接收 `/robot/task/instruction` 上的
`std_msgs/msg/String` 消息。消息内容为 JSON，`tasks` 内的任务按 `action`、`object` 和
`location` 匹配规则，依次执行导航、视觉检测、运控模型切换和抓放等动作，完成后可选语音播报。
视觉检测由任务流程按需触发。`identify` 保存待拣物品，后续 `sort` 按清单抓放并复检。默认检测触发话题为
`/yolo_obb/object/detect`，结果话题为 `/yolo_obb/object/result`。

`examples/config/robotcup_home.json` 配置家庭赛从第一点位自动导航至第二点位，
到达后接收取放等任务。`examples/config/robotcup_industrial.json` 配置工业赛先接收指令，
再到工位一识别物品，前往工位二按类别调用抓取和放置技能。家庭赛按指令物品匹配抓取类别，
在配置的运控模型生效后抓取，放置目标使用机械臂末端坐标。

家庭赛的茶几整理按 `table_sort.bins.left` 和 `table_sort.bins.right` 为两个筐配置物品类别，
入筐时使用对应手臂的默认放置关节位。
归属筐的手臂抓取返回 `-1` 时，另一只手将物品放到配置的公共中转位置，再由原手臂抓回并入筐。

##### 抓取和放置话题

以下方向以技能节点为准。`{arm}` 为 `left` 或 `right`。

| 方向 | 话题 | 消息 | 业务信息 |
| --- | --- | --- | --- |
| 订阅 | `/robocup/{arm}/grasp/target` | `std_msgs/String` | `data` 为物品类型名，如 `orange`，触发该臂抓取 |
| 发布 | `/robocup/{arm}/grasp/result` | `std_msgs/Int32` | 该臂抓取结果，`0` 成功，`-1` 不可达，`-2` 抓取失败。发布端以 transient local 保留最新一条 |
| 订阅 | `/robocup/{arm}/place/target` | `std_msgs/String` | `data` 为 JSON，可指定 `position: [x,y,z]`，或用 `{"use_default":true}` 选择该臂默认放置关节位。两种方式均可指定 `hold_sec` |
| 发布 | `/robocup/{arm}/place/result` | `std_msgs/Bool` | 该臂放置结果 |

话题决定请求手臂，技能节点据此选择逆解服务、末端帧、发布槽位和补偿索引。
右臂沿用已标定航点。左臂起手航点待标定，当前请求在启动手臂运动前返回失败，
填入左臂标定航点后可启用。

省略 `orientation` 时，末端 x 轴朝下，yaw 取肩膀参考帧至放置点连线的基准方位。
`hold_sec` 默认为 0.5 秒，表示末端到位后保持多久再松手。
抓取和放置串行执行，收到当前手臂的成功结果后继续。
到达、位置、朝向及定位误差由导航后端判断，示例不再自行校验，也不根据导航就绪状态判定到达。
RK 提交播放后，导览先等待播放器报告 `PLAYING`，再等待 `IDLE` 且 `queue_size=0`。
NX 通过 `AudioClient::PlayWavFile` 同步播放，成功要求 RPC 返回 `0` 且播放结果 `success=true`。

`t4_zl*` 为一次性动作，语音播放期间
通过 `SetModel` 按编排顺序及各步骤等待间隔下发，不等待状态中的模型名称匹配，
不发送结束、暂停或切回行走模型的命令。语音结束后停止后续步骤，已触发的动作由机器人自行完成。
动作间隔应不小于前一动作时长，并留足完整播放时间。例如先下发 `t4_zl1`，至少 14.76 秒后下发 `t4_zl2`：

```json
{
    "actions": [
        {"model": "t4_zl1", "delay_s": 0},
        {"model": "t4_zl2", "delay_s": 14.76}
    ]
}
```

其他循环动作按 `action_once` 控制，通过 `FinishLoop` 结束当前循环并等待回到行走模型。
导览示例通过通用 `ChannelSubscriber<Response_>` 监听 `rt/rpc/slam/response`，
按本次导航请求 ID 等待 `zv_api` 转发的最终结果，无需额外订阅原生 `/slam/status`。
导航失败、通信异常或等待超时则结束导览，不自动重发、恢复导航或等待人工确认。
错误或中断退出时尝试取消自身导航、暂停自身仍在播放的循环讲解动作；一次性动作停止后续下发，
已触发的动作自行完成。已发出的 NX 同步播放请求可能等待到完成或超时，程序不自动关闭 SLAM。

#### 地图管理

| 接口 | 业务信息 |
| ---- | ---- |
| `QueryMap(files)` | 返回地图文件列表，`FileInfo` 包含 `name`、`path` 和 `size`（字节） |
| `PreviewMap(map_id, map_data)` | 按场景 ID 查询地图预览信息 |
| `DeleteMap(map_id, data)` | 按场景 ID 删除地图 |
| `GetMap(file, local_path, progress)` | 下载一个地图文件；`file.name` 使用 `场景ID/文件名`，`local_path` 为本地文件路径，下载进度回调可省略 |
| `DownloadMaps(local_dir, ok_count, fail_count)` | 批量下载地图文件到本地目录，可返回成功与失败文件数；返回 `0` 表示全部成功，正值为失败文件数，负值为致命错误 |

查询当前生效地图应使用 `GetState(state, scene_id)` 返回的 `NAV_*` 状态及对应 `scene_id`。
`IDLE` 表示未建图、未定位；建图场景不能当作当前生效导航地图。
应用删除地图前应重新查询当前状态，若待删除场景正用于定位与导航，不要删除该地图。
`DeleteMap` 本身直接提交删除请求，不包含交互确认。

#### 地图、位姿与碰撞风险订阅

`zv::robot::SlamSubscriber` 使用独立 DDS 通信实例，无需初始化 `ChannelFactory`；
域 ID 与网络配置应与机器人端发布者一致，和 RPC 配合使用时应保持相同配置。

| 初始化与连接接口 | 说明 |
| ---- | ---- |
| `Init(int32_t domain_id = 0, const std::string& network_interface = "", bool transient_map = false)` | 初始化订阅；域 ID 为 0 时读取 `ZV_DDS_DOMAIN_ID`，未设置时使用 0；空网卡名自动选择 |
| `Init(const std::string& config_path, bool transient_map)` | 从 JSON 文件读取域 ID 与 DDS 配置；`transient_map` 需显式传入 |
| `GetMapPublisherCount()` / `GetPosePublisherCount()` / `GetCollisionRiskPublisherCount()` | 查询各话题当前匹配的发布者数量 |
| `Close()` | 关闭订阅；关闭后可重新初始化 |

| 订阅接口 | ROS2 Topic / DDS Topic | 消息类型与业务信息 |
| --- | --- | --- |
| `TakeMap(SlamMap& output)` | `/map` / `rt/map` | `nav_msgs/msg/OccupancyGrid`；`SlamMap` 包含 `header`、`info` 和 `data`，`info` 为尺寸、分辨率、原点等信息，`data` 中 `-1` 表示未知栅格，`0–100` 为占用概率 |
| `TakePose(geometry_msgs::msg::dds_::PoseStamped_& output)` | `/guide_tour/global_pose` / `rt/guide_tour/global_pose` | `geometry_msgs/msg/PoseStamped`；带时间和坐标系的全局位姿 |
| `TakeCollisionRisk(float& output)` | `/slam/collision_risk` / `rt/slam/collision_risk` | `std_msgs/msg/Float32`；范围 `0–1`，越大风险越高，约 1 Hz |

以上读取接口均非阻塞，消费最新有效样本；无新有效样本时返回 `false` 并重置输出。
碰撞风险的非有限数值和范围外数值视为无效样本，返回 `false`。
不能把无新消息、无匹配发布者或过期数据当作风险为零；应用应记录接收时间，区分有效零值与数据不可用。

默认订阅实时地图、位姿和碰撞风险，使用尽力接收、易失及最新一帧历史。
`transient_map=true` 时，仅地图订阅改为可靠、瞬态本地模式，用于接收支持该模式的发布者保留的地图；
位姿和碰撞风险仍接收实时数据。

**碰撞风险订阅示例**

```cpp
#include <chrono>
#include <iostream>
#include <thread>
#include <zv/robot/slam/slam_subscriber.hpp>

int main()
{
    // 1. 初始化独立订阅；域 ID 及网络设置需与机器人端一致
    zv::robot::SlamSubscriber subscriber;
    subscriber.Init(0, "", false);
    // 使用配置文件时，将上一行替换为：
    // subscriber.Init(std::string("examples/config/dds.json"), false);

    while (true) {
        // 2. 仅在取得新有效样本时更新风险值，0.0 是有效数据
        float risk = 0.0f;
        if (subscriber.TakeCollisionRisk(risk))
            std::cout << "碰撞风险：" << risk << '\n';
        // 3. 未收到新样本时不要使用被重置的输出值判定安全；显示时需另行判断数据是否过期
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
```

SDK 不提供 SLAM 状态事件订阅；当前状态、位姿和导航进度通过上述 RPC 查询接口获取，
查询结果不包含完整的异步结果或自动恢复事件历史。

## 运维诊断接口

`zv::robot::DiagnosticsSubscriber` 用于订阅机器人实时聚合诊断信息，
消息与 ROS2 的 `diagnostic_msgs/msg/DiagnosticArray` 兼容。
使用独立 DDS 通信实例，无需初始化 `ChannelFactory`，域 ID 和网卡需与诊断发布端一致。

| 项目 | 说明 |
| ---- | ---- |
| ROS2 Topic | `/diagnostics_agg` |
| DDS Topic | `rt/diagnostics_agg` |
| 消息类型 | `diagnostic_msgs::msg::dds_::DiagnosticArray_` |
| 头文件 | `<zv/robot/ops/diagnostics_subscriber.hpp>` |

| 接口 | 说明 |
| ---- | ---- |
| `Init(int32_t domain_id = 0, const std::string& network_interface = "")` | 初始化订阅；域 ID 为 0 时读取 `ZV_DDS_DOMAIN_ID`，未设置时使用 0；网卡为空时自动选择 |
| `Init(const std::string& config_path)` | 从参数文件读取域 ID 与 DDS 配置 URI，文件格式与 DDS 通信接口一致 |
| `Take(DiagnosticArray_& output)` | 非阻塞读取最新一帧，收到有效消息返回 `true`；无新消息返回 `false` 并重置输出 |
| `GetPublisherCount()` | 获取当前匹配的诊断发布者数量 |
| `Close()` | 关闭订阅，可重复调用；关闭后可重新初始化 |

`DiagnosticArray_` 的 `header_()` 为消息头，`status_()` 为聚合诊断项数组。
每条消息为一帧完整快照，应以新数组替换上一帧；空数组表示该帧没有诊断项，
未收到新消息不能视为故障恢复。订阅使用尽力接收、易失和最新一帧历史，
可接收可靠或尽力发送的实时诊断消息。

| DiagnosticStatus_ 字段 | 类型 | 说明 |
| ---- | ---- | ---- |
| `level_()` | `uint8_t` | 0：正常（OK），1：警告（WARN），2：错误（ERROR），3：失效（STALE） |
| `name_()` | `std::string` | 诊断项名称 |
| `message_()` | `std::string` | 状态或故障描述 |
| `hardware_id_()` | `std::string` | 硬件标识 |
| `values_()` | `std::vector<KeyValue_>` | 附加信息，每项通过 `key_()`、`value_()` 获取键和值 |

**实时诊断订阅示例**

```cpp
#include <chrono>
#include <iostream>
#include <thread>
#include <zv/robot/ops/diagnostics_subscriber.hpp>

int main()
{
    // 1. 初始化独立订阅，域 ID 默认读取环境变量，网卡自动选择
    zv::robot::DiagnosticsSubscriber subscriber;
    subscriber.Init(0);
    // 使用配置文件时，将上一行替换为：
    // subscriber.Init(std::string("examples/config/dds.json"));

    while (true) {
        // 2. 读取最新聚合快照，包含正常、警告、错误及失效项
        diagnostic_msgs::msg::dds_::DiagnosticArray_ message;
        if (subscriber.Take(message)) {
            for (const auto& status : message.status_()) {
                std::cout << "等级：" << static_cast<int>(status.level_())
                          << "，名称：" << status.name_()
                          << "，描述：" << status.message_()
                          << "，硬件：" << status.hardware_id_() << '\n';
                // 3. 输出诊断项的附加键值信息
                for (const auto& value : status.values_())
                    std::cout << "  " << value.key_() << "：" << value.value_() << '\n';
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
```

## 底层服务接口

底层通信负责实现用户侧 PC与机器人本体之间的数据交互，通讯机制基于 DDS 协议。

#### 接口说明

采用DDS通信接口里介绍的方法订阅或发布话题。话题信息存储在由 IDL 定义的结构体中，常用结构体有：

| 结构体名称          | 说明                                                                 |
| ------------------- | -------------------------------------------------------------------- |
| JointState_         | 单个逻辑关节反馈状态，包含位置/速度/力矩、电机温度、错误码及错误说明 |
| JointStates_        | 多关节反馈状态帧，包含序号、最近命令关联 ID 及关节状态列表           |
| HeadControl_        | 头部偏航/俯仰角控制指令，单位为度                                    |
| Twist_              | 底盘移动速度指令，包含线速度（m/s）、角速度（rad/s） |

**底层 DDS 控制指令与状态反馈示例**

底层 DDS控制指令示例路径：examples/lowcmd/publisher.cpp

​    该示例演示了如何使用 SDK 发布头部控制指令（HeadControl）和底盘速度指令（Twist）DDS数据，分别发布到 rt/robot/external/head_control 和 rt/cmd_vel 话题。头部消息包含目标偏航角、俯仰角及相对/绝对角度标志，底盘消息包含线速度和角速度。

​    该示例可选择 HeadControl 或 Twist，按所选消息单次或周期发布，默认周期为 50 ms。头部角度单位为度，底盘线速度单位为 m/s、角速度单位为 rad/s；相对头部角度仅单次发布，停止连续底盘速度发布时补发一帧零速度。

以下代码保留示例的消息构造和发布逻辑，通过 `publish_head` 选择头部或底盘消息。
`count` 为发送次数，默认 `1`，设为 `0` 时持续发送；`period_ms` 为发送间隔，单位为毫秒。

```cpp
#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>
#include <zv/idl/ros2/Twist_.hpp>
#include <zv/idl/t4/HeadControl_.hpp>
#include <zv/robot/channel/channel_publisher.hpp>

static volatile std::sig_atomic_t keep_running = 1;
static void HandleSignal(int) { keep_running = 0; }

// 分段等待，使停止信号可以及时结束发布循环
static void Wait(int period_ms)
{
    for (int elapsed = 0; keep_running && elapsed < period_ms; elapsed += 10)
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min(10, period_ms - elapsed)));
}

using namespace zv::robot;

int main()
{
    // 1. 选择本次发布的消息类型、次数和周期；默认只发送一帧头部指令
    const bool publish_head = true;
    const int count = 1;
    const int period_ms = 50;

    // 2. 构造头部消息；yaw、pitch 单位为度，相对角度仅使用 count=1
    robot_interfaces::msg::dds_::HeadControl_ head;
    head.yaw_(0.0f);
    head.pitch_(0.0f);
    head.is_relative_(false);
    if (publish_head && head.is_relative_() && count != 1) return 1;

    // 3. 构造底盘消息；线速度为 m/s，角速度为 rad/s，其余分量保持零值
    geometry_msgs::msg::dds_::Twist_ velocity;
    velocity.linear_().x_(0.0);
    velocity.linear_().y_(0.0);
    velocity.angular_().z_(0.0);

    // 4. 初始化通信；也可用 JSON 配置文件初始化 ChannelFactory
    ChannelFactory::Instance()->Init(0);
    // 使用配置文件时，将上一行替换为：
    // ChannelFactory::Instance()->Init(std::string("examples/config/dds.json"));
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    if (publish_head) {
        // 5. 仅创建选定的发布者，等待 DDS 发现后按次数发送头部指令
        ChannelPublisher<robot_interfaces::msg::dds_::HeadControl_> publisher("rt/robot/external/head_control");
        publisher.InitChannel();
        Wait(500);
        for (int sent = 0; keep_running && (count == 0 || sent < count); ++sent) {
            publisher.Write(head);
            if (count == 0 || sent + 1 < count) Wait(period_ms);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        publisher.CloseChannel();
    } else {
        // 6. 选择底盘消息时，使用相同的发送次数与周期
        ChannelPublisher<geometry_msgs::msg::dds_::Twist_> publisher("rt/cmd_vel");
        publisher.InitChannel();
        Wait(500);
        for (int sent = 0; keep_running && (count == 0 || sent < count); ++sent) {
            publisher.Write(velocity);
            if (count == 0 || sent + 1 < count) Wait(period_ms);
        }
        // 7. 持续发送结束或收到停止信号时，补发一帧零速度
        if (count == 0 || !keep_running) publisher.Write(geometry_msgs::msg::dds_::Twist_{});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        publisher.CloseChannel();
    }
    return 0;
}
```

底层 DDS状态反馈示例路径：examples/lowcmd/subscriber.cpp

​    该示例演示了如何使用SDK订阅机器人关节状态（JointStates）DDS 数据，话题为 rt/robot/driver/joint_states（对应 robot_external_bridge 的 /robot/driver/joint_states），并通过回调函数中读取关节名称、位置/速度/力矩及错误信息。

```cpp
#include <chrono>
#include <iostream>
#include <thread>
#include <zv/robot/channel/channel_subscriber.hpp>

#include "JointStates_.hpp"

// 订阅的话题名（机器人全关节状态，对应 /robot/driver/joint_states）
static const std::string LOW_STATE_TOPIC = "rt/robot/driver/joint_states";
// 桥接配置：reliability=best_effort, history=keep_last, depth=5。
static constexpr int64_t LOW_STATE_QUEUE_LEN = 5;
static constexpr bool LOW_STATE_RELIABLE = false;

using namespace zv::robot;
using namespace zv::common;

// 1. 消息回调函数，当有 JointStates_ 消息到达指定话题时，SDK 自动调用该函数
void Handler(const void * msg)
{
    // 将通用指针转换为具体的 JointStates_ 消息类型
    const auto * joint_state_msg = static_cast<const robot_interfaces::msg::dds_::JointStates_ *>(msg);

    // 获取状态帧序号及最近命令关联信息
    const uint32_t sequence = joint_state_msg->sequence_();
    const uint64_t last_command_trace_id = joint_state_msg->last_command_trace_id_();
    const uint32_t last_command_sequence = joint_state_msg->last_command_sequence_();
    const auto & joint_states = joint_state_msg->states_();

    // 打印状态帧序号及最近命令关联
    std::cout << "[Subscriber] Message received sequence: " << sequence
              << ", last command trace id: " << last_command_trace_id
              << ", last command sequence: " << last_command_sequence << std::endl;

    // 打印所有关节状态（uint8_t 需转 int 打印，避免被当作字符）
    for (size_t i = 0; i < joint_states.size(); i++) {
        const auto & js = joint_states[i];
        std::cout << "    joint " << i << " name: " << js.joint_name_() << ", position: " << js.position_()
                  << ", velocity: " << js.velocity_() << ", effort: " << js.effort_()
                  << ", motor_error: " << static_cast<int>(js.motor_error_())
                  << ", joint_error: " << static_cast<int>(js.joint_error_())
                  << ", error_message: " << js.error_message_() << std::endl;
    }
}

int main()
{
    // 2. 初始化 Channel 工厂，管理底层通信资源
    ChannelFactory::Instance()->Init(0);

    // 3. 创建 Subscriber 对象，绑定话题和消息类型
    ChannelSubscriber<robot_interfaces::msg::dds_::JointStates_> subscriber(LOW_STATE_TOPIC);

    // 4. 初始化通信通道并注册回调函数（QoS 与 robot_external_bridge 保持一致）
    subscriber.InitChannel(Handler, LOW_STATE_QUEUE_LEN, LOW_STATE_RELIABLE);

    // 5. 保持进程运行，Subscriber 在内部线程接收消息并调用 Handler
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(10));
    }
    return 0;
}
```

**IMU / 导航数据订阅示例**

示例路径：examples/sensor/imu_nav_subscriber.cpp

​    该示例演示了如何使用 SDK 订阅 IMU 与组合导航融合数据（NavAll_），话题为 rt/robot/imu/nav_all（对应 robot_external_bridge 的 /robot/imu/nav_all），并在回调函数中读取加速度、角速度、欧拉角、四元数、GNSS 经纬高、东北天速度、UTC 时间、融合/GNSS 状态、温度与气压等信息。

订阅 QoS 为 `best_effort`、`keep_last`，深度为 `5`。

```cpp
#include <chrono>
#include <iostream>
#include <thread>
#include <zv/robot/channel/channel_subscriber.hpp>

#include "NavAll_.hpp"

// 订阅的话题名（IMU / 组合导航融合数据）
static const std::string NAV_ALL_TOPIC = "rt/robot/imu/nav_all";

using namespace zv::robot;
using namespace zv::common;

// 1. 消息回调函数，当有 NavAll_ 消息到达指定话题时，SDK 自动调用该函数
void Handler(const void * msg)
{
    // 将通用指针转换为具体的 NavAll_ 消息类型
    const yesense_interface::msg::dds_::NavAll_ * nav_msg = (const yesense_interface::msg::dds_::NavAll_ *)msg;

    // 取出各子结构体引用
    const auto & acc = nav_msg->acc_();
    const auto & gyro = nav_msg->gyro_();
    const auto & euler = nav_msg->euler_();
    const auto & quat = nav_msg->quat_();
    const auto & pos = nav_msg->pos_();
    const auto & vel = nav_msg->vel_();
    const auto & status = nav_msg->status_();
    const auto & temp = nav_msg->temp_();
    const auto & pressure = nav_msg->pressure_();
    const auto & utc = nav_msg->utc_();
    uint16_t tid = nav_msg->tid_().tid_();

    // uint8_t 直接输出会被当作字符，转 int 打印
    std::cout << "===== IMU NavAll =====" << std::endl;
    std::cout << "  tid: " << tid << std::endl;
    std::cout << "  acc  [x, y, z]: " << acc.x_() << ", " << acc.y_() << ", " << acc.z_() << std::endl;
    std::cout << "  gyro [x, y, z]: " << gyro.x_() << ", " << gyro.y_() << ", " << gyro.z_() << std::endl;
    std::cout << "  euler [pitch, roll, yaw]: " << euler.pitch_() << ", " << euler.roll_() << ", " << euler.yaw_()
              << std::endl;
    std::cout << "  quat [q0, q1, q2, q3]: " << quat.q0_() << ", " << quat.q1_() << ", " << quat.q2_() << ", "
              << quat.q3_() << std::endl;
    std::cout << "  gnss [lon, lat, alt]: " << pos.longitude_() << ", " << pos.latitude_() << ", " << pos.altitude_()
              << std::endl;
    std::cout << "  vel  [e, n, u]: " << vel.vel_e_() << ", " << vel.vel_n_() << ", " << vel.vel_u_() << std::endl;
    std::cout << "  utc  [" << static_cast<int>(utc.year_()) << "-" << static_cast<int>(utc.month_()) << "-"
              << static_cast<int>(utc.day_()) << " " << static_cast<int>(utc.hour_()) << ":"
              << static_cast<int>(utc.min_()) << ":" << static_cast<int>(utc.sec_()) << "." << utc.ms_() << "]"
              << std::endl;
    std::cout << "  status [fusion, gnss]: " << static_cast<int>(status.fusion_status_()) << ", "
              << static_cast<int>(status.gnss_status_()) << std::endl;
    std::cout << "  temp: " << temp.temp_() << std::endl;
    std::cout << "  pressure: " << pressure.val_() << std::endl;
}

int main()
{
    // 2. 初始化 Channel 工厂，管理底层通信资源
    ChannelFactory::Instance()->Init(0);

    // 3. 创建 Subscriber 对象，绑定话题和消息类型
    ChannelSubscriber<yesense_interface::msg::dds_::NavAll_> subscriber(NAV_ALL_TOPIC);

    // 4. 注册回调函数，QoS 使用 best_effort / keep_last / depth 5
    subscriber.InitChannel(Handler, 5, false);

    // 5. 保持进程运行，Subscriber 在内部线程接收消息并调用 Handler
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(10));
    }

    return 0;
}
```

> 该示例对应 `examples/CMakeLists.txt` 中的 `imuNavSubscriber` 构建目标，编译后生成 `imuNavSubscriber` 可执行文件。

**DDS 相机预览示例**

示例路径：examples/sensor/camera_subscriber.cpp

`CameraSubscriber` 订阅 head 相机的压缩图像，通过 `TakeFrame()` 非阻塞获取最新帧。
运行前确保相机驱动已发布图像，并按实际环境设置话题、网卡和域 ID；

```cpp
#include <unistd.h>

#include <iostream>
#include <map>
#include <zv/robot/media/camera_subscriber.hpp>

int main()
{
    // 1. 配置相机名称与完整 DDS 话题的映射
    const std::map<std::string, std::string> topics{
        {"head", "rt/media/camera/head/color/image_raw/compressed"}
    };

    // 2. 创建并初始化 CameraSubscriber，绑定相机名称与话题
    zv::robot::CameraSubscriber subscriber;
    subscriber.Init(0, "", topics);
    // 使用配置文件时，将上一行替换为：
    // subscriber.Init("examples/config/dds.json", topics);

    // 3. 持续轮询各相机的最新压缩图像
    zv::robot::CameraFrame frame;
    while (true) {
        for (const auto & [name, topic] : topics) {
            // TakeFrame 非阻塞返回该相机是否有新的可用帧。
            if (subscriber.TakeFrame(name, frame)) {
                // 4. 输出相机名称、图像帧标识、压缩格式和数据长度
                std::cout << name << ": " << frame.frame_id << ", " << frame.format << ", " << frame.data.size()
                          << " bytes" << std::endl;
            }
        }
        // 5. 每 100ms 轮询一次，避免空轮询占用 CPU
        usleep(100000);
    }

    return 0;
}
```

**Livox 雷达点云订阅**

- 默认订阅 ROS 2 话题 `/livox/lidar`，对应 DDS 话题 `rt/livox/lidar`，消息为 `livox_ros_driver2/msg/CustomMsg`。C++ 示例见 `examples/sensor/lidar_subscriber.cpp`。
- `CustomMsg` 包含采集时间基准、设备 ID、点数及 `CustomPoint` 数组。每个点含相对时间偏移、XYZ（米）、反射率、标签和线号。

**球检测示例**

- `examples/sensor/ball_subscriber.cpp` 订阅固件配置的 `robot_interfaces/msg/Ball` 话题，读取消息头、`x`、`y` 和 `confidence`。坐标含义以发布端为准。

**手部 IK、物品检测与灵巧手**

初始化 `ChannelFactory` 后，抓取、放置、检测、IK 和单次手指位置控制使用 `<zv/robot/hand/hand_skill_client.hpp>` 的 `HandSkillClient`，由 `zv_api` 提供 RPC。灵巧手状态与 TF 使用 `<zv/robot/hand/hand_skills.hpp>`。C++ 示例见 `examples/lowcmd/hand_skills.cpp`。

| 接口 | 话题 | 说明 |
| --- | --- | --- |
| `HandSkillClient::Grasp` | `/rpc/hand/{request,response}` | 发送物品名。返回 `0` 成功、`-1` 不可达、`-2` 抓取失败。 |
| `HandSkillClient::Place` | `/rpc/hand/{request,response}` | 使用该臂默认放置位或填写末端坐标（米）、可选姿态及松手前保持时间（秒）。 |
| `HandSkillClient::DetectObjects` | `/rpc/hand/{request,response}` | 触发单次检测并返回物品列表。每项含类别、父子坐标系、位置（米）与姿态（xyzw）。空列表表示未检出。 |
| `HandSkillClient::Solve` | `/rpc/hand/{request,response}` | 输入抓取中心位姿（米、四元数 xyzw），参考帧可传 `torso_link` 或按运行模型指定。返回可达性、缓存标记、求解状态和单点 7 关节结果（rad）。仅触发求解。 |
| `HandSkillClient::SetPositions` | `/rpc/hand/{request,response}` | 单次发送指定侧的 6 路手指目标位置，范围 0～1000。返回发送结果。 |
| `HandTransformClient::LookupTransform` | `/hand_tf/tf`、`/hand_tf/tf_static` | 查询源坐标系在目标坐标系中的最新位姿。支持多级静态与动态变换，动态反馈接收有效期默认 1000 ms。 |
| `Revo2Client::SetPositions`、`GetPositions` | `/robot/tool_control/tool_cmd`、`/robot/tool_control/tool_states` | 每侧 6 路位置按拇指弯曲、拇指侧摆、食指、中指、无名指、小指排序，范围 0～1000。每个客户端对同侧变化目标发送一次，查询返回所选侧最新实测位置。 |

#### 消息类型介绍

以下消息类型均位于命名空间 `robot_interfaces::msg::dds_`，字段名末尾保留 DDS 生成的 `_` 后缀。

**单个关节状态（JointState_）**

| 字段名              | 类型        | 描述                                                         |
| ------------------- | ----------- | ------------------------------------------------------------ |
| **joint_name_**     | std::string | 关节名称                                                     |
| **position_**       | float       | 当前位置（rad 或 m）                                         |
| **velocity_**       | float       | 当前速度（rad/s 或 m/s）                                     |
| **effort_**         | float       | 当前力矩/推力（Nm 或 N）                                     |
| **motor_temp_**     | float       | 电机温度（摄氏度），不可用时为 0                             |
| **mos_temp_**       | float       | MOS 温度（摄氏度） |
| **motor_error_**    | uint8_t     | 电机驱动底层故障码，由 Encos/EtherCAT 直接读取               |
| **enabled_**        | bool        | 当前关节是否处于使能状态                                     |
| **joint_error_**    | uint8_t     | 关节错误码，取值为 `JOINT_ERR_*` 常量                        |
| **error_message_**  | std::string | 人类可读错误说明；无错误时可为空字符串                       |

`joint_error_` 取值（`JointState_Constants`）：

| 常量                              | 值 | 含义                       |
| --------------------------------- | -- | -------------------------- |
| **JOINT_ERR_NONE_**               | 0  | 关节正常                   |
| **JOINT_ERR_MOTOR_WARN_**         | 1  | 电机或驱动器底层告警       |
| **JOINT_ERR_INVALID_ANGLE_STATE_**| 2  | 反馈角度/位置非法          |
| **JOINT_ERR_INVALID_ANGLE_CMD_**  | 3  | 目标角度/位置命令非法      |
| **JOINT_ERR_ZERO_ABSENCE_**       | 4  | 零位缺失或零点状态异常     |

**多关节状态帧（JointStates_）**

| 字段名                       | 类型                       | 描述                                                        |
| ---------------------------- | -------------------------- | ----------------------------------------------------------- |
| **header_**                  | std_msgs::msg::dds_::Header_ | 标准消息头，stamp 为反馈生成时间                          |
| **sequence_**                | uint32_t                   | 状态帧序号，用于检测丢帧、乱序或重复                        |
| **last_command_trace_id_**   | uint64_t                   | 最近一次被接收/应用的命令 trace_id                          |
| **last_command_sequence_**   | uint32_t                   | 最近一次被接收/应用的命令帧序号              |
| **states_**                  | std::vector<JointState_>   | 关节状态列表，建议按机器人配置中的关节顺序排列              |

**统一高层控制意图（RobotIntent_）**

| 字段名                 | 类型                          | 描述                                                                 |
| ---------------------- | ----------------------------- | -------------------------------------------------------------------- |
| **header_**            | std_msgs::msg::dds_::Header_  | 标准消息头，stamp 用于判断意图是否过期                               |
| **source_**            | std::string                   | 意图来源，例如 `teleop`、`http`、`mqtt`、`sdk`、`cloud`、`test`      |
| **intent_type_**       | std::string                   | 意图类型：`status`、`motion`、`mode`、`model`、`config`、`reset`     |
| **command_**           | std::string                   | 具体命令，例如 `ready`、`walk`、`switch_mode`、`switch_model`、`speed` |
| **action_**            | std::string                   | 命令对象或参数；mode 用 `rl`/`rule`，model 用模型名，config 用配置值 |
| **linear_x_mps_**      | float                         | 期望前进速度（m/s）                                                  |
| **linear_y_mps_**      | float                         | 期望侧向速度（m/s）                                                  |
| **angular_z_radps_**   | float                         | 期望偏航角速度（rad/s）                                              |
| **priority_**          | uint8_t                       | 意图优先级                                                           |

**机器人系统状态（RobotState_）**

| 字段名                       | 类型                          | 描述                                                       |
| ---------------------------- | ----------------------------- | ---------------------------------------------------------- |
| **header_**                  | std_msgs::msg::dds_::Header_  | 标准消息头，stamp 为状态生成时间                           |
| **state_**                   | uint8_t                       | 当前系统状态，取 `STATE_*` 常量                            |
| **state_name_**              | std::string                   | 状态名称，便于日志和外部 API 展示                          |
| **active_mode_**             | std::string                   | 当前活动模式，例如 `idle`、`rl`、`rule`、`debug`           |
| **active_control_source_**   | std::string                   | 当前获得控制权的来源，例如 `teleop`、`api`、`rl_manager`   |
| **active_rl_model_**         | std::string                   | 当前活动 RL 模型名称；非 RL 模式可为空                     |
| **fault_active_**            | bool                          | 当前是否处于故障状态                                       |
| **fault_reason_**            | std::string                   | 当前主要故障原因；无故障时可为空                           |

`state_` 取值（`RobotState_Constants`）：`STATE_BOOTING_=0`、`STATE_INIT_=1`、`STATE_IDLE_=2`、`STATE_DO_READY_=3`、`STATE_READY_=4`、`STATE_RL_STANDBY_=5`、`STATE_RL_ACTIVE_=6`、`STATE_RULE_STANDBY_=7`、`STATE_RULE_ACTIVE_=8`、`STATE_TRANSITIONING_=9`、`STATE_FAULT_=10`、`STATE_DAMP_=11`、`STATE_SHUTDOWN_=12`。

**头部控制指令（HeadControl_）**

| 字段名            | 类型   | 描述                                    |
| ----------------- | ------ | --------------------------------------- |
| **yaw_**          | float  | 目标偏航角（度，-180 ~ 180）            |
| **pitch_**        | float  | 目标俯仰角（度，-180 ~ 180）            |
| **is_relative_**  | bool   | true=相对角度，false=绝对角度           |

**版本信息（VersionInfo_）**

| 字段名            | 类型        | 描述                              |
| ----------------- | ----------- | --------------------------------- |
| **version_**      | std::string | 版本号，例如 `zl_robot-v1.1.11`   |
| **release_date_** | std::string | 发布日期，例如 `2025-07-17`       |

**其他状态消息**

| 结构体            | 关键字段                                                                                                |
| ----------------- | ------------------------------------------------------------------------------------------------------- |
| **BatteryInfo_**  | 总压、电流、SOC、寿命、温度、电压/温度统计、MOS 状态、电池状态、限流/保护信息                            |
| **DriverStatus_** | 驱动状态（`STATUS_*`）、在线状态、故障状态、关节总数/活动/故障计数、故障关节名称列表                    |
| **SystemStatus_** | CPU/内存/磁盘占用率与温度、电池电压/电流/SOC、音量、是否静音及各项阈值告警标志                            |
| **RlManagerStatus_** | 节点在线、模型加载/就绪、推理活动/错误、活动模型、模型类型、推理频率及最近推理耗时                     |
| **SpeakStatus_**  | 播放状态（`STATE_IDLE/PLAYING/PAUSED`）、当前文本、队列长度                                              |
| **AudioRequest_** | 请求类型 `kind_`（提示文本/文件/临时 TTS）、内容 `name_`、优先级 `priority_`、中断标志 `interrupt_` |
| **FollowControl_** | 跟随控制命令 `command_`（进入/退出跟踪模式） |
| **RlModelInfo_** | 模型名称 `name_`、别名 `alias_`、分类 `category_`、后端 `backend_`、时长 `duration_sec_`、时长有效标志 `has_duration_` |

Python 对应提供 `AudioRequest_`、`FollowControl_`、`RlModelInfo_` 类型，
以及 `ChannelPublisher_AudioRequest_`、`ChannelPublisher_FollowControl_` 发布器。
常量位于 `AudioRequest_Constants`（`KIND_TIP_`、`KIND_FILE_`、`KIND_TEXT_`）和
`FollowControl_Constants`（`ENTER_TRACK_MODE_`、`EXIT_TRACK_MODE_`）子模块。

#### IMU / 导航消息类型

以下消息类型位于命名空间 `yesense_interface::msg::dds_`，用于 IMU 与组合导航融合数据（话题 `rt/robot/imu/nav_all`）。

**组合导航总成（NavAll_）**

| 字段名         | 类型        | 描述                 |
| -------------- | ----------- | -------------------- |
| **tid_**       | Tid_        | 帧/线程标识          |
| **acc_**       | ThreeAxis_  | 三轴加速度           |
| **gyro_**      | ThreeAxis_  | 三轴角速度           |
| **euler_**     | EulerAngle_ | 欧拉角               |
| **quat_**      | Quat_       | 四元数               |
| **temp_**      | SensorTemp_ | 传感器温度           |
| **pos_**       | GnssPos_    | GNSS 位置            |
| **status_**    | NavStatus_  | 导航状态             |
| **vel_**       | Vel_        | 速度（东北天）       |
| **utc_**       | Utc_        | UTC 时间             |
| **pressure_**  | Pressure_   | 气压                 |

**子结构体字段**

| 结构体        | 字段（类型）                                                                        |
| ------------- | ----------------------------------------------------------------------------------- |
| Tid_          | tid_(uint16_t)                                                                       |
| ThreeAxis_    | x_/y_/z_(float)                                                                      |
| EulerAngle_   | pitch_/roll_/yaw_(float)                                                             |
| Quat_         | q0_/q1_/q2_/q3_(double)                                                              |
| GnssPos_      | longitude_(double)、latitude_(double)、altitude_(float)                             |
| Vel_          | vel_e_/vel_n_/vel_u_(float)                                                          |
| NavStatus_    | fusion_status_(uint8_t)、gnss_status_(uint8_t)                                       |
| SensorTemp_   | temp_(float)                                                                         |
| Utc_          | year_(uint16_t)、month_/day_/hour_/min_/sec_(uint8_t)、ms_(uint32_t)                 |
| Pressure_     | val_(float)                                                                          |
