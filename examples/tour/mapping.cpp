// 导览前准备：建图、保存地图、启动定位和读取点位。机器人移动由遥控器完成。
#include <cmath>
#include <iomanip>
#include <iostream>
#include <zv/robot/slam/slam_client.hpp>
#include <zv/third_party/nlohmann_json/json.hpp>

#include "../dds_options.hpp"
#include "../example_runtime.hpp"

using Json = nlohmann::json;

void CheckCode(int32_t code, const std::string & operation)
{
    if (code != 0 && code != 1)
        throw std::runtime_error(operation + " failed, code=" + std::to_string(code));
}

void WaitState(zv::robot::SlamClient & client, const std::string & scene, const std::string & expected, int timeout)
{
    const bool ready = example::WaitFor(std::chrono::seconds(timeout), [&] {
        std::string state, current_scene;
        CheckCode(client.GetState(state, current_scene), "GetState");
        if (state != "IDLE" && current_scene != scene)
            throw std::runtime_error("SLAM scene mismatch: " + current_scene);
        return state == expected && current_scene == scene;
    }, std::chrono::milliseconds(500));
    if (!ready) throw std::runtime_error("Interrupted or timed out waiting for " + expected);
    std::cout << "state=" << expected << ", scene_id=" << scene << std::endl;
}

Json Point(const Json & data)
{
    if (data.at("pose_error").get<double>() >= 1000)
        throw std::runtime_error("Localization pose is unavailable");
    const auto & pose = data.at("global_pose");
    const double x = pose.at("position").at("x").get<double>();
    const double y = pose.at("position").at("y").get<double>();
    double yaw;
    if (pose.contains("orientation")) {
        const auto & q = pose.at("orientation");
        const double qx = q.at("q_x").get<double>(), qy = q.at("q_y").get<double>();
        const double qz = q.at("q_z").get<double>(), qw = q.at("q_w").get<double>();
        const double norm = qx*qx + qy*qy + qz*qz + qw*qw;
        if (!std::isfinite(norm)) throw std::runtime_error("Invalid quaternion");
        if (norm > 0) yaw = std::atan2(2*(qw*qz + qx*qy), norm - 2*(qy*qy + qz*qz));
        else yaw = pose.at("euler_angle").at("y").get<double>();
    } else {
        yaw = pose.at("euler_angle").at("y").get<double>();
    }
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
        !std::isfinite(data.at("pose_error").get<double>()))
        throw std::runtime_error("Invalid pose");
    return Json{{"coordinateX", x}, {"coordinateY", y}, {"coordinateA", yaw}};
}

int main(int argc, const char * const argv[])
{
    try {
        const auto args = example::ParseDdsArguments(argc, argv, {"action", "scene_id", "name", "timeout"});
        if (args.help || argc == 1) {
            std::cout << "用法：tourMapping --action=start|stop|init|point --scene_id=<scene> [--name=p1]\n"
                         "            [--timeout=60] [--use_config] [--network_interface=<iface>]\n"
                         "start 室内建图，stop 保存地图，init 等待 NAV_READY，point 输出 x/y/yaw。\n"
                         "请用遥控器移动机器人。保存地图并完成定位后再记录点位。\n";
            return 0;
        }
        const auto action = example::RequireOption(args, "action");
        const auto scene = example::RequireOption(args, "scene_id");
        if (action != "start" && action != "stop" && action != "init" && action != "point")
            throw std::invalid_argument("Unknown action");
        const int timeout = args.values.count("timeout") ? example::ParseInteger(args.values.at("timeout"), 1, 86400) : 60;
        const std::string name = args.values.count("name") ? example::RequireOption(args, "name") : "p1";
        example::InitDds(args.network_interface, args.use_config);
        example::InstallStopHandler();
        zv::robot::SlamClient client;
        client.Init();
        client.SetTimeout(10.f);
        std::string data;
        if (action == "start") {
            CheckCode(client.StartMapping(scene, "indoor", data), "StartMapping");
            std::cout << data << std::endl;
            WaitState(client, scene, "MAPPING_RUNNING", timeout);
            std::cout << "Mapping started; move the robot with the remote controller." << std::endl;
        } else if (action == "stop") {
            const auto code = client.StopMapping(scene, data);
            CheckCode(code, "StopMapping");
            std::cout << data << std::endl;
            if (code == 0) {
                std::cout << "Stop accepted; map saving is not yet confirmed. Check SLAM result before init." << std::endl;
                return 0;
            }
            std::cout << "Map saved. Backend map_path: data/maps/" << scene
                      << "/ (relative to the SLAM deployment data root; not a local download)" << std::endl;
            std::vector<zv::robot::FileInfo> files;
            CheckCode(client.QueryMap(files), "QueryMap");
            for (const auto & file : files)
                if (file.name.rfind(scene + "/", 0) == 0) std::cout << file.name << " -> " << file.path << '\n';
            std::cout << "Run --action=init before recording points." << std::endl;
        } else if (action == "init") {
            std::string state, current_scene;
            CheckCode(client.GetState(state, current_scene), "GetState");
            if (state != "NAV_READY" || current_scene != scene) {
                CheckCode(client.InitPose(scene, true, zv::robot::NavPose{}, data), "InitPose");
                std::cout << data << std::endl;
            }
            WaitState(client, scene, "NAV_READY", timeout);
            std::cout << "Localization ready; points and navigation may now be used." << std::endl;
        } else {
            std::string state, current_scene;
            CheckCode(client.GetState(state, current_scene), "GetState");
            if (state != "NAV_READY" || current_scene != scene)
                throw std::runtime_error("Run init for this scene and wait for NAV_READY before recording points");
            CheckCode(client.GetPoseState(data), "GetPoseState");
            const auto point = Point(Json::parse(data));
            std::cout << std::fixed << std::setprecision(4) << name << ": {x: " << point.at("coordinateX").get<double>()
                      << ", y: " << point.at("coordinateY").get<double>() << ", a: " << point.at("coordinateA").get<double>() << "}\n";
            auto waypoint = point;
            waypoint["name"] = name;
            std::cout << "tour waypoint: " << waypoint.dump() << std::endl;
        }
        return 0;
    } catch (const std::exception & error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
