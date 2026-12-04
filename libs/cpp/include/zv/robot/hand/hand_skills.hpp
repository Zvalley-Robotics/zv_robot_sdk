#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace zv::robot
{
enum class HandSide { Left, Right };
struct HandPose
{
    std::array<double, 3> position{};
    std::array<double, 4> orientation{0, 0, 0, 1};  // x, y, z, w
};
struct ArmIkResult
{
    bool reachable{}, reused_plan{};
    int32_t error_code{};
    std::string message;
    std::vector<std::string> joint_names;
    std::vector<double> positions;
};
struct DetectedObject
{
    std::string name, frame_id, child_frame_id;
    HandPose pose;
};
// Initialize ChannelFactory before constructing. Each instance owns its DDS endpoints.
class HandTransformClient
{
public:
    HandTransformClient();
    HandPose LookupTransform(const std::string & target, const std::string & source, int max_age_ms = 1000);

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
};
class Revo2Client
{
public:
    Revo2Client();
    bool SetPositions(HandSide side, const std::array<int, 6> & positions);
    std::array<int, 6> GetPositions(HandSide side, int max_age_ms = 1000);

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
};
}  // namespace zv::robot
