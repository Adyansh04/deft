#include "deft_bt/registration.hpp"

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/tree_node.h>
#include <behaviortree_cpp/xml_parsing.h>

#include <algorithm>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "deft_bt/ros_leaf.hpp"
#include "deft_bt/skills/find_objects.hpp"
#include "deft_bt/skills/move_arm_to_named_pose.hpp"
#include "deft_bt/skills/pick_object.hpp"
#include "deft_bt/skills/place_object.hpp"
#include "deft_bt/skills/place_target.hpp"
#include "deft_bt/skills/run_stage.hpp"
#include "deft_bt/skills/view_workspace.hpp"

namespace deft_bt
{

namespace
{

template <typename Leaf>
void registerLeaf(
    BT::BehaviorTreeFactory & factory, const std::string & id, const RosContext & context)
{
    factory.registerBuilder<Leaf>(
        id, [context](const std::string & name, const BT::NodeConfig & config) {
            return std::make_unique<Leaf>(name, config, context);
        });
}

}  // namespace

void registerLeaves(BT::BehaviorTreeFactory & factory, const RosContext & context)
{
    registerLeaf<MoveArmToNamedPose>(factory, "MoveArmToNamedPose", context);
    registerLeaf<ViewWorkspace>(factory, "ViewWorkspace", context);
    registerLeaf<FindObjects>(factory, "FindObjects", context);
    registerLeaf<PickObject>(factory, "PickObject", context);
    registerLeaf<PlaceObject>(factory, "PlaceObject", context);
    registerLeaf<PlaceTarget>(factory, "PlaceTarget", context);
    registerLeaf<RunStage>(factory, "RunStage", context);
}

std::string leafModelXml(const BT::BehaviorTreeFactory & factory)
{
    // Groot2 knows the built-in nodes.
    std::istringstream model(BT::writeTreeNodesModelXML(factory, false));
    // BehaviorTree.CPP orders the ports and stamps the root by its version: each leaf's ports, one
    // to a line, are sorted and the stamp dropped, so the palette changes only with the leaves.
    constexpr std::string_view kStamp = " BTCPP_version=\"";
    std::string text;
    std::vector<std::string> ports;
    for (std::string line; std::getline(model, line);)
    {
        if (line.contains("put_port name="))
        {
            ports.push_back(std::move(line));
            continue;
        }
        if (const auto at = line.find(kStamp); at != std::string::npos)
        {
            line.erase(at, line.find('"', at + kStamp.size()) + 1 - at);
        }
        std::ranges::sort(ports);
        for (const auto & port : ports)
        {
            text += port + '\n';
        }
        ports.clear();
        text += line + '\n';
    }
    return text;
}

}  // namespace deft_bt
