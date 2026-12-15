#include "deft_bt/skills/run_stage.hpp"

#include <behaviortree_cpp/basic_types.h>
#include <behaviortree_cpp/tree_node.h>

#include <string>
#include <utility>

#include "deft_bt/ros_action_node.hpp"
#include "deft_bt/ros_leaf.hpp"

namespace deft_bt
{

RunStage::RunStage(const std::string & name, const BT::NodeConfig & config, RosContext context)
    : SkillActionNode(name, config, std::move(context), "run_stage")
{}

BT::PortsList RunStage::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<std::string>("stage", "The stage's name in the task's stages, e.g. 'ring'."),
        BT::InputPort<bool>(
            "take_apart",
            false,
            "Take the stage apart: its part off its mate and back where it lay before."),
        BT::OutputPort<double>(
            "goal_error_m",
            "How far the stage's part ended from its goal (taken apart: its start), metres."),
    });
}

bool RunStage::fillGoal(Goal & goal)
{
    const auto stage = input<std::string>("stage");
    if (!stage)
    {
        return false;
    }
    goal.stage = *stage;
    goal.take_apart = input<bool>("take_apart").value_or(false);
    return true;
}

void RunStage::onSuccess(const Result & result)
{
    output("goal_error_m", result.goal_error_m);
}

}  // namespace deft_bt
