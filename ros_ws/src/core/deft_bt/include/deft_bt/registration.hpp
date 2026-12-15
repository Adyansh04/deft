#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <string>

#include "deft_bt/ros_leaf.hpp"

namespace deft_bt
{

/**
 * @brief Registers every skill leaf under the name the trees use for it.
 * @param factory The factory.
 * @param context What the leaves take from the executor; copied into each leaf.
 */
void registerLeaves(BT::BehaviorTreeFactory & factory, const RosContext & context);

/**
 * @brief The TreeNodesModel of the skill leaves, the palette Groot2 edits trees with.
 * @param factory A factory with the leaves registered.
 * @return XML text, each leaf's ports in order of name.
 */
[[nodiscard]] std::string leafModelXml(const BT::BehaviorTreeFactory & factory);

}  // namespace deft_bt
