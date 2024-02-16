#pragma once

#include <memory>
#include <map>
#include <vector>

/**
 * Forward declarations for main CommonRoad-Reach classes.
 */

namespace reach {
class Configuration;
using ConfigurationPtr = std::shared_ptr<Configuration>;

class ReachNode;
using ReachNodePtr = std::shared_ptr<ReachNode>;
using ReachNodeList = std::vector<ReachNodePtr>;

class ReachableSet;

using ReachAnalysis = std::map<int, ReachNodeList>;
}  // namespace reach
