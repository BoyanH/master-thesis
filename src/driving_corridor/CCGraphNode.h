#pragma once
#include <memory>
#include "reachability/fwd/creach.h"

namespace fub_reachability_based_planner::driving_corridor {

// TODO: Decide whether this child relationship isn't confusing,
//       as we are now pretty much looking at the reachability analysis upside down.

/**
 * Implicit graph representation of connected components m-ary tree.
 * Each node in the graph is a connected component of `reach::ReachNodePtr`s
 * at a single discrete time step, from which the parent node can be reached.
 * Each path from a root (no parent node) to a leaf (no outgoing edges) node in this
 * graph is a driving corridor. The outgoing weighted edges of a node,
 * i.e. the edges to its children,
 * can be retrieved dynamically (i.e. computed) via `getOutgoingEdges()`.
 */
class CCGraphNode : public std::enable_shared_from_this<CCGraphNode> {
    struct Private{};
   public:
    explicit CCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>>, Private);
    CCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>>, const std::shared_ptr<CCGraphNode> &, Private);

    /**
     * A weighted edge in the implicit driving corridor graph.
     */
    struct Edge {
        double weight;
        std::shared_ptr<CCGraphNode> target;
    };

    static std::shared_ptr<CCGraphNode> root(std::vector<std::shared_ptr<reach::ReachNode>>);

    // TODO: Should we introduce some generic constraints here on the child ReachNodes here, so that
    //       the lateral driving corridor extraction can use them?
    std::vector<Edge> getOutgoingEdges();

    std::shared_ptr<CCGraphNode> getParentNode();

    std::vector<std::shared_ptr<reach::ReachNode>> getReachableNodes();

    bool isRoot() const;

    bool isLeaf() const;

   private:
    std::vector<std::shared_ptr<reach::ReachNode>> _nodes;
    int _step;

    // TODO: this isn't intuitive, comment why it was done that way.
    std::shared_ptr<CCGraphNode> _parent;
};
}