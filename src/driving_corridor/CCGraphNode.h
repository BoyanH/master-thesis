#pragma once
#include <memory>
#include "fwd/creach.h"

namespace fub_reachability_based_planner::driving_corridor {

class CCGraphNode;
using CCGraphNodePtr = std::shared_ptr<CCGraphNode>;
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
   protected:
    struct Private {};

   public:
    explicit CCGraphNode(reach::ReachNodeList, Private);
    CCGraphNode(reach::ReachNodeList, const std::shared_ptr<CCGraphNode> &, Private);

    virtual ~CCGraphNode() = default;

    /**
     * A weighted edge in the implicit driving corridor graph.
     */
    struct Edge {
        double weight;
        std::shared_ptr<CCGraphNode> target;
    };

    std::vector<Edge> getOutgoingEdges();

    CCGraphNodePtr getParentNode();

    reach::ReachNodeList getReachableNodes();

    bool isRoot() const;

    bool isLeaf() const;

   protected:
    virtual reach::ReachNodeList getPredecessorReachNodes();
    virtual double getCCWeight(const reach::ReachNodeList & component) = 0;
    virtual Edge makeEdge(const reach::ReachNodeList & component, double weight) = 0;
    int _step;

   private:
    reach::ReachNodeList _nodes;

    // TODO: this isn't intuitive, comment why it was done that way.
    CCGraphNodePtr _parent;
};
}  // namespace fub_reachability_based_planner::driving_corridor
