#pragma once
#include <memory>
#include "fwd/creach.h"

namespace fub_reachability_based_planner::driving_corridor {
class CCGraphNode;
using CCGraphNodePtr = std::shared_ptr<CCGraphNode>;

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
    /**
     * Used to provide public constructor needed for std::make_shared,
     * yet allow it to be called only internally, as the Private
     * instance needed will not be publicly available.
     * See https://en.cppreference.com/w/cpp/memory/enable_shared_from_this
     *
     * This makes sure a node can only be created via the `root` factory method
     * defined in subclasses. This makes sure each node is always
     * stored in a shared_ptr, allowing its children to share ownership of it.
     *
     * The `makeEdge` factory method works similarly (in conjunction with),
     * ensuring edges also use shared_ptr to the `target` node.
     */
    struct Private {};

   public:
    CCGraphNode(reach::ReachNodeList, Private);
    CCGraphNode(reach::ReachNodeList, CCGraphNodePtr, Private);

    virtual ~CCGraphNode() = default;

    /**
     * A weighted edge in the implicit driving corridor graph.
     */
    struct Edge {
        double weight;
        std::shared_ptr<CCGraphNode> target;
    };

    /**
     * As this is an implicit graph, this function dynamically computes
     * the edges and their weights. This is hence not a simple
     * getter method but rather computationally expensive.
     *
     * @return the edges to this node's child components
     */
    std::vector<Edge> getOutgoingEdges();

    CCGraphNodePtr getParentNode();

    /**
     * @return the connected component of reachable nodes corresponding to this graph node.
     */
    reach::ReachNodeList getReachableNodes();

    bool isRoot() const;
    bool isLeaf() const;

   protected:
    /**
     * Create a fake reach::ReachNode with connections to all final nodes.
     * This allows us to delegate determining connected components and stuff to the graph implementation.
     */
    static reach::ReachNodeList createFakeFinalNode(const reach::ReachNodeList & final_nodes);

    /**
     * This function aims to generalize the implementation between
     * longitudinal and lateral CC graphs. Longitudinally, these are
     * simply all predecessor nodes in the reachability graph.
     * Laterally, these need to also be compatible with the
     * existing longitudinal plan.
     *
     * @return the predecessor reach nodes, i.e. the ones getReachableNodes()
     * are reachable from in the previous discrete time step.
     */
    virtual reach::ReachNodeList getPredecessorReachNodes();

    /**
     * This function aims to generalize the implementation between
     * longitudinal and lateral CC graphs. Longitudinally,
     * we are optimizing for largest drivable area of corridors.
     * Laterally, we only care about the available length (1-dimensional)
     * in the lateral direction, as the longitudinal plan is readily fixed.
     *
     * @return the weight of an edge leading to the given connected component
     * of reachable sets
     */
    virtual double getCCWeight(const reach::ReachNodeList & component) = 0;

    /**
     * Allows subclasses to make edges to instances of their subclass.
     */
    virtual Edge makeEdge(reach::ReachNodeList component, double weight) = 0;

    /**
     * The discrete time step this node belongs to.
     */
    size_t _step;

    /**
     * The connected component of reachable nodes this graph node represents.
     */
    reach::ReachNodeList _nodes;

   private:
    /**
     * A shared pointer (ownership shared among children) to the parent node.
     * This allows us to only store the last node on a path from the root to
     * a leaf in the m-ary tree. The shortest path algorithm then doesn't
     * need to maintain a backtracking structure. Furthermore, it allows us
     * to automagically free memory once a subbranch of the tree is completely
     * explored. Hence, we are knowingly taking a performance impact
     * for the sake of keeping the complex logic as simple as possible.
     */
    CCGraphNodePtr _parent;
};
}  // namespace fub_reachability_based_planner::driving_corridor
