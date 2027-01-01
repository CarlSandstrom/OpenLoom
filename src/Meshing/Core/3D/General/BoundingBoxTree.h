#pragma once

#include "Common/Types.h"

#include <cstddef>
#include <utility>
#include <vector>

namespace Meshing
{

/**
 * @brief A binary tree over a fixed set of axis-aligned boxes, answering which
 * of them are near a point or along a segment without testing them all.
 *
 * An item is known by its box's index in the vector given to the constructor;
 * one with an empty box is never visited. Items are visited in the order the
 * tree holds them, not by index, so a caller whose result depends on the order
 * has to sort them.
 */
class BoundingBoxTree
{
public:
    BoundingBoxTree() = default;
    explicit BoundingBoxTree(const std::vector<Eigen::AlignedBox3d>& boxes);

    /// Calls visitor(index) for every item whose box lies within bound of point,
    /// up to rounding: a box on the limit is always visited. The visitor may
    /// lower bound, which narrows the rest of the search; the nearer half of the
    /// tree is searched first, so that this takes effect early.
    template <typename Visitor>
    void visitWithin(const Point3D& point, double& bound, Visitor&& visitor) const;

    /// Calls visitor(index) for every item whose box segment (a, b) meets;
    /// touching the box counts. Makes no allowance for rounding: a caller that
    /// must not miss a box pads the boxes.
    template <typename Visitor>
    void visitAlongSegment(const Point3D& a, const Point3D& b, Visitor&& visitor) const;

private:
    struct Item
    {
        std::size_t index;
        Eigen::AlignedBox3d box;
    };

    /// Covers items_[itemsBegin, itemsEnd). An inner node's first child follows
    /// it directly in nodes_.
    struct Node
    {
        Eigen::AlignedBox3d box;
        std::size_t itemsBegin;
        std::size_t itemsEnd;
        std::size_t secondChild = 0; // 0 in a leaf

        bool isLeaf() const { return secondChild == 0; }
    };

    /// Appends the node over items_[itemsBegin, itemsEnd) and all nodes below it.
    void appendNode(std::size_t itemsBegin, std::size_t itemsEnd);

    bool isBeyond(double distance, double bound) const;
    static bool segmentMeetsBox(const Point3D& a, const Point3D& b, const Eigen::AlignedBox3d& box);

    template <typename Visitor>
    void visitNodeWithin(std::size_t nodeIndex, const Point3D& point, double& bound, Visitor& visitor) const;

    template <typename Visitor>
    void visitNodeAlongSegment(std::size_t nodeIndex, const Point3D& a, const Point3D& b, Visitor& visitor) const;

    std::vector<Item> items_;
    std::vector<Node> nodes_; // the root first; empty without items
    double roundingMargin_ = 0.0;
};

template <typename Visitor>
void BoundingBoxTree::visitWithin(const Point3D& point, double& bound, Visitor&& visitor) const
{
    if (!nodes_.empty()) visitNodeWithin(0, point, bound, visitor);
}

template <typename Visitor>
void BoundingBoxTree::visitAlongSegment(const Point3D& a, const Point3D& b, Visitor&& visitor) const
{
    if (!nodes_.empty()) visitNodeAlongSegment(0, a, b, visitor);
}

template <typename Visitor>
void BoundingBoxTree::visitNodeWithin(std::size_t nodeIndex, const Point3D& point, double& bound, Visitor& visitor) const
{
    auto& node = nodes_[nodeIndex];
    if (node.isLeaf())
    {
        for (auto i = node.itemsBegin; i < node.itemsEnd; ++i)
            if (!isBeyond(items_[i].box.exteriorDistance(point), bound)) visitor(items_[i].index);
        return;
    }

    auto nearChild = nodeIndex + 1;
    auto farChild = node.secondChild;
    auto nearDistance = nodes_[nearChild].box.exteriorDistance(point);
    auto farDistance = nodes_[farChild].box.exteriorDistance(point);
    if (farDistance < nearDistance)
    {
        std::swap(nearChild, farChild);
        std::swap(nearDistance, farDistance);
    }
    if (!isBeyond(nearDistance, bound)) visitNodeWithin(nearChild, point, bound, visitor);
    if (!isBeyond(farDistance, bound)) visitNodeWithin(farChild, point, bound, visitor);
}

template <typename Visitor>
void BoundingBoxTree::visitNodeAlongSegment(std::size_t nodeIndex,
                                            const Point3D& a,
                                            const Point3D& b,
                                            Visitor& visitor) const
{
    auto& node = nodes_[nodeIndex];
    if (!segmentMeetsBox(a, b, node.box)) return;
    if (node.isLeaf())
    {
        for (auto i = node.itemsBegin; i < node.itemsEnd; ++i)
            if (segmentMeetsBox(a, b, items_[i].box)) visitor(items_[i].index);
        return;
    }
    visitNodeAlongSegment(nodeIndex + 1, a, b, visitor);
    visitNodeAlongSegment(node.secondChild, a, b, visitor);
}

} // namespace Meshing
