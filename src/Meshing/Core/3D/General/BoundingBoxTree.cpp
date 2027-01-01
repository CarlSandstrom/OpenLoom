#include "Meshing/Core/3D/General/BoundingBoxTree.h"

#include <algorithm>
#include <tuple>

namespace Meshing
{

namespace
{

constexpr std::size_t MAXIMUM_ITEMS_PER_LEAF = 4;

// How far beyond the bound a box is still visited, relative to the bound and to
// the largest coordinate: far above the rounding of a distance between them.
constexpr double ROUNDING_FRACTION = 1e-12;

} // namespace

BoundingBoxTree::BoundingBoxTree(const std::vector<Eigen::AlignedBox3d>& boxes)
{
    for (std::size_t index = 0; index < boxes.size(); ++index)
        if (!boxes[index].isEmpty()) items_.push_back({index, boxes[index]});
    if (items_.empty()) return;

    appendNode(0, items_.size());
    auto& bounds = nodes_.front().box;
    roundingMargin_ = ROUNDING_FRACTION * bounds.min().cwiseAbs().cwiseMax(bounds.max().cwiseAbs()).maxCoeff();
}

void BoundingBoxTree::appendNode(std::size_t itemsBegin, std::size_t itemsEnd)
{
    Node node{{}, itemsBegin, itemsEnd};
    Eigen::AlignedBox3d centres;
    for (auto i = itemsBegin; i < itemsEnd; ++i)
    {
        node.box.extend(items_[i].box);
        centres.extend(items_[i].box.center());
    }
    auto nodeIndex = nodes_.size();
    nodes_.push_back(node);
    if (itemsEnd - itemsBegin <= MAXIMUM_ITEMS_PER_LEAF) return;

    int axis = 0;
    centres.sizes().maxCoeff(&axis);
    auto orderAlongAxis = [axis](const Item& item0, const Item& item1)
    {
        return std::tuple(item0.box.center()[axis], item0.index) < std::tuple(item1.box.center()[axis], item1.index);
    };
    auto itemsMiddle = itemsBegin + (itemsEnd - itemsBegin) / 2;
    auto itemIterator = [this](std::size_t i)
    { return items_.begin() + static_cast<std::ptrdiff_t>(i); };
    std::nth_element(itemIterator(itemsBegin), itemIterator(itemsMiddle), itemIterator(itemsEnd), orderAlongAxis);

    appendNode(itemsBegin, itemsMiddle);
    nodes_[nodeIndex].secondChild = nodes_.size();
    appendNode(itemsMiddle, itemsEnd);
}

bool BoundingBoxTree::isBeyond(double distance, double bound) const
{
    return distance > bound * (1.0 + ROUNDING_FRACTION) + roundingMargin_;
}

// Clips the segment's parameter range to the box (slab method).
bool BoundingBoxTree::segmentMeetsBox(const Point3D& a, const Point3D& b, const Eigen::AlignedBox3d& box)
{
    double entry = 0.0;
    double exit = 1.0;
    for (int axis = 0; axis < 3; ++axis)
    {
        auto direction = b[axis] - a[axis];
        if (direction == 0.0)
        {
            if (a[axis] < box.min()[axis] || a[axis] > box.max()[axis]) return false;
            continue;
        }
        auto parameterAtMinimum = (box.min()[axis] - a[axis]) / direction;
        auto parameterAtMaximum = (box.max()[axis] - a[axis]) / direction;
        entry = std::max(entry, std::min(parameterAtMinimum, parameterAtMaximum));
        exit = std::min(exit, std::max(parameterAtMinimum, parameterAtMaximum));
    }
    return entry <= exit;
}

} // namespace Meshing
