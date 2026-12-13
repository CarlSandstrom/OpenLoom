#include "Common/DisjointSets.h"

#include <numeric>

namespace Common
{

DisjointSets::DisjointSets(std::size_t count) :
    parents_(count),
    setCount_(count)
{
    std::iota(parents_.begin(), parents_.end(), 0);
}

std::size_t DisjointSets::findRoot(std::size_t index)
{
    while (parents_[index] != index)
    {
        parents_[index] = parents_[parents_[index]];
        index = parents_[index];
    }
    return index;
}

bool DisjointSets::unite(std::size_t index0, std::size_t index1)
{
    auto root0 = findRoot(index0);
    auto root1 = findRoot(index1);
    if (root0 == root1) return false;
    parents_[root1] = root0;
    --setCount_;
    return true;
}

std::size_t DisjointSets::getSetCount() const
{
    return setCount_;
}

} // namespace Common
