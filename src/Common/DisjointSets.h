#pragma once

#include <cstddef>
#include <vector>

namespace Common
{

/**
 * @brief Disjoint sets over the indices 0 .. count - 1 (union-find), with path
 * halving.
 */
class DisjointSets
{
public:
    explicit DisjointSets(std::size_t count);

    /// The index that represents the set holding index.
    std::size_t findRoot(std::size_t index);

    /// Joins the sets holding index0 and index1. False when they already were
    /// one set.
    bool unite(std::size_t index0, std::size_t index1);

    std::size_t getSetCount() const;

private:
    std::vector<std::size_t> parents_;
    std::size_t setCount_;
};

} // namespace Common
