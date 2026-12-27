#pragma once

#include <string>
#include <vector>

namespace Topology3D
{

class Edge3D
{
public:
    Edge3D(const std::string& id,
           const std::string& startCornerId,
           const std::string& endCornerId,
           const std::vector<std::string>& adjacentSurfaceIds);

    const std::string& getStartCornerId() const;
    const std::string& getEndCornerId() const;
    const std::vector<std::string>& getAdjacentSurfaceIds() const;

private:
    std::string id_;
    std::string startCornerId_;
    std::string endCornerId_;
    std::vector<std::string> adjacentSurfaceIds_; // One entry per side: usually 2, 1 on an open edge, >2 if
                                                  // non-manifold; a seam or an edge inside a face repeats it
};

} // namespace Topology3D
