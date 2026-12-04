#include "Topology/CompositeSurfaceCollection.h"

namespace Topology3D
{

void CompositeSurfaceCollection::add(const std::string& compositeId,
                                     const std::vector<std::string>& memberSurfaceIds)
{
    for (const auto& surfaceId : memberSurfaceIds)
    {
        memberToComposite_[surfaceId] = compositeId;
    }
}

const std::string& CompositeSurfaceCollection::getCompositeId(const std::string& surfaceId) const
{
    auto it = memberToComposite_.find(surfaceId);
    return it == memberToComposite_.end() ? surfaceId : it->second;
}

bool CompositeSurfaceCollection::empty() const
{
    return memberToComposite_.empty();
}

std::map<std::string, std::vector<std::size_t>>
CompositeSurfaceCollection::groupByComposite(const std::map<std::string, std::vector<std::size_t>>& listsBySurfaceId) const
{
    std::map<std::string, std::vector<std::size_t>> grouped;
    for (const auto& [surfaceId, list] : listsBySurfaceId)
    {
        auto& target = grouped[getCompositeId(surfaceId)];
        target.insert(target.end(), list.begin(), list.end());
    }
    return grouped;
}

} // namespace Topology3D
