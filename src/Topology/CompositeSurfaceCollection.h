#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace Topology3D
{

/**
 * @brief Groups of CAD surfaces that the mesh treats as one surface.
 *
 * A composite surface is a caller-named group of member surfaces. Comparisons
 * of surface labels go through getCompositeId(), so two members compare equal;
 * anything that needs real geometry (restriction, projection) keeps using the
 * member surface ids.
 *
 * Validation of the groups is CompositeTopologyBuilder's job, not this class's.
 */
class CompositeSurfaceCollection
{
public:
    CompositeSurfaceCollection() = default;

    void add(const std::string& compositeId, const std::vector<std::string>& memberSurfaceIds);

    // Returns the id of the composite the surface belongs to, or the surface's
    // own id when it belongs to none.
    const std::string& getCompositeId(const std::string& surfaceId) const;

    bool empty() const;

    // Returns each composite's member surface ids, sorted, keyed by composite id.
    std::map<std::string, std::vector<std::string>> getMembersByComposite() const;

    // Merges lists keyed by member surface id into one list per composite id.
    // Keys of surfaces in no composite are kept as they are.
    std::map<std::string, std::vector<std::size_t>>
    groupByComposite(const std::map<std::string, std::vector<std::size_t>>& listsBySurfaceId) const;

private:
    std::unordered_map<std::string, std::string> memberToComposite_;
};

} // namespace Topology3D
