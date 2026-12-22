#pragma once

#include "Geometry/3D/Base/ICorner3D.h"
#include "Geometry/3D/Base/IEdge3D.h"
#include "Geometry/3D/Base/ISurface3D.h"
#include "Geometry/3D/Base/IVolume3D.h"
#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <unordered_map>

namespace Geometry3D
{

/**
 * @brief Manager class that holds all geometry objects
 *
 * This class is geometry-engine agnostic and works with the abstract interfaces
 */
class GeometryCollection3D
{
public:
    explicit GeometryCollection3D(std::unordered_map<std::string, std::unique_ptr<ISurface3D>> surfaces,
                                  std::unordered_map<std::string, std::unique_ptr<IEdge3D>> edges,
                                  std::unordered_map<std::string, std::unique_ptr<ICorner3D>> corners,
                                  const Eigen::AlignedBox3d& boundingBox,
                                  std::unordered_map<std::string, std::unique_ptr<IVolume3D>> volumes = {});

    // Retrieve geometry entities
    ISurface3D* getSurface(const std::string& id) const;
    IEdge3D* getEdge(const std::string& id) const;
    ICorner3D* getCorner(const std::string& id) const;

    /// The axis-aligned box enclosing the whole model, so sizes relative to the
    /// model do not depend on how its boundary was sampled.
    const Eigen::AlignedBox3d& getBoundingBox() const;

private:
    std::unordered_map<std::string, std::unique_ptr<ISurface3D>> surfaces_;
    std::unordered_map<std::string, std::unique_ptr<IEdge3D>> edges_;
    std::unordered_map<std::string, std::unique_ptr<ICorner3D>> corners_;
    std::unordered_map<std::string, std::unique_ptr<IVolume3D>> volumes_;
    Eigen::AlignedBox3d boundingBox_;
};

} // namespace Geometry3D