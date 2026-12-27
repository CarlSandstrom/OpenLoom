#pragma once

#include <TopoDS_Shape.hxx>
#include <string>

namespace Readers
{

/**
 * @brief Reads a STEP file into one shape.
 *
 * Throws a GeometryException naming the file when it cannot be read, when an
 * entity in it makes OpenCASCADE fail, or when it contains no shape.
 */
TopoDS_Shape readStepShape(const std::string& filePath);

} // namespace Readers
