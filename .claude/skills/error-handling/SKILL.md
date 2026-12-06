---
name: error-handling
description: Which error mechanism to use in OpenLoom - OPENLOOM_THROW_* macros for programming errors, std::optional for legitimate absence, bool for simple success, VerificationResult for validation lists - plus the exception hierarchy and its code ranges, and the anti-patterns to avoid. Load before adding a throw, a failure path, or a lookup that can miss.
---

# Error Handling in OpenLoom

## Exception Hierarchy
```
Exception (base)
├── GeometryException (codes 1000-1007)
│   ├── EntityNotFoundException
│   └── NullGeometryException
├── MeshException (codes 2000-2008)
│   ├── MeshVerificationException
│   ├── MaxIterationsException
│   └── MeshEntityNotFoundException
└── TopologyException (codes 4000-4002)
```

## When to Use What

### Exceptions (Programming Errors)
Entity lookups that should succeed:
```cpp
OPENLOOM_THROW_ENTITY_NOT_FOUND("Node", id)
OPENLOOM_REQUIRE_NOT_NULL(ptr, "meshData")
OPENLOOM_THROW_CODE(MeshException, ErrorCode::INVALID_MESH, "msg")
```

### std::optional (Valid Absence)
Operations that may legitimately produce no result:
```cpp
std::optional<Point3D> result = computeCircumcenter(element);
if (result) { /* use *result */ }
```

### bool (Simple Success/Failure)
Simple yes/no or success/failure:
```cpp
bool success = tryEnforceConstraint(...);
bool valid = contains(...);
```

### Structured Results
Validation needing error lists:
```cpp
MeshVerifier2D::VerificationResult result = MeshVerifier2D::verify(meshData);
if (!result.isValid) {
    for (const auto& error : result.errors) { ... }   // also result.warnings
}
```

## Anti-Patterns (Avoid)
- Generic `std::runtime_error`
- Exceptions for valid absences (use `std::optional`)
- Assertions for validation
- `bool` for programming errors
