---
description: C++ coding standards for OpenLoom — applies to all C++ source and header files
paths:
  - "**/*.cpp"
  - "**/*.cc"
  - "**/*.h"
  - "**/*.hpp"
---

# C++ Coding Standards for OpenLoom

**IMPORTANT: Follow these standards for ALL code edits and code reviews.**

## File Organization
- Headers: `.h` extension, sources: `.cpp` extension
- One class per file, use `#pragma once` for header guards
- Only declarations in headers, implementations in `.cpp` files
- No `using namespace` directives in headers (allowed in `.cpp` files)
- File-local `struct` types used purely as data containers are allowed in a `.cpp` file alongside the class

## Separation of Concerns
- **One class, one job**: each class is responsible for exactly one thing, and its name says what that is
- Logic that is a job of its own (a geometric test, a search structure, a report) belongs in its own class or free function, not inside the class that happens to need it
- **Practical exceptions**, which do not need a separate class:
  - a lambda used once inside the function that defines it, such as a sort comparator or a predicate
  - a short private method that needs most of the class's members, where passing them out would only add parameters
  - a file-local `static` free function in the `.cpp` (see Functions & Methods below)
  - data classes (plain structs or simple value types) scoped to one file, with no behaviour of their own
- If a split still seems wrong for a case these do not cover, raise it with the user rather than bundling everything into one class

## Economy
Write the least code that does the job well. More code is acceptable only when the job needs it.
- **Nothing for later**: no option, parameter, overload, template or interface without a caller today. Add it when the second user arrives
- **No checks for impossible states**: validate at the boundary (input from a file, a caller-supplied argument) and trust internal invariants. A state that would be a bug gets an `OPENLOOM_THROW_*` where it is cheap to detect, not a silent fallback
- **No forwarding layers**: a class or function that only passes a call through to another adds a name without adding meaning. Call the target directly
- **Reuse before writing**: before adding a helper, look for one in `Common/`, the `General/` folders, Eigen or the standard library. Never keep two functions that do the same thing
- **Delete what the change made obsolete**: a change that replaces code removes the old code, its tests and its includes in the same step
- **Plain over clever**: choose the version a reader understands first time over the shorter or more general one

## Naming Conventions
- **Classes**: `CamelCase` (e.g., `ConstrainedDelaunay2D`, `MeshData3D`)
- **Interfaces**: Start with capital `I` (e.g., `ICorner3D`, `IEdge3D`)
- **Variables**: `camelCase` (e.g., `nodeCount`, `triangleIndex`); where no more descriptive name exists, name the variable after its type in `camelCase` (e.g., a `GeometryCollection3D` instance → `geometryCollection3D`)
- **Member variables**: `camelCase_` with trailing underscore (e.g., `nodes_`, `connectivity_`); same naming-after-type rule applies (e.g., `geometryCollection3D_`)
- **Constants**: `ALL_CAPS` (e.g., `MAX_ITERATIONS`)
- **Getters**: `get...()` (e.g., `getNodes()`)
- **Setters**: `set...()` (e.g., `setTolerance()`)
- **No abbreviations**: always use full words in all identifiers, file names, and comments — e.g., `discretization` not `disc`, `triangulation` not `tri`, `parameterization` not `param`, `configuration` not `config`
  - A numbered series of like things uses the full type name and an index (`node0`, `node1`, `node2`), not ordinals (`firstNode`, `secondNode`), which read worse in a formula

## Functions & Methods
- Prefer `const` correctness (const methods, const references)
- Pass non-primitives by `const&` (e.g., `const Point3D&`)
- One declaration per line (no `int a, b, c;`)
- Use `auto` when it improves clarity
- **No `const` on local variables**: `auto count = ...`, not `const auto count = ...` or `const double x`. It adds noise without helping the reader. Parameters and member functions still follow const correctness.
- **Plain `auto` for locals and loop variables**, including pointers: `auto corner = geometry.getCorner(id)`, not `const auto*` or `auto*`. Deduction already keeps pointers and constness.
- **`auto&` only to avoid copying a non-trivial object** (strings, containers, topology entities): `for (auto& edgeId : ids)`, `auto& seams = topology.getSeamCollection()`. Plain `auto` copies; use it for pointers and small values.
- **Optional arguments**: use `std::optional<T>` (passed as `const std::optional<T>&`, default `std::nullopt`), not a nullable `const T*`.
- **Single-statement `if`**: `if (!corner) continue;` on one line. Use Allman braces once the body is more than one line (or the statement wraps).
- **Length**: a function body should fit on one screen. Past ~60 lines it needs either a split or a comment stating why it must stay whole (a single algorithm whose steps cannot be named independently). For calibration, the median function in `src/` is 8 lines and 90% are under 50, so 60 is already generous.
- **How to split**: extract the step into a file-local `static` free function in the `.cpp`, or into a dedicated class if it carries state. Do **not** add a private method to the primary class just to shorten another one — that grows the class's declared job (see Separation of Concerns above).
- **Parameters**: more than 5 suggests a missing parameter struct. If several are passed together through a chain of calls, they are one concept.
- **Nesting**: more than 3 levels inside a loop body is a split signal. Prefer early `continue`/`return` over an `else` arm.
- **One level of abstraction**: a function should not mix orchestration with arithmetic. If it both decides what to do and computes how, the computation is the part to extract.
- **File-local helpers go at the end of the `.cpp`**, in an anonymous namespace after the class's functions. Forward-declare them in an anonymous namespace at the top when earlier code uses them.
- **Applies going forward**: ~46 existing functions exceed the length rule. They are a backlog, not a blocker — do not rewrite them as a batch. Apply the rule to new code and to a function you are already modifying for another reason, and split it as its own step under the Refactoring rules in `CLAUDE.md`.

## Classes & Access Control
- No public data members (use getters/setters)
  - Exception: `struct` types used as data containers may have public members
- Ownership via `std::unique_ptr` for heap-allocated objects
- Only use `static_cast` and `dynamic_cast` (no C-style casts)
- Prefer composition over inheritance
- If a class only has a simple method to execute code and the only a getter, or a getter and a release method, use a static class instead is possible.

## Constructors & Initialization
- Use `explicit` on single-argument constructors
- Member initializer lists: one member per line
- Default constructors: use `= default` when appropriate
- Destructors: use `= default` for simple classes, `virtual ~Class() = default` for base classes

## Headers & Includes
- Include paths relative to `src/` (e.g., `#include "Meshing/Data/2D/MeshData2D.h"`)
- Favor forward declarations in headers
- Include concrete headers in `.cpp` files only
- **Include order**: Own header first (for .cpp), then all others alphabetically

## Comments
- Keep comments minimal - code should be self-documenting
- Use comments only for non-obvious logic or algorithmic decisions
- Prefer a clear name or a small well-named function over a comment that explains what the code does
- Do not narrate steps (`// Step 1: ...`) or restate ticket history; keep a ticket reference only where it marks a non-obvious guard (e.g. `OPE-207`)

## Error Handling
- Use custom exceptions from `Common/Exceptions/`:
  - `OPENLOOM_THROW_ENTITY_NOT_FOUND("Type", id)` for entity lookups
  - `OPENLOOM_REQUIRE_NOT_NULL(ptr, "name")` for null checks
  - `OPENLOOM_THROW_CODE(ExceptionType, ErrorCode::CODE, "msg")` for failures
- Use `std::optional<T>` for operations that may produce no result
- Use `bool` for simple success/failure
- Never use generic `std::runtime_error`

## Data Access Patterns
- Access mesh data through contexts (`MeshingContext2D/3D`)
- Never cache raw pointers to mesh data
- Use `MeshMutator2D/3D` for mutations
- Rebuild connectivity after bulk operations
