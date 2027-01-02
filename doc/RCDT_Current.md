> **Current (since 2026-09-28, OPE-186).** This is the live pipeline both `meshSurface()` and `meshVolume()` use. The algorithm it replaced is `doc/History/RCDT_Historical.md`; the full technique-by-technique inventory, with measured numbers, is `doc/RCDT_Techniques.md`.

Here is the algorithm as currently implemented in OpenLoom, built to follow CGAL Mesh_3's design.

---

## What problem RCDT solves

The old approach (UV-space mesher) triangulated each CAD face independently in its parametric (u,v) space, then stitched faces together via `TwinManager2D`. This broke on curved/periodic surfaces (cylinders, tori) because OCC's seam parameterisation creates coordinate discontinuities.

RCDT sidesteps this entirely. **It never works in UV space.** It builds a single 3D Delaunay tetrahedralization over all boundary vertices, and surface triangles *emerge* from it implicitly — no explicit constraint recovery, no stitching, no UV pathologies. This is unchanged from the historical path; what changed is everything about how the tetrahedralization is built and refined.

---

## Relationship to CGAL Mesh_3

CGAL Mesh_3 protects 0D/1D features (corners and curves) with weighted balls (Boissonnat-Oudot), seeds a weighted ("regular") Delaunay tetrahedralization with them, then refines 2D facets and 3D cells until each satisfies a set of shape/size criteria — `Refine_facets_3` and `Refine_cells_3`.

**OpenLoom does not use the CGAL library.** It reimplements this design from scratch — `ProtectingBallPlacer` ports `Protect_edges_sizing_field`; `SurfaceDelaunayRefiner`/`TetrahedronDelaunayRefiner` port `Refine_facets_3`/`Refine_cells_3` — built as one unit rather than ported piece by piece. Five partial ports (weighted duals alone, refining straddling faces alone, worst-first order alone, weighted insertion points alone, JIGSAW-style repair) were each measured worse than the unified design, because protection, the quality-criteria exemption, the refusal policy, restriction, and the refinement order all assume each other are in place. See the Linear document "Why CGAL succeeded where our RCDT refiner did not (OPE-186)".

This is a different lineage from the Khoury–Shewchuk portals paper the historical path was built from. CGAL's protecting-ball guarantee is older (Boissonnat-Oudot) and rests on different footing — it depends on the balls satisfying three preconditions (below), not a formal portals-based guarantee that every constraining segment appears as an edge. But it is what the retired path's crease defects actually traced to: CGAL's own protection, injected into the new path, measured 0 holes / 0 excess on every model once the rest of the design came with it.

---

## Key definitions

### Protecting ball
A weighted point `(p, w)` placed on every corner and curve sample, `w` the squared ball radius. Insertion into the ambient tetrahedralization is **regular** (weighted Delaunay), not ordinary: a candidate point `q` is **hidden** — refused — by `(p, w)` if `|q − p|² ≤ w`. `ProtectingBallPlacer` sizes every ball so three conditions hold everywhere:
1. no protected point is hidden by another ball;
2. balls that are not neighbours on a curve are disjoint;
3. neighbours along a curve overlap, so the whole curve is covered.

These are the preconditions the restricted-Delaunay guarantees near features actually depend on.

### Restricted face
A triangular face of the weighted tetrahedralization is **restricted to surface S** when its **dual edge in the power diagram** — the segment between the **orthocentres** (weighted circumcentres) of its two tetrahedra — crosses S. The restricted faces of a surface are its triangulation: nothing is explicitly recovered or stitched.

`WeightedDualRestriction::restrict` decides it, in this order. Every step can answer "not restricted", and nothing downstream revisits that answer:

1. **Bounding-tetrahedron veto.** A face with any of the supertet's four nodes among its vertices is never restricted.
2. **Two adjacent tetrahedra.** Both neighbours must exist and be tetrahedra. A face with only one — a convex-hull face — is **not** restricted; there is no ray extension. The supertet is kept through all of refinement precisely so this case does not arise while it would matter (R1.3).
3. **Three orthocentres**: `dualStart` and `dualEnd` from the two tetrahedra, and `faceCenter` from the face itself, by the same weighted construction within its own plane. A tetrahedron flat to rounding still has one — `ElementGeometry3D` takes the minimum-norm solution, the power-equidistant point in its plane — but a collinear triple has none, and the face is not restricted.
4. **Every crossing is a candidate.** Every surface's `SurfaceTessellation` is asked for all its crossings of the segment `[dualStart, dualEnd]`. The question is put to the tessellation, not to the analytic surface: exact as a predicate at any degeneracy. It is a grid with cells of twice the minimum edge length that keeps every cell a trim curve passes through, so it resolves a face narrower than a grid cell too; where the trim curves are not known, the surface's own trim-following triangulation is added instead (OPE-257, OPE-211).
5. **Nearest crossing inside its own trimmed patch wins.** Candidates are sorted by distance from `faceCenter`; each is refined onto the exact CAD surface **along the dual segment** (Newton's method in (t, u, v), seeded with the tessellation crossing's parameters), then tested against that surface's trim at the parameters Newton's method ended on. They are not found again by projecting the point, which is slow on spline surfaces and can move a point just outside the face onto its edge (OPE-312); only the tessellation's crossing, kept when Newton finds none, is projected. The first one landing inside its patch is the answer, and the face belongs to that surface. A nearer crossing lying outside its patch is passed over for a farther one, on the same surface or another (OPE-302); if every candidate falls outside, the face is not restricted.

The accepted crossing is the centre of the face's **surface Delaunay ball**, which is also the refinement point if the facet turns out to be bad.

**What the test does not look at.** There is no gate on which surfaces the vertices lie on, no inside/outside test, and no bound on the face's size or shape. So a face can be restricted to a surface none of its vertices lies on, and a face lying flush on a surface can come back unrestricted. Where the answer is locally wrong, the refiner is expected to refine it away, as CGAL does.

**The verdict belongs to the face *and its two neighbours*.** Replacing either adjacent tetrahedron moves the dual edge and can flip the answer although the triangle itself never changed. That is why Phase 2 re-tests surviving cavity-boundary faces and not only the faces an insertion created or destroyed.

**Near a weighted vertex it is a knife-edge test.** A protecting ball pushes the orthocentre of every tetrahedron touching it *away* from that vertex, and the dual edge moves with it. Measured on `PartDesignExample-Body.step` (OPENL-14): a facet lying flush on an R35 cylinder had its dual edge leave the cylinder by 0.108 of a unit, putting the crossing at t = −0.0013 — just past the end of the segment — so the facet was, correctly by this rule, not restricted; meanwhile three facets of the same tetrahedron, reaching 10 units inward to a protected curve point, were. The mesh keeps those three instead, as a visible dent. No step of the test misbehaved: the ball had been sized from a curve spacing of about 10 where the local element size was about 4.

### Curve segment
A `CurveSegment [a, b]` is a straight mesh edge whose endpoints are consecutive protected points along a topology edge, recorded once by `CurveSegmentBuilder` right after seeding. Unlike the historical path, **a curve segment is never split**: protection is fixed after seeding, and any point that would fall inside a ball is refused rather than redirected into the curve.

---

## Phase 1 — Initial triangulation (`RCDTMesher::prepareBoundary`, `RCDTMesher::buildInitialTriangulation`)

**Goal:** a weighted Delaunay tetrahedralization with every corner and curve point protected, and none of its faces classified yet.

**R1.0 — Close slits** (`CoincidentSurfaceFinder`, `SlitTopologyBuilder`) — *new relative to the historical path*
- Find the CAD surfaces that lie on each other, by sampling each one inside its trim and projecting the samples onto the surfaces near them. A mesh point there is on both surfaces, so refinement would never end (OPE-301).
- A slit is a pair of identical surfaces facing opposite ways, whose boundary edges match one to one, with at least one shared edge that bounds nothing else (the closed end). Its two surfaces are dropped from the topology and the coincident edges and corners joined. Everything from here on meshes that topology; only the closed-shell check of `meshVolume()` reads the original. The pairs are listed in `BoundaryDefectReport3D::removedSlits`.
- Any other coincident surfaces are refused, and so are slits when `SurfaceMesh3DQualitySettings::removeSlits` is off or when they are all the model has.

**R1.1 — Discretize boundary** (`BoundaryDiscretizer3D`)
- Walk every corner and edge in the CAD topology. Every point lies on a corner or a curve: no point is placed inside a face. Until OPE-281 each face also got one interior seed at its UV centre, which on clip-4 landed exactly where two protecting balls touch and left a hole.
- Sample parametrically, by a tangent-angle bound (scale-free: bounds how far a segment may *turn*, not how long it may be).
- A closed curve given a single segment is refused: that segment runs from its corner back to itself, and nothing of the curve reaches the mesh.
- Surface interiors are populated entirely by Phase 2.

**R1.2 — Place protecting balls** (`ProtectingBallPlacer`) — *new relative to the historical path*
- First, `NarrowSurfaceFinder` lists every surface (composites as one) on which two different boundary curves come closer than the minimum feature width, away from the corners they share. Balls at the minimum size cannot resolve such a surface. The list is logged as warnings; nothing is refused for it.
- Then, unless `SurfaceMesh3DQualitySettings::compositeNarrowSurfaces` is off, `NarrowSurfaceGrouper` merges each narrow surface with every neighbour it continues within 10° of flat, and with at most one caller composite, as a composite surface. Flatness is `EdgeWedgeAngle`'s smallest angle over 5 samples on each shared curve. A narrow surface with no flat neighbour that is at most 1/20 of the minimum feature width wide joins one neighbour, the one it meets at the largest angle, provided that neighbour is not itself such a surface, that angle is at least 80°, the curves they share are at least 10 of its widths long, the surface is at most that 1/20 wide everywhere along them, and the group the join makes drops no other edge longer than that 1/20. These joins come after all those between flat neighbours (OPE-304). The curves between them are then internal, so they get no balls and nothing narrower than the minimum size is left to protect there. If anything merged, `RCDTMesher` rebuilds the topology with `CompositeTopologyBuilder` and discretizes the boundary again on it (R1.1); the minimum sizes stay those of the first discretization. Everything from here on meshes the merged topology. The merges are listed in `BoundaryDefectReport3D::automaticComposites`; the narrow surfaces left unmerged, such as a wider one meeting its neighbours at a fold, stay in `BoundaryDefectReport3D::narrowSurfaces`.
- Size every corner and curve ball from the discretization's existing point spacing (the size function), capped at half the distance from its centre to the nearest surface sharing no corner with it (`NonIncidentSurfaceDistance`), so a ball never reaches a surface its curve has nothing to do with.
- With `SurfaceMesh3DQualitySettings::maximumElementSize` set, no ball is wider than half of it. Neighbours overlap, so no curve segment is longer than the size (OPE-289). The enlarged ball of a G1-tangent corner is exempt; the segments that end up too long are counted in the log. A size below twice the minimum ball is refused.
- Repair overlaps iteratively (`refine_balls`): shrink any pair of non-neighbour balls that intersect, and any pair of neighbours whose chord midpoint lies further than `chordDeviationTolerance` from the curve at their mid-arc (CGAL's `approx_is_too_large`, OPE-255; chords from a G1-tangent corner are not checked), to at most their distance / 2.1; shrink a ball that covers its neighbour on the curve to their distance, but not below the minimum size; repopulate gaps between neighbours; repeat to a fixed point, at most 29 rounds.
- Minimum size (CGAL's `minimal_size`): `SurfaceMesh3DQualitySettings::minimumFeatureWidth` / 2.1 when set, otherwise 1e-3 of the model's bounding-box diagonal (`GeometryCollection3D::getBoundingBox()`, and the width is 2.1 times that). `RCDTMesher` resolves it and passes it in. No ball is placed smaller. A ball that repair would shrink below it gets exactly that size, is not shrunk by a non-neighbour or the chord check again, and may keep overlapping. So no ball's radius is below the minimum size, also after repair, and no ball at that size can hide another (OPE-300). Without a minimum, two curves touching away from a corner shrink each other's balls without bound (OPE-249).
- Produces a weight (squared radius) per protected point, meeting the three conditions in "Protecting ball" above.

**R1.3 — Build weighted Delaunay tetrahedralization** (`Delaunay3D`, Bowyer-Watson, regular)
- Same incremental Bowyer-Watson as the historical path — conflict region, cavity boundary, remove and reconnect — but the in-sphere test is now the weighted (regular) predicate, and a point hidden by an existing ball is refused rather than inserted.
- The conflict region is searched for locally (`MeshQueries3D::findConflictingTetrahedra`): walk from a tetrahedron at the node inserted last to one containing the point, then grow across shared faces through the tetrahedra that conflict. The full scan of the mesh remains only as the fallback for a walk that fails.
- The bounding supertet is kept, not removed, through all of refinement: every convex-hull face keeps a neighbour to fall back on, and every restricted face keeps tetrahedra on both sides so its dual edge is always defined. Removed at the very end by `AmbientTetrahedronRemover`.

**R1.4 — Build curve segment manager** (`CurveSegmentBuilder`)
- For each topology edge, read the ordered node sequence from the discretization and register one `CurveSegment` per consecutive pair.
- Unlike the historical path's R1.4, this is the **last** thing seeding does, and nothing after this point ever changes it.

Unlike the historical path, **no restricted faces are classified in Phase 1.** Classification is the first thing Phase 2 does.

---

## Phase 2 — Refine (`SurfaceDelaunayRefiner::refine`, driven by `TetrahedronDelaunayRefiner` for a volume)

Classify every face once, then refine until no classification is wrong and no facet or tetrahedron fails CGAL's criteria.

**R2.0 — Classify** (`SurfaceDelaunayRefiner::classifyAllFaces`)
- Walk every tetrahedron in the seed triangulation and put each *distinct* face once through the weighted dual-edge test ("Restricted face", above).
- Thereafter classification is incremental, never repeated wholesale: each insertion re-tests the faces whose dual edge it could have moved (see the table at the end).
- A restricted face is recorded with the surface it was restricted to and its surface Delaunay ball centre, then measured against the facet criteria; an unrestricted face is simply absent, and is not measured against anything.

---

### Priority 1 — Refine bad restricted facets
`SurfaceDelaunayRefiner`, `SurfaceFacetCriteria`

**When:** a restricted facet fails one of CGAL's four criteria, checked in this order:

0. **shape** — sin² of its smallest angle below sin²(minimum angle);
1. **size** — only with `maximumElementSize` set: the weighted radius of its surface Delaunay ball above half of it;
2. **distance** — its orthocentre further than the chord-deviation tolerance from its surface Delaunay ball centre;
3. **same patch** — its two surface-interior vertices lie on different CAD surfaces. This is a facet straddling a crease — the historical path refused to restrict these; this path refines them instead. Surfaces are compared by composite id (`CompositeSurfaceCollection`, OPE-259): a facet across two members of one composite is not refined, since the composite has no protected curve there for refinement to converge on.

Restriction gates all three: `reclassify` returns the moment the dual-edge test says no, so a face that is not restricted is never measured against any criterion, and no criterion — present or added later — can bring it back. Conversely the exemption in step 4 below waives 0 and 2 independently of each other, and never waives 1 or 3. CGAL bounds the unweighted radius and waives the size criterion beside balls; the weighted radius already leaves out what lies inside them.

**Steps:**
1. Bad facets are ranked worst first, by the first failing criterion, then by how badly.
2. The refinement point is the facet's **surface Delaunay ball centre** — the dual-edge crossing point, solved onto the exact CAD surface along the dual segment (not projected, which would move it sideways into a protecting ball).
3. Insert it via weighted Bowyer-Watson, **unless refused**: the point is hidden by an existing ball, coincides with an existing vertex, or no tetrahedron beside the facet actually conflicts with it (so inserting it would not remove the bad facet). A refused facet is left exactly as it was — there is no fallback split, unlike the historical path's curve-split demotion.
4. A facet with a weighted vertex is **exempt** from the shape criterion when it is small relative to the ball(s) it touches, and from the distance criterion when smaller still (`ProtectionExemption`) — refining it would only place a point inside the ball, where it would be refused anyway.

**Termination:** an empty bad-facet queue, or `maxRefinementIterations` (CGAL's `maximal_number_of_vertices`), which is an error if it leaves elements larger than `maximumElementSize`. This follows the standard Delaunay-refinement argument — insertions cannot accumulate arbitrarily close together away from protected features — rather than an explicit size-reduction rule like the historical path's segment splits. A persistently bad facet (one of the 51 CGAL itself leaves under 30° at a crease, on the saddle) simply stays bad in the final mesh; nothing retries it once refused.

---

### Priority 2 — Refine bad tetrahedra *(volume meshing only)*
`TetrahedronDelaunayRefiner`

**When:** no bad facet remains, and an interior tetrahedron's weighted circumradius / shortest edge exceeds the quality bound (default 2.5; Shewchuk's bound only guarantees termination above 2.0), or its weighted circumradius exceeds half of `maximumElementSize`, when set. Tetrahedra failing the ratio go first, then the merely large ones, largest first.

**Steps:**
1. Compute its orthocentre.
2. **Cascade to Priority 1:** if the candidate's conflict region contains a restricted facet whose surface Delaunay ball contains the candidate — CGAL's facet **encroachment** — refine that facet instead and return. Every restricted facet an insertion would otherwise destroy is encroached this way, so the surface can never be broken from below.
3. Otherwise insert the orthocentre via weighted Bowyer-Watson.
4. "Inside" is read from the ambient flood fill (Phase 3), recomputed once per round — not from a per-point domain query, which is where the historical path's retired phase test failed.

This is the same *shape* of cascade as the historical path's Priority 3 (curve → facet → insert), one level shallower: there is no curve-split rung, because curves are frozen.

---

### Loop terminates when
No bad facet and no bad tetrahedron remain, or the iteration cap is hit.

---

### Sliver exudation *(volume meshing only)*
`SliverExuder` — CGAL's `exude_mesh_3` (`Slivers_exuder`), OPE-12.

A radius-edge bound cannot remove slivers: a sliver has well-shaped faces and a near-ideal radius-edge ratio, so refinement leaves it alone. After refinement, every tetrahedron inside the domain whose smallest dihedral angle is below `sliverDihedralAngleDegrees` (default 15°) is a sliver, visited worst first.

**Steps:** for each vertex of a sliver, try raising its weight in 16 steps up to 0.15 × the squared distance to its nearest neighbour (CGAL's `sq_delta`). Raising a weight only grows the vertex's star, so it is a weighted re-insertion: remove the conflict region (`WeightIncreaseRegion`), fan the vertex onto its boundary (`MeshOperations3D::raiseVertexWeight`). Keep the weight that makes the worst tetrahedron around the vertex best, if that beats what it replaces. A higher weight only adds tetrahedra to the region, so one region is grown over the 16 steps, and a step that adds none reuses the result of the step before (OPE-292).

**Remembered failures:** an attempt that finds no usable weight is remembered with every tetrahedron it looked at: the region at the highest weight and the tetrahedra around it. While all of them exist, the attempt would fail again, so it is skipped. That does not change the result: the attempt depends on nothing else that can change, and element ids are never reused. An attempt whose weights were all undone for changing the restriction is repeated, because undoing renumbers tetrahedra and the numbers decide the order of equally bad slivers.

**Refusals:** corner and curve vertices are never pumped (the vertices weighted when exudation starts carry the protecting balls); a vertex already pumped may be pumped again, as in CGAL (OPE-221); a weight that would hide another vertex is refused; and a change is undone unless every face it touches keeps its restriction, to the same surface. Positions never move, so the restricted surface is exactly what refinement produced.

**Not done:** CGAL's `perturb_mesh_3` in the triangulation. Its moves change connectivity, which needs vertex removal from the regular triangulation, which the mesher does not have. A fixed-connectivity substitute runs after smoothing (Phase 3, step 5).

---

## Phase 3 — Extract and finish

1. **Boundary audit** (`RestrictedFaceAudit`, `BoundaryDefectReporter`, both paths) — *new relative to the historical path*. Reads a per-edge coverage invariant off the CAD topology (one incident face per bounded surface on a curve edge; exactly two, same-surface, on any other edge). Every edge that breaks it is handed to the caller as a `BoundaryDefectReport3D` (`getBoundaryDefects()`), and a non-empty report logs a warning. `meshVolume()` additionally throws if any edge is short a face, rather than letting the next step silently flood-fill through the hole; excess and surface-mismatched faces still separate inside from outside, so they are reported, not refused. A defect with a node on a protecting ball the surface cap held at the minimum size is flagged `belowMinimumFeatureWidth`: it comes from a feature narrower than the mesh resolves (OPE-278). The flag does not exempt a missing face from the refusal. `findFoldedEdges` also reports two faces folded flat onto each other on one edge, whatever the count, and `meshSurface()` throws on one (OPE-215). A surface without a single face shows up in these checks only through a meshed neighbour, so `findUnmeshedSurfaces` compares the topology's surfaces (composites as one) with the restricted faces and lists the missing ones in `BoundaryDefectReport3D::unmeshedSurfaceIds`, with a warning. If all surfaces are missing, both entry points throw; if only some are, that alone refuses nothing, so a volume mesh that lost a whole body or cavity is still returned as long as it has tetrahedra. `meshVolume()` throws if none is left after step 2, as when a solid lost all its surfaces beside a loose face that was meshed (OPE-284). `isClean()` is true when there are neither defects nor unmeshed surfaces.
2. **Ambient removal** (`AmbientTetrahedronClassifier`, `AmbientTetrahedronRemover`) — one flood fill from the bounding supertet, crossing only non-restricted faces, reaching the true exterior and any interior voids at once. Strips everything reached, plus the supertet's own four nodes.
3. **Extraction** (`RCDTMeshExtractor`) — collect the restricted faces (surface) or the surviving tetrahedra (volume) into `SurfaceMesh3D` / `VolumeMesh3D`. Adjacent CAD surfaces share boundary nodes automatically, same as the historical path, because they are faces of the one shared tetrahedralization.
4. **Smoothing** (`SurfaceMeshSmoother`, `TetrahedronQualityGuard`) — *new relative to the historical path*. Laplacian smoothing with re-projection onto the owning CAD surface; corner/curve vertices never move. For a volume, every proposed move is checked against inverting any incident tetrahedron, or pushing one below the sliver bound and making it worse — judged with all four of its nodes at their proposed positions at once — before being kept. A move is also undone if it would leave a surface triangle with a smaller angle than it had and than the worst triangle had, so a sweep never lowers the worst triangle angle (OPE-222). Without the sliver half, smoothing undid exudation (`BoxWithHole`: 1.9° → 0.015°).
5. **Sliver perturbation** (`SliverPerturber`, volume only, OPE-221) — *new relative to the historical path*. Moves sliver vertices along the gradient of their worst tetrahedron's smallest dihedral angle, with connectivity fixed: interior vertices freely, surface vertices along their CAD surface, curve/corner/composite-seam vertices never. A move is kept only if no tetrahedron inverts, the smallest angle around the vertex rises, and no surface triangle falls below the smaller of its own angle and `minAngleDegrees`. Deterministic. Final meshes: `BoxWithHole` worst 8.37°, 21 tetrahedra below 15° (49 before); `ThinCapBoxVolume` worst 13.06°, 8 below 15°, every one with 3 or 4 curve or corner vertices.
6. **Sliver swapping** (`SliverSwapper`, volume only, OPE-287) — *new relative to the historical path*. Runs on the extracted `VolumeMesh3D` and changes connectivity only, for the slivers perturbation cannot reach because their vertices are fixed. Worst sliver first, it tries every removal of an interior edge of the sliver (each triangulation of the ring of up to 7 tetrahedra around it) and every 2-3 flip of an interior face, and applies the one whose new tetrahedra have the largest smallest angle, if every new tetrahedron is exactly positive and that angle beats the replaced ones'. No edge or face of a boundary triangle is swapped, so nodes and boundary are unchanged. Deterministic. Final meshes: `BoxWithHole` worst 8.37°, 4 tetrahedra below 15° (21 before); `ThinCapBoxVolume` worst 16.05°, none below 15° (8 before).
7. **Node compaction** (`UnreferencedNodeRemover`) — extraction and smoothing index the output nodes by mesh node ID, so the output still has a slot for every ID ever used: the removed supertet nodes (zero-filled), and any vertex no restricted face uses. The last step drops every node no triangle, tetrahedron or edge chain references, and renumbers the rest densely in their original order.

---

## Data structures that must stay consistent after every insertion

| Structure | What changes |
|-----------|-------------|
| `MeshData3D` | New node added; new tets added; old tets removed — same as the historical path |
| `SurfaceDelaunayRefiner`'s facet set and bad-facet queue | Re-tested by the weighted dual-edge test, for exactly the faces whose dual edge the insertion could have moved: every face of every tetrahedron in the conflict region, plus every face of every tetrahedron incident to the new node. Faces the insertion destroyed are forgotten; faces that survived with a replaced neighbour are re-tested even though the triangle is unchanged. Nothing else is re-touched |
| `CurveSegmentManager` | **Never changes after Phase 1.** This is the sharpest structural difference from the historical path, where it was rewritten on every curve split |

---

## Compared to the historical path

| | Historical (`doc/History/RCDT_Historical.md`) | Current |
|---|---|---|
| Protection | None as a precondition; curves refined by splitting on encroachment | Weighted balls placed to satisfy three explicit preconditions before any refinement starts |
| Restriction test | Unweighted circumcenter crossing, gated on vertex-surface membership, plus accept-only shortcut routes | Weighted dual-edge (orthocentre) crossing alone, no gate, no shortcuts |
| Curve segments | Split on encroachment, growing throughout refinement | Fixed once at seeding; never split again |
| A facet straddling a crease | Refused (the vertex-surface gate declines it) | Refined (the "same patch" criterion) |
| When refinement can't fix a bad element | Refused, with a size floor and proximity guard, then marked permanently unrefinable | Refused (hidden / coincident / non-conflicting only); left bad, no separate "unrefinable" bookkeeping |
| Closed-boundary check before the volume flood fill | None | `RestrictedFaceAudit` throws on any gap first; both paths report every defect through `getBoundaryDefects()` |
| Post-refinement repair | `RestrictedFaceAudit`'s removal passes (same-curve chord faces, over-acceptance flaps) | None — "the restricted facets are the surface" |

---

## See also

- `doc/RCDT_Techniques.md` — full technique-by-technique inventory, with measured numbers
- `doc/History/RCDT_Historical.md` — the algorithm this one replaced (OPE-186)
- `doc/Meshing_Core_Overview.md` — module layout and ownership
- `doc/Terminology.md` — CAD and mesh glossary
