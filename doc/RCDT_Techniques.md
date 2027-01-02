# Meshing Techniques Inventory

**Last updated:** 2026-09-28

Every technique the mesh generator relies on, grouped by the job it does, with
the class that implements it and the reason it is there. Written as a reading
aid: the *why* of each piece, not its API. Paths are relative to `src/Meshing/`.

The 3D mesher follows CGAL Mesh_3's design as a whole (OPE-186): protecting
balls that satisfy CGAL's conditions, restriction by the weighted dual edge
alone, and refinement that keeps inserting points until the restricted surface
is right, with no post-hoc repair. It replaced a path that decided restriction
with extra acceptance rules and repaired its output afterwards; why that path
fell short of CGAL is written up in the Linear document "Why CGAL succeeded
where our RCDT refiner did not (OPE-186)", and section 9 lists what was retired.

---

## 1. Numerical foundation

### Exact geometric predicates
`Core/3D/General/RobustPredicates3D`, `Core/3D/General/ExactArithmetic3D`

Shewchuk-style adaptive expansion arithmetic: a plain-double fast path with a
conservative error bound, falling back to exact expansions only when the sign
is not comfortably determined. Two predicates here, and the weighted one below:

- `orientationSign` — sign of the signed volume.
- `segmentCrossesTriangle` — built entirely from orientation signs. It returns
  early when the signs that are certain in plain double already rule a crossing
  out, so an end lying in a planar face costs exact arithmetic only near the
  triangle itself.

Exactness, not merely extra precision, is the requirement. This codebase's
discretization of circles (cylinder caps, sphere and torus seams) produces
points that are *algebraically* exactly cospherical. A first attempt using
double-double (~32 digits) resolved those ties inconsistently — ~23% disagreement
in a targeted fuzz test — because no fixed-width approximation is guaranteed to
compute zero for a quantity that is genuinely zero.

### Weighted (regular) predicate
`Core/3D/General/RegularPredicates3D`

The in-orthosphere / power-distance test: the same determinant with each row's
quadratic term reduced by that point's weight. Equivalent to lifting to the 4D
paraboloid at `(x, y, z, x²+y²+z²−w)`. Reduces term for term to the unweighted
test when every weight is zero. Needed because protecting balls (section 3) make
the curve-network points weighted. Orientation is unaffected by weights, so
callers reuse `RobustPredicates3D::orientationSign` directly. It evaluates the
determinant's sign and never forms an explicit centre or radius, so a near-flat
tetrahedron cannot corrupt it through a nearly-singular linear solve.

### Orthocentres
`Core/3D/General/ElementGeometry3D::computeOrthocenter`

The weighted circumcentre: the point at equal power distance `|x − p|² − w` to
every weighted vertex. In a regular triangulation this, not the ordinary
circumcentre, is an element's vertex of the dual power diagram. For a
tetrahedron flat to rounding — four points of a cyclic quad, such as matching
samples on the two circles bounding a cone — every point on the line normal to
its plane has equal power, and the minimum-norm solution picks the one in the
plane. Returning none instead left the faces around such a tetrahedron without
a dual edge: all 38 of HexNutChamfered's holes (OPE-186).

### Bowyer-Watson incremental insertion
`Core/3D/General/MeshOperations3D`, `Core/3D/General/MeshQueries3D`, `Core/3D/Volume/Delaunay3D`, `Core/3D/General/RegularConflictRegion`

Find the conflict region (elements whose orthosphere contains the point),
extract its boundary (faces appearing in exactly one conflicting element),
remove the conflicting elements, connect the new point to each boundary face.
The region is grown across shared faces from a tetrahedron known to be near the
point, which in a regular triangulation finds the same connected set as a full
scan. The refiners start from the tetrahedra next to the facet or tetrahedron
being refined. The initial triangulation starts from the tetrahedron containing
the point, found by walking there from the node inserted last: from each
tetrahedron, cross a face that has the point beyond it (OPE-293). A point **hidden** by an existing vertex
(`|p − v|² ≤ w_v`, inside its protecting ball) or coincident with one is
refused: it would not be a vertex of the regular triangulation.

### The bounding super-tetrahedron is deliberately kept
`Core/3D/Volume/Delaunay3D`

It stays in the mesh through all of refinement rather than being removed after
the initial build, for two reasons: every convex-hull face keeps a neighbour to
fall back on when a newly inserted vertex turns out coplanar with it, and every
restricted face keeps tetrahedra on *both* sides, so the dual edge the
restriction test needs is always defined. It is removed at the end, by
`AmbientTetrahedronRemover`.

---

## 2. Deciding where points go before meshing

### Closing slits, refusing other coincident surfaces
`Core/3D/General/CoincidentSurfaceFinder`, `Core/3D/General/NearbySurfaceIndex`, `Topology/SlitTopologyBuilder`

Where two CAD surfaces lie on each other, a mesh point is on both, so the
same-patch criterion can never be met and refinement goes on until the
insertion cap (OPE-301). `RCDTMesher` therefore looks for such surfaces before
anything else, by sampling each one and projecting the samples onto the
surfaces near them. The tolerance is 1e-6 of the bounding-box diagonal.

One sample on the other surface makes two surfaces coincident. Two that share a
boundary edge need at least half of the samples of one of them: neighbours that
meet almost smoothly, as on the helical gear, come within the tolerance next to
that edge without lying on each other.

Two identical surfaces facing opposite ways, with matching boundaries and at
least one shared edge that bounds nothing else, are a **slit**: a cut of zero
thickness into one solid.
It is closed in the topology: the two surfaces are dropped, and the coincident
edges and corners on either side are joined. The CAD geometry stays as it is.
The hex bolt has 13 of them. Each is listed in
`BoundaryDefectReport3D::removedSlits`; with
`SurfaceMesh3DQualitySettings::removeSlits` off, a slit is refused instead. So is
a model that is nothing but slits, such as a sheet modelled as two identical
faces: removing them would leave nothing to mesh.

That edge is the slit's closed end, around which one solid continues. It tells a
slit from two equal solids stacked on each other, which match in every other way
and must not be merged; when those share edges, the sides of the solids meet
there too. Those, a slit whose sides are divided so that one piece does not
reach the closed end, and every other pair of
coincident surfaces, are refused, naming the surfaces. An overlap smaller than
the sample spacing, or than half of both surfaces when they share an edge, can
be missed, and then meshes as badly as before.

### Boundary discretization
`Core/3D/General/BoundaryDiscretizer3D`

Samples corners and curves only; refinement populates every surface. The
default criterion is a tangent-angle bound, which is scale-free: it bounds how
far a segment may *turn*, never how long it may be. On the saddle's parabolic
top arc that permits chords of 3.79 next to chords of 0.20 on one curve. This
spacing is the size function the protecting balls follow (section 3).

### Sizing field h(x)  *(opt-in, largely unwired — see OPE-181)*
`Core/3D/General/SizingField3D`, `Core/3D/General/SizingFieldBuilder3D`

    h(x) = min over i of ( h_i + g * |x - x_i| )

over point sources `(x_i, h_i)` with gradient limit `g`. That closed form does
not approximate a gradient-limited field, it *is* one: each term is
g-Lipschitz, a min of g-Lipschitz functions is g-Lipschitz, and among all such
functions bounded by the sources it is the largest. So no background grid, no
fast-marching or relaxation sweep, and no resolution parameter.

Sources combine the two independent reasons elements must be small:

- **Curvature**, inverted through the chord tolerance: a chord of length `h`
  across radius `1/κ` stands off by about `h²κ/8`, so `h = sqrt(8·tol/κ)`.
- **Local feature size**, divided by how many elements should span the gap.

The smaller wins at each sample. Distances are ambient, not geodesic — two
sheets far apart across the surface but close through space limit each other,
which is conservative and, for feature size, exactly right. A *missing* source
is harmless (neighbours still cover it, less tightly); a *wrong, too-small*
source drags down a whole neighbourhood, so unevaluable geometry (a parametric
pole, a cone apex, a degenerate patch) emits nothing rather than a guess.

When supplied, it also bounds discretization segment length: a point is emitted
as soon as *either* the tangent has turned by the angle bound *or* accumulated
arclength reaches `h(x)`.

### Local feature size
`Core/3D/General/LocalFeatureSize3D`

How far each sample is from the nearest *unrelated* part of the boundary.
Curvature says how fast geometry bends; feature size says how close other
geometry is. A flat plate 0.2 units thick has zero curvature everywhere and
still cannot take 1-unit elements — triangles would bridge across it.

"Unrelated" is not a topological adjacency test, which fails on precisely the
case the measure exists for: the two faces of a thin fin *are* adjacent (they
share the tip edge) yet need small elements in the middle. The discriminator is
instead: two samples constrain each other when the route between them along the
geometry is much longer than the straight line, so the straight line is a
genuine shortcut through space. A right-angle junction has route `2r` against
separation `sqrt(2)·r` and is correctly ignored; a fin measured at depth `L` has
route about `2L` against the fin thickness and passes easily.

### Minimum edge length
`Core/3D/RCDT/MinimumEdgeLengthEstimator`

Median nearest-neighbour spacing divided by 10 — median rather than minimum
because a periodic curve's discretization leaves an unrepresentative short
"remainder" segment near its seam vertex. It sets the cell size of the surface
tessellations the restriction test uses (section 4). Deriving it from a
sizing-field-driven discretization is circular (a finer boundary lowers it and
rebuilds the tessellations finer at the same time), so the sizing-field variant
reads a percentile of the field's own sources instead.

---

## 3. Protecting the creases

### Protecting balls / weighted points
`Core/3D/RCDT/ProtectingBallPlacer`

Boissonnat-Oudot curve protection, placed as CGAL Mesh_3's
`Protect_edges_sizing_field` does. Every corner and curve point is inserted as a
**weighted** point, its weight the squared ball radius, making the
triangulation a regular rather than an ordinary Delaunay one. The balls satisfy
CGAL's three conditions, pinned by tests:

1. no protected point is hidden by another ball;
2. balls that are not neighbours on a curve are disjoint;
3. neighbours along a curve overlap, so the whole curve is covered.

These are the preconditions of the restricted-Delaunay guarantees near
features. The old protection broke them on every model measured, and that —
not the restriction test — is what the old path's crease defects came from:
CGAL's own protection injected into the new path meshed the bracket cleanly at
once.

Placement:

- **Corners**: radius from the size function, capped at a third of the
  distance to the nearest other corner.
- **Surface-distance cap** (OPE-204, OPE-205): every ball radius, corners and
  interior balls alike, is at most half the distance from its centre to the
  nearest surface that shares no corner with it
  (`Core/3D/General/NonIncidentSurfaceDistance`). Without it a curve 1 mm
  below a face it has nothing to do with gets balls wider than the gap, the
  facets joining the two faces are exempt from the shape criteria (section 5),
  and refinement keeps them. Surfaces through one of the ball's corners are
  left out: they are at distance zero there, and measuring them would shrink
  balls into every corner of every model. The price is that a sharp wedge at
  a corner is not measured. The distance is searched from the ball centre
  itself -- coarse samples of every edge and surface, refined only where a
  sample could still beat the best found, boundary edges first, and a
  `BoundingBoxTree` over the samples leaves out the edges and surfaces too far
  away to matter -- so it does
  not overstate a gap the way a sample-to-sample feature size did (that
  needed a divisor of 2.75 and cost the Saddle 94 to 203 curve points; it is
  96 now).
- **Curves** (`insert_balls`): between balls of radii `sp ≤ sq` a curve distance
  `d` apart, `n = round(2(d − sq)/(sp + sq))` balls with radii growing linearly
  from `sp` to `sq`, each spaced from the last by its own radius. The size is
  re-read at the midpoint for long runs, as CGAL does, **and wherever
  interpolation would oversize the middle**. CGAL's sizing fields vary slowly;
  ours, read off an angle-based discretization, falls fiftyfold along the dense
  saddle's end parabolas (1.33 → 0.028), and interpolating between the corners
  put balls of radius 0.8 at the apex.
- **Repair** (`refine_balls`): two balls that intersect without being
  neighbours are shrunk to at most their distance / 2.1, gaps between
  neighbours are repopulated, repeated to a fixed point (at most 29 rounds).
  Beyond CGAL, a neighbour hidden inside a larger ball shrinks the larger one
  to their distance, but not below the minimum size — possible next to a large
  corner ball once the size function varies fast. Two neighbours closer than
  the minimum size are both brought down to it over successive rounds, and of
  two equal balls neither hides the other (OPE-300).
- **Maximum size**: with `maximumElementSize` set, no ball is wider than half of
  it, so overlapping neighbours leave no longer segment. The enlarged ball of a
  G1-tangent corner is exempt (OPE-289). Capping the discretization's spacing
  instead would leave segments 1.8 times too long.
- **Approximation** (CGAL's `approx_is_too_large`): two
  neighbours along a curve whose chord midpoint lies further than the
  surface's `chordDeviationTolerance` from the curve at their mid-arc are
  shrunk to at most their distance / 2.1, exactly as an intersecting pair, and
  repopulated. The size function alone cannot bound this: it is angle-based, so
  a pi/8 span of a large arc sags 0.0192 R, and neighbours sit 1.8 radii apart,
  so final segments are ~1.8x the spacing. Facets touching a ball are exempt
  from the facet criteria, so nothing else stops such a curve from fanning
  fine surface triangles into one long segment (OPE-255: Flanged_Housing had
  segments 5.5x the surface beside them). A chord ending at a corner off its
  curve is measured from the curve's end, since no neighbour could bring it
  within half the offset. A chord from a corner where two curves are
  G1-tangent is not checked: it spans at least the corner's radius, and
  shrinking that corner lets the two curves' balls shrink each other to the
  minimum size in the narrow gap between them (104 such balls on a
  line-to-arc cusp at tolerance 0.01).
- **Minimum size** (CGAL's `minimal_size`): the minimum feature width
  (`SurfaceMesh3DQualitySettings::minimumFeatureWidth`) divided by 2.1, or by
  default 1e-3 of the bounding-box diagonal; the same floor the surface cap
  uses. Repair shrinks two balls to their distance / 2.1, so a surface whose
  curves come closer than 2.1 floors cannot be resolved: `NarrowSurfaceFinder`
  measures that width before protection and reports each such surface in
  `BoundaryDefectReport3D::narrowSurfaces`. A narrow surface that continues
  a neighbour within 10 degrees of flat is merged with it into a composite
  surface first (`NarrowSurfaceGrouper`, on by default through
  `compositeNarrowSurfaces`): the curve between them is then internal and
  gets no balls, so there is nothing narrower than the floor left to protect.
  On `Flanged_Housing.step` that cut the surface mismatches from 1,363 to 145
  (OPE-257). A surface at most 1/20 of the minimum feature width wide with no
  flat neighbour is merged with its flattest one instead: the mesh may cut
  across it, which moves the boundary by about its width at most. That width
  must hold along the whole dropped curve: each of its samples must lie within
  1/20 of the minimum feature width of the surface's other curves. A wide face
  with a hole close to its edge is narrow at one spot only, and merging it
  would drop a real edge. Joins add up, so a join is also refused when the
  group it makes would hold any other edge longer than that 1/20: the top and
  the front of a box with a thin saw cut may not both join the same wall of the
  cut, or the box's own edge between them is lost. Nor does such a surface join
  another one: on a box with an edge replaced by 10 steps 0.0015 wide, limit
  0.0018, treads and risers would chain into one composite, and the mesh left
  the CAD edges by 0.0053 with a clean report. The surface joins
  one neighbour only, so the crease between its two sides stays, and only one
  it meets at 80 degrees or more along at least 10 widths. The AN4-7A bolt has
  ledges 0.00012 wide along its thread, at 150 degrees to one side and 90 to
  the other; merging them cut its surface mismatches from 8,769 to 94
  (OPE-304). Any other narrow surface at a fold stays
  reported. A ball whose surface cap is below the floor (a surface sharing
  no corner with it is closer than two floors) is recorded as floored, and a
  boundary defect on an edge with such a node carries
  `BoundaryDefect3D::belowMinimumFeatureWidth`: on clip-4, 120 of 130
  defects, all at the 0.004 Z-fold of face_17 (OPE-278, `ZFoldSurface`).
  Balls stopped at the floor by two close curves are not flagged. No corner or curve ball is
  placed smaller, and a ball that repair would shrink below it gets exactly
  that size and is not shrunk by a non-neighbour or the chord check again.
  Two curves that
  touch away from a corner -- legal within a STEP file's tolerance -- would
  otherwise shrink each other's balls without bound: on `Flanged_Housing.step`
  the ball count tripled each round and repair never settled (OPE-249). Balls
  at the minimum size may overlap non-neighbours; giving them all exactly the
  same size keeps any one from hiding another. That needs every ball's radius
  to be at least the minimum size, also after repair: a smaller one can lie
  hidden inside a ball at the minimum (OPE-300).
- **Corners off their curves**: within a STEP file's tolerance a CAD vertex
  may sit off the end of a curve it bounds (0.174 on `Flanged_Housing.step`).
  Spacing is decided along the curve, so the corner ball takes part with its
  radius less that offset: a neighbour at arc `a` is at most `a + offset` from
  the corner, so the two still overlap (OPE-250).

The protection is fixed after seeding: refinement never splits a curve, and
the points it inserts can never enter a ball (they would be hidden and are
refused, section 1).

### Curve segments
`Data/CurveSegmentManager`, `Core/3D/RCDT/CurveSegmentBuilder`

The chain of protected points along each CAD curve, recorded once at seeding.
The restricted-face audit (section 6) reads it to tell an edge on a curve from
one across a surface.

---

## 4. Restriction: extracting the boundary from the volume

Surface constraints are never explicitly recovered. They *emerge*: the set of
restricted faces for a surface is its triangulation, automatically conforming
and automatically shared with adjacent surfaces, because all of them are faces
of one shared tetrahedralization.

### The weighted dual-edge test
`Core/3D/RCDT/WeightedDualRestriction`

A face is restricted iff its dual edge in the power diagram — the segment
between the orthocentres of its two tetrahedra — crosses a surface, and it
belongs to the surface crossed. Nothing else: no gate on which surfaces its
vertices share, no shortcut routes, no inside/outside test. Where the answer is
locally wrong, refinement is expected to fix it (section 5).

This test is valid on badly shaped tetrahedra. CGAL uses it on tetrahedra with
a median circumradius/shortest edge of about 2 and flat slivers up to 1e17 and
meshes the saddle cleanly: the restricted Delaunay guarantees depend on
sampling relative to local feature size, not on tetrahedron shape.

When the dual edge crosses more than once, the crossing nearest the face's own
orthocentre wins: that point lies on the dual line, so the nearest crossing is
the one belonging to this face. Every crossing of every surface is a candidate:
trying only each surface's nearest would let one just outside its trim hide a
valid one behind it (OPE-302). The crossing is refined onto the exact CAD
surface **along the dual segment**, so it stays on the dual line; projecting it
onto the surface instead moved it sideways into a protecting ball. The refinement
solves segment = S(u, v) by Newton's method in (t, u, v), seeded with the
parameters the tessellation interpolates at its own crossing, within a bracket of
one minimum edge length to each side. It used to bisect on the signed distance, and each
bisection step was a global CAD point projection: on a Bezier surface that was
95% of the run (SaddleSurfaceMesh 15.4 s → 0.9 s, OPE-212). The two agree to the
bisection's own resolution (≤ 2.6e-10 on every model).
It is accepted only within the surface's trimmed patch — the tessellation and
the Newton solve both work on the untrimmed surface, and on the bracket two flange
planes extended past their faces intersect. The check uses the parameters Newton's
method ended on. Projecting the crossing to get them again took most of the
refinement time on spline surfaces, and accepted crossings just outside the face: on a surface
that ends there, the projection stops at the end of its range (OPE-312). Only
the tessellation's own crossing, used when Newton finds none, is projected, as it is
not exactly on the surface. The accepted crossing is the centre
of the facet's **surface Delaunay ball**, the refinement point.

### Surface tessellation as an exact oracle
`Core/3D/General/SurfaceTessellation`

One CAD surface's trimmed patch sampled onto a jittered UV grid and emitted as
triangles. This converts "does this segment cross a curved surface" — inherently
a floating-point near-tangent distance comparison, which misclassifies segments
whose endpoints are only fractions of a unit off the surface — into "does it
cross any triangle in a fixed tessellation", a purely point-based predicate that
is exact at any degeneracy.

Built entirely from the `ISurface3D` interface every backend already implements,
so it works identically for a plane and a NURBS patch and does not tie RCDT to
OpenCASCADE. Built once per surface at cells of twice the minimum edge length and
never rebuilt. The two directions get their own sample counts, from the longest
iso-line in each, with a cap of 160,000 on the product; where it binds, cells
grow but stay square, and a warning says so (OPE-211). Each direction
also gets at least 16 samples per full turn of the surface along it, summed over
the angles between successive chords of the iso-lines. A small wall that turns far
would otherwise become a few flat sheets, which miss the wall, and the samples past
its rims would lie over the wall across the gap. The rule needs no closed direction:
a keyhole's wall turning 350 degrees lost faces with 2 samples, and still with 8 per
turn (OPE-302). Cells are not clipped to the exact trim curve, so the
tessellation may overshoot by up to one cell — harmless, because every crossing
is tried and checked against the true trim. What it must not have is a **gap**: the grid
used to start a fraction of a cell inside the minimum parameter edge, leaving an
uncovered band exactly where creases are, and every crossing the dense saddle
missed lay in it. The grid now starts before the minimum and ends past the
maximum. A sample past the rim is the point reflection, through the rim, of the
one as far inside: a spline evaluated past its domain is an extrapolated
polynomial that strays off the surface (OPE-211). Where the rim is a single point
— a sphere's pole, a cone's apex — the reflection would lay a sheet above it that
is not there, so the samples past it are that point, evaluated once: evaluated per
column it differs by rounding, which leaves a hole around the axis (OPE-302). A
segment through the exact pole only touches triangles and is not found; no dual
segment is one, because a pole is a CAD vertex and so a mesh node.

The grid is shifted by a fraction of a cell so that no grid line lies on the round
coordinates CAD geometry favours: the exact predicate counts a crossing on a line
as a touch and rejects it. The fractions are long decimals because the cell sizes
are themselves often round; 0.37 and 0.61 missed 60 probe points on round
coordinates (OPE-302).

Which grid samples lie inside the trim is asked of the CAD kernel, sample by
sample only near the trim curves. `ISurface3D::getTrimCurveBounds` gives boxes
no larger than a cell over those curves (long and thin along an axis-parallel
one) and over their copies a whole period away, which the classifier also
answers to, and the samples of every cell a box touches, plus one more on each
side, are asked for individually. The rest fall into regions no trim curve
passes through, so one question per region answers for all of it. The extra
sample is a margin for OpenCASCADE classifying against its own polygon of the
curves. The answers are the same as asking for every sample, and must be: a
region wrongly put outside the trim loses its cells, and with them real
crossings. For that reason a face whose outline has a gap wider than a cell
or that OpenCASCADE can make no polygon of (edges that do not connect, a slit of
two lines), where the kernel's answer can change away from every curve, is still
asked sample by sample, as is any surface that does not report its trim curves.
An outline that crosses itself is not detected: the kernel can then answer
inconsistently within one region, and the whole region takes the answer of its
first sample (OPE-247).

Cells with a corner inside the trim cannot show a face narrower than a cell: the
0.02 step ring of `SteppedCylinderSurfaceMesh 10.02`, sampled over its whole
28-wide parameter square at cells of 0.17, got no triangles and left 1,500 faces
missing. So the grid also keeps every cell that a box of the trim curves touches
(OPE-211). A cell kept without need is harmless, because every crossing is tried
and checked against the true trim.

Where the trim curves are not known, the surface contributes its own
triangulation instead, which follows them (`ISurface3D::triangulateTrimmedPatch`;
OpenCASCADE's BRepMesh on a copy of the face, so the CAD shape is never written
to), and its triangles are added to the grid's. It cannot replace the grid:
BRepMesh splits a planar face into a few triangles whose edges lie on symmetry
lines, where dual edges cross exactly — the touch the grid's jitter exists to
avoid — and left faces missing on three models. Its deflection is 0.015 of the
minimum edge length, whatever the cell size: at 0.05 its chords and the grid's
disagreed about which side of the surface a sliver's centre lay on, and gave
excess faces (OPE-257). It was once added to every surface, and took minutes on
some faces of real parts.

### Triangle soup index
`Core/3D/General/TriangleSoupIndex`

A uniform 3D grid over an unstructured set of triangles, answering the exact
segment-crossing query. Each triangle is registered in every cell its bounding
box overlaps; a query walks only the cells the segment passes through and runs
the exact predicate only on the triangles registered there. Knows nothing about
surfaces.

### Bounding-box tree
`Core/3D/General/BoundingBoxTree`

A part can have thousands of surfaces, and a dual edge passes a few of them. A
binary tree over the surfaces' tessellation bounds, split at the median box
centre, gives the ones whose bounds the dual edge meets, and only those are
asked for crossings. The same tree answers which boxes lie near a point, for the
surface-distance cap, the nearest other corner and the overlapping balls of
section 3. It only leaves out what cannot change the result, so the mesh is the
same as with a search through the whole part. On a gear with 7,201 faces these
searches took over 20 minutes for the balls alone; they now take seconds
(OPE-308).

---

## 5. Refinement

Two levels, CGAL Mesh_3's `Refine_facets_3` and `Refine_cells_3`. The facet
level always comes first.

### Facet refinement
`Core/3D/RCDT/SurfaceDelaunayRefiner`, `Core/3D/RCDT/SurfaceFacetCriteria`

Every face is classified once after seeding; after each insertion, the faces it
destroyed are forgotten and the faces of the cavity boundary and of the new
tetrahedra around the inserted vertex are reclassified. A restricted facet is
**bad** by CGAL's criteria, in CGAL's order:

0. **shape** — sin² of its smallest angle below sin²(`minAngleDegrees`);
1. **size** — only with `maximumElementSize` set: the weighted radius of its
   surface Delaunay ball above half of it. CGAL bounds the unweighted radius and
   waives it beside balls. Here balls are as wide as the bound, so that would
   flag nearly every facet on a curve; the weighted radius needs no waiver, and
   every point it inserts is further than the bound from all unweighted nodes;
2. **distance** — its orthocentre further than `chordDeviationTolerance` from
   its surface Delaunay ball centre;
3. **same patch** — two surface-interior vertices on different surfaces. This
   is how CGAL handles a facet straddling a crease: it refines it rather than
   refusing to restrict it.

Bad facets are refined **worst first** — ordered by the first failing
criterion, then by how badly — by inserting the surface Delaunay ball centre.
CGAL's refusals only: a point that no tetrahedron beside the facet conflicts
with (inserting it would not remove the facet), or one that is hidden or
coincident. No size floor, no proximity guard, no curve splits. Terminates on
an empty queue or at `maxRefinementIterations`, CGAL's
`maximal_number_of_vertices`.

**Exemption at protecting balls** (`Core/3D/RCDT/ProtectionExemption`, CGAL's
`Facet_criterion_visitor_with_features`). A facet with weighted vertices is
exempt from the shape criterion when it is small relative to the balls it
touches, and from the distance criterion when much smaller still: the ratio of
the smallest sphere orthogonal to a weighted and an unweighted vertex to the
weight, below 1.0 and 0.04. It applies to one weighted vertex, or two or three
with intersecting balls. Protection already guarantees the mesh at a crease,
and refining there only places points into the balls, where they are refused.
CGAL's own final saddle mesh keeps 51 facets under 30°, all touching a protected
vertex; ours keeps its bad triangles there too.

### Tetrahedron refinement  *(volume meshing only)*
`Core/3D/RCDT/TetrahedronDelaunayRefiner`

A tetrahedron inside the domain whose weighted circumradius / shortest edge
exceeds `tetrahedronCircumradiusToShortestEdgeRatio` (default 2.5; Shewchuk's bound only
guarantees termination above 2.0) is refined at its orthocentre, worst first.

- **Inside** comes from the ambient flood fill (section 6) from the restricted
  facets, recomputed once per round. CGAL asks the domain oracle at the
  orthocentre instead; for us that is OCC's point classification, whose
  tolerance band was the source of the retired phase test's failures.
- **The surface comes first**: after every insertion the facet level refines
  until no facet is bad, and a point whose conflict region holds a restricted
  facet whose surface Delaunay ball contains it — CGAL's **encroachment** —
  refines that facet instead. Every restricted facet an insertion would destroy
  is encroached, so the surface is never broken from below.

Slivers left by refinement are then exuded (`Core/3D/RCDT/SliverExuder`, CGAL's
`Slivers_exuder`): worst first, a vertex weight is raised until the sliver leaves
the regular triangulation, keeping the weight that makes the worst tetrahedron
around the vertex best. Only unweighted vertices are pumped, positions never
move, and a change is undone unless every face it touches keeps its
restriction, so the boundary mesh is unchanged. A vertex already pumped may be
pumped again, as in CGAL. CGAL's perturbation, which changes connectivity and so
needs vertex removal, is not done here; a fixed-connectivity substitute runs
after smoothing (see Sliver perturbation below).

---

## 6. After refinement

### Closed-boundary check
`Core/3D/RCDT/RestrictedFaceAudit`

A per-edge coverage invariant read **off the CAD topology**, not the flat "every
edge has exactly two faces" rule:

- An edge **on a curve** (its two nodes chain-adjacent along one): exactly one
  incident face per surface that curve bounds — one for a free boundary, two for
  an ordinary crease, three or more at a junction.
- An edge **not on a curve**: exactly two faces, both on the same surface.

The flat count test states a closed-2-manifold requirement the target models do
not all satisfy: in a conformal multi-material model, grain boundaries meet along
triple lines where three patches share one edge. Both paths hand every edge
that breaks the invariant to the caller (`BoundaryDefectReporter`,
`getBoundaryDefects()`). `meshVolume()` also throws if any edge is missing a
face — the ambient flood fill below would otherwise walk through a hole into
the solid. Excess and surface-mismatched faces don't open such a path, so they
are reported but not refused, and a missing face is refused even when it is
flagged as below the minimum feature width. Read-only: nothing is removed.

The count misses one defect: two faces folded flat onto each other on an edge
whose count is right, as OPE-214's flat sliver produced with all four of its
faces restricted. `findFoldedEdges` checks the geometry instead: two faces on
one edge less than 1° apart about it are reported as `FoldedFaces`, whatever
surfaces they are on and however many faces the edge carries, and
`meshSurface()` refuses a mesh with one (OPE-215). One pair is exempt: on an
edge along a CAD curve, faces on two different surfaces that both meet at that
curve, since the CAD itself may close to a knife edge there. Measured: on every golden
model and clip-4 no two faces on an edge are closer than 16°.

Both checks look at edges that carry a face, so they see a surface that lost all
of its faces only through a neighbour's face on a shared curve. A sphere smaller
than its protecting balls has no neighbour and goes unnoticed.
`findUnmeshedSurfaces` compares the topology's surfaces with the restricted faces
instead, a composite counting as meshed when any member has a face, and the
missing ones are listed in `BoundaryDefectReport3D::unmeshedSurfaceIds`. A run
that lost all of its surfaces is refused. Losing only some is not refused in
itself, so a volume mesh without a whole body or cavity is still returned; a lost
surface beside a meshed one leaves a hole, which `meshVolume()` refuses as above.
It also refuses a mesh with no tetrahedra left after the ambient ones are
removed: a loose face can be meshed, and so pass both checks, beside a solid that
lost all its surfaces (OPE-284).

### Ambient classification and removal
`Core/3D/RCDT/AmbientTetrahedronClassifier`, `Core/3D/RCDT/AmbientTetrahedronRemover`

A single flood fill from the bounding-supertet tetrahedra, crossing only
non-restricted faces. It reaches the true exterior and any interior voids at
once, and deliberately does not distinguish them — a through-hole connects the
two without crossing a restricted face. Everything reached is stripped, along
with the bounding tetrahedron's four nodes.

### Laplacian smoothing with re-projection
`Core/3D/General/SurfaceMeshSmoother`

Each interior vertex moves toward the centroid of its mesh neighbours and is
re-projected onto its owning CAD surface, for a fixed number of sweeps. Vertices
on a CAD edge or corner never move. Measured on the new pipeline: without it,
every triangle under 30° touches a crease (the exemption zone); with it, many of
those improve and a few interior ones appear. Removing it was worse on every
model.

Laplacian moves do not always improve angles, so a sweep puts back the nodes of
any triangle it would leave with a smaller angle than it had and than the mesh's
worst triangle had. A sweep therefore never lowers the worst triangle angle. The
triangle check and the tetrahedron guard below run in turn until neither puts a
node back. Before this check (OPE-222), smoothing lowered `ThinCapBoxVolume`'s
worst triangle from 27.2° (unsmoothed) to 26.0°. With it the worst triangle is
27.4°, and every golden model's worst triangle went up (saddle 5.2° → 7.3°,
`SharpCreaseBracket` 4.9° → 7.1°, `HexNutSurfaceMesh` 23.7° → 27.2°).

### Tetrahedron quality guard
`Core/3D/General/TetrahedronQualityGuard`

A sweep proposes every move at once, so two moves each harmless alone can invert
a tetrahedron they share. Each tetrahedron is judged with **all four** of its
nodes at their proposed positions, and one that would invert — or whose
smallest dihedral angle would fall below the sliver bound and below what it was,
so smoothing cannot undo exudation — has all of its nodes put back. A node put back never moves again in that call, so the process
terminates and a fully-reverted tetrahedron has exactly its original
orientation. Only relevant when the surface bounds a volume mesh.

### Sliver perturbation  *(volume meshing only)*
`Core/3D/General/SliverPerturber`

After smoothing, each sliver's vertices take steps along the gradient of their
worst tetrahedron's smallest dihedral angle, keeping the best one that passes.
Interior vertices move freely; surface vertices move in the tangent plane and are
re-projected onto their CAD surface; curve, corner and composite-seam vertices
never move (`SurfaceNodeClassification`, shared with the smoother). The
connectivity is fixed. A move must invert no tetrahedron, raise the smallest
dihedral angle around the vertex, and push no surface triangle below the smaller
of its own angle and `minAngleDegrees`. A stricter "no surface triangle worse"
rule blocked most moves, since nearly every sliver vertex lies on the surface:
`BoxWithHole` 49 → 46 tetrahedra below 15°, against 49 → 21 with the floor
(worst 5.88° → 8.37°). CGAL's random perturbation is left out so results are
reproducible; a fixed-direction substitute was measured and dropped (+27% run
time, and worse than the gradient alone without the strict rule). OPE-221.

### Sliver swapping  *(volume meshing only)*
`Core/3D/General/SliverSwapper`

Perturbation cannot reach a sliver whose vertices are all on curves or corners,
which is what it leaves behind. After extraction, each sliver, worst first, is
removed by changing connectivity instead (TetWild §3.2; Freitag and
Ollivier-Gooch 1997): removal of one of its interior edges, retriangulating the
ring of at most 7 tetrahedra around it in every possible way, or a 2-3 flip of
one of its interior faces. The best candidate is kept if every new tetrahedron is
positive, decided exactly, and their smallest dihedral angle beats the replaced
tetrahedra's. Since they are positive they tile exactly the region they replace,
so the mesh stays conforming. No edge or face of a boundary triangle is ever
swapped and no node moves, so the boundary is untouched. `BoxWithHole` 21 → 4
tetrahedra below 15° (worst 8.37°, unchanged); `ThinCapBoxVolume` 8 → 0 (worst
13.06° → 16.05°). OPE-287.

### Node compaction
`Core/3D/General/UnreferencedNodeRemover`

The output keeps the working triangulation's node ids, including slots of
removed bounding vertices and vertices no output cell uses. After smoothing, the
nodes nothing references are dropped and the rest renumbered densely, keeping
their order; the boundary defect report is translated to the new numbering.

---

## 7. The 2D path — a different algorithm

- **Bowyer-Watson plus explicit constraint recovery** by iterative edge swapping
  (`Core/2D/ConstrainedDelaunay2D`, `Core/2D/General/MeshOperations2D`). This is the
  opposite of the 3D approach, where constraints emerge from restriction and are
  never recovered.
- **Ruppert/Shewchuk refinement** (`Core/2D/ShewchukRefiner2D`): encroached
  segments first, then circumcenters of poor-quality triangles; a circumcentre
  that would encroach a segment splits the segment instead (demotion), which is
  the termination argument.
- **Diametral-circle encroachment with a periodic frame shift**
  (`Core/2D/General/ConstraintChecker2D`): the candidate point is shifted into the
  segment's own periodic frame before the test, so a point near the opposite
  period boundary still registers as encroaching.
- **Boundary-split callback** (`Core/2D/Periodic/BoundarySplitSynchronizer2D`): fires after
  each boundary segment split so a twin segment can be split identically —
  the mechanism a future periodic mesher needs.
- `CHECK_MESH_EACH_ITERATION=1` enables per-iteration integrity checks. **2D
  only** — it does nothing in 3D.

---

## 8. Verification technique

Behaviour preservation is proven by **diffing the meshes**, not by passing
tests: `./scripts/refactor-check.sh` meshes representative models and compares
every full-precision `.tsv` against `tests/golden/`. Any difference means the
change was not a refactor.

**External reference: CGAL Mesh_3.** The harness `~/tmp/cgal-saddle` (outside
the repository) meshes the saddle with CGAL from the same OCC geometry. With
`protected=<file>` it starts from *our* protected point set instead of CGAL's
own protection; `max_vertices=N` stops it after N vertices; `export=` writes
each facet with CGAL's own quality verdict and insertion point. Together these
compare the two refiners from identical inputs, step by step.

---

## 9. Retired (OPE-186)

The path `meshSurface()` and `meshVolume()` ran before 2026-09-28. Its code is in
git history up to `873c9bf`; `doc/History/RCDT_Restriction_Audit.md` inventories its
restriction decisions.

- **`CurveProtectionScheme` / `CurveProtectionSubdivider`** — protection sized
  from the longer adjacent segment, subdivided where it could not satisfy its
  own properties. Broke CGAL's conditions on every model.
- **`RestrictedTriangulation` / `DualEdgeRestrictionOracle`** — the unweighted
  dual-edge test behind a vertex-surface gate, plus accept-only shortcut routes
  (a protected-edge uniqueness rule, a centroid phase test through OCC's solid
  classifier, `PointPhase`) and a seam-surface carve-out.
- **`RCDTRefiner`** and its priorities — curve-segment encroachment splits,
  bad-triangle refinement with Shewchuk demotion, skinny-tetrahedron refinement,
  non-manifold-edge repair — with a size floor, proximity guard, protecting-ball
  refusals and permanently unrefinable sets.
- **`RestrictedFaceAudit`'s removal passes** — same-curve chord faces and
  over-acceptance flaps removed after refinement.

---

## See also

- `doc/RCDT_Current.md` — the algorithm itself, phase by phase, for comparing against the historical path
- `doc/Meshing_Core_Overview.md` — module layout and ownership
- `doc/Terminology.md` — CAD and mesh glossary
- `doc/History/RCDT_Historical.md`, `doc/Flowcharts/` — the paper's algorithm and the
  retired implementation of it
