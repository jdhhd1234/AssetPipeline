# Vector and geometry algorithms: which one, when

Companion to `SKILL.md` (Stage 3). Read the section for the problem in front of you, take the recommended
algorithm and library call, and do not hand-write geometry math that a library already does.

Every API named here was checked on this machine on 2026-12-15 unless it is marked *not installed*.

## 0. How to use this file

1. Find your situation in section 31 (quick lookup) or in the table of contents.
2. Read that section: it names the algorithm, the library call, the failure modes and the tolerance.
3. Prefer, in order: a Blender built-in (`mathutils`, `bmesh`, modifiers), then `numpy`, then `trimesh` /
   `scipy` outside Blender, then your own code. Own code needs a reason in a comment.
4. Every numeric check states its tolerance in metres or degrees. "Close enough" is not a tolerance.
5. A geometry check that the user will rely on gets a tiny self-test on a known shape (a unit cube, a
   cylinder) before it runs on the real asset.

### Table of contents

0. How to use this file
1. Environment: what is installed where
2. Numerical robustness and tolerances
3. Vector basics: dot, cross, projection, angles
4. Coordinate spaces and transforms
5. Rotations: matrices, quaternions, Euler, axis-angle
6. Closest point and distance queries
7. Intersection tests (primitive vs primitive)
8. Ray casting
9. Spatial indexing: BVH, KD-tree, grids
10. Bounding volumes: AABB, OBB, sphere, capsule, cylinder
11. Convex hulls
12. Polygons and triangulation
13. Mesh topology and validation
14. Mesh repair
15. Booleans and CSG
16. Plane cuts, sections and slicing
17. Measurement: area, volume, centroid, inertia
18. Surface sampling and point distribution
19. Curves: Bezier, splines, arc length, frames
20. Curvature and surface analysis
21. Normals and shading
22. Decimation, LOD and simplification
23. UVs: unwrapping checks, texel density, packing
24. Collision meshes and convex decomposition
25. Placement, snapping and scattering
26. Alignment, registration and symmetry
27. 2D silhouette and image comparison
28. Game-asset geometry checks (recipes)
29. Performance: numpy over Python loops
30. Anti-patterns
31. Quick lookup by situation

---

## 1. Environment: what is installed where

| Library | Blender 5.2 bundled Python | System Python 3.12 |
|---|---|---|
| `mathutils` (+ `geometry`, `bvhtree`, `kdtree`, `noise`, `interpolate`) | yes | no |
| `bmesh` (`ops`, `utils`, `geometry`) | yes | no |
| `numpy` | yes | yes (2.5.3) |
| `scipy` | **no** | yes (1.18.1) |
| `trimesh` | **no** | yes (5.2.2) |
| `python-fcl` (for `trimesh.collision`) | no | yes (0.7.0.11) |
| `networkx` | no | yes (3.7) |
| `rtree` | no | yes (1.4.1) |
| `shapely` | no | yes (2.2.0) |
| `manifold3d` | no | *not installed* |
| `fast_simplification` | no | *not installed* |
| `mapbox_earcut`, `triangle` (polygon triangulation for caps) | no | *not installed* |
| `vhacdx`, `coacd` | no | *not installed* |
| `embreex` / `pyembree` | no | *not installed* |
| `open3d`, `opencv`, `scikit-image` | no | *not installed* |

What this means in practice for `trimesh` (system Python):

| Works now | Needs a missing package |
|---|---|
| `convex_hull`, `bounding_box_oriented`, `bounds.oriented_bounds` | `simplify_quadric_decimation` (fast_simplification) |
| `split`, `facets`, `face_adjacency_angles` | `convex_decomposition` (vhacdx) |
| `section`, `section_multiplane`, `intersections.mesh_plane` | `slice_plane(..., cap=True)` (mapbox_earcut or triangle) |
| `Path2D.area`, `polygons_full` (shapely) | `boolean` with `manifold` engine (manifold3d) |
| `slice_plane` without cap (shapely) | |
| `mesh.ray.*`, `contains` (rtree) | |
| `proximity.closest_point`, `nearest.on_surface`, `proximity.signed_distance` (rtree) | |
| `registration.icp`, `registration.procrustes` | |
| `curvature.discrete_mean_curvature_measure`, `discrete_gaussian_curvature_measure` | |
| `sample.sample_surface`, `sample_surface_even`, `voxelized`, `subdivide`, `smoothing.filter_taubin` | |
| `bounds.minimum_cylinder`, `nsphere.minimum_nsphere`, `repair.fill_holes`, `repair.fix_normals` | |
| `collision.CollisionManager` (python-fcl) | |
| `boolean` (engine: `blender`, spawns Blender; slow) | |

Rules that follow:

- Ray casts, nearest-point and inside/outside tests on an exported file: `trimesh` (rtree) works. Inside a
  Blender script use `BVHTree` (section 8, 9).
- `Path3D.to_planar()` is deprecated; use `to_2D()`. `Path2D.area` works (shapely).
- Booleans: use Blender's Boolean modifier with solver `MANIFOLD` or `EXACT` (section 15), not
  `trimesh.boolean`, which only shells out to Blender anyway.
- Do not `pip install` into Blender's bundled Python without asking the user.

Solver and mode enums read from Blender 5.2 on this machine (still read them at runtime, see section 30):

- `BooleanModifier.solver`: `FLOAT`, `EXACT`, `MANIFOLD`
- `DecimateModifier.decimate_type`: `COLLAPSE`, `UNSUBDIV`, `DISSOLVE`
- `RemeshModifier.mode`: `BLOCKS`, `SMOOTH`, `SHARP`, `VOXEL`

---

## 2. Numerical robustness and tolerances

### 2.1 Pick tolerances from the asset scale

Game assets here use metres. Default tolerances:

| Quantity | Tolerance | Why |
|---|---|---|
| Vertex merge distance | `1e-4` m (0.1 mm) | Blender's own default; below any visible detail |
| "Touching" contact gap | `1e-3` m (1 mm) | Floating-part checks; smaller than a bevel |
| Visible gap | `5e-3` m (5 mm) | A player can see a 5 mm gap on a hand-held prop |
| Planarity of a quad / n-gon | `1e-4` m out of plane, or 1 degree | Non-planar n-gons triangulate unpredictably |
| Parallel / perpendicular test | `1e-6` on normalized dot product, or 0.01 degree | |
| Degenerate triangle area | `1e-10` m^2 | Below float32 noise for a 1 m object |
| Degenerate edge length | `1e-6` m | |
| Normal direction match | dot > `0.999` (~2.6 degrees) | |
| Dimension check vs brief | 1 % or 5 mm, whichever is larger | |

Scale them with the object: for a 100 m building multiply distance tolerances by 10; for a 5 cm ring
divide by 10. A rule of thumb is `tol = 1e-5 * bbox_diagonal` for merge distances.

### 2.2 Float32 vs float64

- Blender stores mesh coordinates as float32 (about 7 significant digits). At 1000 m from the origin the
  resolution is about 0.06 mm. Model assets near the origin.
- `mathutils.Vector` math runs in float32 storage too. For sums over many triangles (volume, centroid)
  pull coordinates into a `numpy` float64 array first.
- `trimesh` uses float64.

### 2.3 Robust predicates

- Orientation (`orient2d`, `orient3d`) and in-circle tests decide topology. A wrong sign from rounding
  breaks triangulations and hulls. Use library code (`scipy.spatial` Qhull, `mathutils.geometry`,
  `bmesh.ops`), which handles degenerate input, instead of writing your own sign tests.
- When you must compare a dot product with zero, compare with a tolerance: `abs(d) < eps`.
- Normalize before comparing angles; never compare un-normalized dot products with a threshold.
- `Vector.normalized()` of a zero vector returns a zero vector silently in Blender. Check `length > eps`
  first.

### 2.4 Clamping before `acos` / `asin`

```python
import math
def angle_between(a, b):
    # mathutils: a.angle(b) already clamps; raises ValueError on a zero vector
    d = max(-1.0, min(1.0, a.normalized().dot(b.normalized())))
    return math.acos(d)
```

Prefer `Vector.angle(other, fallback)` (returns `fallback` for zero-length vectors instead of raising)
and `Vector.angle_signed` for 2D vectors.

For small angles `acos` loses precision. Use `atan2(|a x b|, a . b)` when angles below about 0.1 degree
matter (planarity, crease detection):

```python
import numpy as np
def robust_angle(a, b):
    return np.arctan2(np.linalg.norm(np.cross(a, b)), np.dot(a, b))
```

---

## 3. Vector basics: dot, cross, projection, angles

### 3.1 What each operation answers

| Question | Operation | Blender | numpy |
|---|---|---|---|
| How aligned are two directions? | dot of unit vectors | `a.dot(b)` | `np.dot(a, b)` / `np.einsum('ij,ij->i', A, B)` |
| Angle between directions | `atan2(|a x b|, a . b)` | `a.angle(b)` | section 2.4 |
| Signed angle around an axis | `atan2(axis . (a x b), a . b)` | own 1-liner | same |
| Perpendicular to two vectors | cross | `a.cross(b)` | `np.cross(a, b)` |
| Is point left/right of a 2D line? | 2D cross sign | `(b-a).cross(p-a)` on 2D vectors (returns float) | `d[:,0]*e[:,1] - d[:,1]*e[:,0]` (numpy 2 rejects 2D `np.cross`) |
| Length of `a` along `b` | `a . b_hat` | `a.dot(b.normalized())` | |
| Component of `a` along `b` | projection | `a.project(b)` | `(a.b / b.b) b` |
| Component of `a` perpendicular to `b` | rejection | `a - a.project(b)` | |
| Mirror a direction about a plane | reflection | `a.reflect(n)` | `a - 2 (a.n) n` |
| Interpolate positions | lerp | `a.lerp(b, t)` | `a + t (b - a)` |
| Interpolate unit directions | slerp | `a.slerp(b, t)` | via quaternion |
| Any vector perpendicular to `n` | `n.orthogonal()` | `n.orthogonal()` | see 3.3 |
| Triangle normal | normalized cross of edges | `geometry.normal(a, b, c)` | `np.cross(b-a, c-a)` |
| Polygon normal (n-gon) | Newell's method | `geometry.normal(*verts)` | see 3.4 |

### 3.2 Signed angle around an axis

Use for: hinge angles, door swing, how far a part is rotated about its pivot.

```python
import math
def signed_angle(a, b, axis):
    a = a - a.project(axis); b = b - b.project(axis)   # work in the plane normal to the axis
    return math.atan2(axis.normalized().dot(a.cross(b)), a.dot(b))
```

### 3.3 Building an orthonormal basis from one vector

Use for: placing a decal on a surface normal, orienting a scattered rock, a local frame on a curve.

- Blender: `n.to_track_quat('Z', 'Y').to_matrix()` gives a rotation whose Z is `n`.
- Without Blender, use the branch-free Duff et al. (2017) construction, which avoids the singularity of
  "cross with world up" when `n` is parallel to up:

```python
import numpy as np
def basis_from_normal(n):
    n = n / np.linalg.norm(n)
    s = np.copysign(1.0, n[2])
    a = -1.0 / (s + n[2])
    b = n[0] * n[1] * a
    t = np.array([1 + s * n[0] * n[0] * a, s * b, -s * n[0]])
    u = np.array([b, s + n[1] * n[1] * a, -n[1]])
    return t, u, n
```

Never use `cross(n, world_up)` without a fallback: it is zero when `n` points straight up, which is the
most common normal on a game prop (tops of crates, floors).

### 3.4 Polygon normal: Newell's method

For a non-planar or concave n-gon, cross product of two edges can point the wrong way. Newell's method
sums over all edges and is stable:

```python
import numpy as np
def newell_normal(pts):               # pts: (n, 3) in order
    p, q = pts, np.roll(pts, -1, axis=0)
    n = np.array([
        np.sum((p[:, 1] - q[:, 1]) * (p[:, 2] + q[:, 2])),
        np.sum((p[:, 2] - q[:, 2]) * (p[:, 0] + q[:, 0])),
        np.sum((p[:, 0] - q[:, 0]) * (p[:, 1] + q[:, 1])),
    ])
    return n / np.linalg.norm(n)
```

In Blender `mathutils.geometry.normal(*verts)` does this for you; `face.normal` on a `bmesh` face is
already Newell-based.

### 3.5 Batch operations

When you have more than about 100 vectors, stop using `mathutils.Vector` in a loop:

```python
import numpy as np
dots   = np.einsum('ij,ij->i', A, B)                 # row-wise dot
lens   = np.linalg.norm(A, axis=1)
unit   = A / np.maximum(lens[:, None], 1e-12)
crossN = np.cross(A, B)                              # row-wise cross
```

---

## 4. Coordinate spaces and transforms

### 4.1 Know which space each API works in

| API | Space of inputs and outputs |
|---|---|
| `mesh.vertices[i].co`, `bm.verts[i].co` | object local |
| `obj.matrix_world @ co` | world |
| `obj.ray_cast(origin, direction)` | object local |
| `obj.closest_point_on_mesh(origin)` | object local |
| `scene.ray_cast(depsgraph, origin, direction)` | world |
| `BVHTree.FromObject(obj, depsgraph)` | object local (evaluated mesh, modifiers applied) |
| `BVHTree.FromPolygons(verts, polys)` | whatever space you pass in |
| `obj.bound_box` | object local, 8 corners |
| `obj.dimensions` | local bbox size times object scale (not rotated world AABB) |
| `trimesh.load(...)` of an export | exporter's space (Y-up for glTF, see section 4.5) |

The most common geometry bug in this pipeline is mixing local and world space. Convert once, at the
boundary, and name variables `*_w` (world) and `*_l` (local).

### 4.2 Transforming points, directions and normals

```python
from mathutils import Matrix
M = obj.matrix_world
p_w = M @ p_l                                  # point: full matrix
d_w = M.to_3x3() @ d_l                         # direction: rotation + scale, no translation
n_w = (M.to_3x3().inverted_safe().transposed() @ n_l).normalized()   # normal: inverse transpose
```

- Normals need the inverse transpose whenever scale is non-uniform. With uniform scale, `to_3x3()` and
  normalize is enough, but the inverse transpose is always correct.
- `Matrix.inverted_safe()` returns a usable matrix for singular input; `inverted()` raises.
- A transform with a negative determinant (mirror) flips triangle winding. Check `M.determinant() < 0`
  before exporting and either apply the transform with normal recalculation or flip faces.

numpy version for many points:

```python
import numpy as np
def transform_points(M, P):           # M: 4x4 numpy, P: (n, 3)
    return P @ M[:3, :3].T + M[:3, 3]
def transform_normals(M, N):
    A = np.linalg.inv(M[:3, :3]).T
    N2 = N @ A.T
    return N2 / np.linalg.norm(N2, axis=1, keepdims=True)
```

### 4.3 Changing pivots / origins

To move an object's origin to `pivot_w` without moving geometry:

```python
from mathutils import Matrix
def set_origin(obj, pivot_w):
    pivot_l = obj.matrix_world.inverted() @ pivot_w
    obj.data.transform(Matrix.Translation(-pivot_l))
    obj.matrix_world.translation = obj.matrix_world @ pivot_l
```

Pivot conventions for game assets: bottom-centre for props that sit on the floor, hinge axis for doors and
lids, grip point for hand-held weapons, socket point for attachments.

### 4.4 Applying transforms

Before validation and export the mesh should have identity rotation and unit scale (validators check
this). Use `obj.data.transform(obj.matrix_basis)` then `obj.matrix_basis = Matrix()` for a single
unparented object, or `bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)`.
After applying a mirror (negative scale), recalculate normals (section 21).

### 4.5 Engine axes

| Target | Up | Forward | Units |
|---|---|---|---|
| Blender | +Z | -Y (front view looks along +Y) | metres |
| glTF / GLB (Godot, web) | +Y | +Z | metres |
| Unity (FBX) | +Y | +Z (exporter: `-Z` forward, `Y` up) | metres |
| Unreal (FBX) | +Z | +X | centimetres |

The exporters do the conversion; do not rotate the mesh by hand. When checking an exported GLB with
`trimesh`, remember it is Y-up: the asset's height is `extents[1]`, not `extents[2]`.

---

## 5. Rotations: matrices, quaternions, Euler, axis-angle

| Need | Use | Why |
|---|---|---|
| Store or interpolate an orientation | quaternion | No gimbal lock; slerp is smooth |
| Apply rotation to many points | 3x3 matrix | One matmul per point |
| Human-readable or UI angles | Euler | Only for display and authored keyframes |
| Rotate by angle about an axis | axis-angle | `Matrix.Rotation(angle, 4, axis)` or `Quaternion(axis, angle)` |
| Rotation that takes direction `a` to `b` | `a.rotation_difference(b)` | Minimal-arc quaternion |
| Point one axis at a target | `dir.to_track_quat('Z', 'Y')` | Track axis + up axis |
| Average several orientations | normalized sum of aligned quaternions (flip `q` if `q.dot(q0) < 0`) | Fine for close orientations |
| Smooth interpolation | `q1.slerp(q2, t)` | Constant angular speed |
| Random uniform rotation | `scipy.spatial.transform.Rotation.random()` or Shoemake's method | Uniform over SO(3); random Euler is not uniform |
| Convert between forms (system Python) | `scipy.spatial.transform.Rotation` | `from_matrix`, `as_quat`, `as_euler`, `as_rotvec` |

Rules:

- Compose rotations as matrices or quaternions, never by adding Euler angles.
- `q` and `-q` are the same rotation. Before interpolating or averaging, make the dot product positive.
- Orthonormalize a matrix that drifted after many multiplications: `M.to_quaternion().to_matrix()` in
  Blender, or `scipy.spatial.transform.Rotation.from_matrix(M).as_matrix()`.
- Extract rotation and scale from a 4x4: `loc, rot, scale = M.decompose()`.

Uniform random rotation without scipy (Shoemake):

```python
import math, random
from mathutils import Quaternion
def random_quat(rng=random):
    u1, u2, u3 = rng.random(), rng.random(), rng.random()
    a, b = math.sqrt(1 - u1), math.sqrt(u1)
    return Quaternion((b * math.cos(2 * math.pi * u3), a * math.sin(2 * math.pi * u2),
                       a * math.cos(2 * math.pi * u2), b * math.sin(2 * math.pi * u3)))
```

For scattered props you usually want only a random yaw (rotation about Z), not a uniform 3D rotation.

---

## 6. Closest point and distance queries

### 6.1 Primitive queries (`mathutils.geometry`)

| Query | Call | Returns |
|---|---|---|
| Point to infinite line | `intersect_point_line(pt, l1, l2)` | `(closest_point, t)`; `t` outside `[0, 1]` means beyond the segment ends |
| Point to segment | clamp `t` from the above to `[0, 1]`, or `intersect_point_line_segment` | |
| Point to triangle | `closest_point_on_tri(pt, a, b, c)` | closest point (on the triangle, including edges) |
| Point to plane (signed) | `distance_point_to_plane(pt, plane_co, plane_no)` | signed distance; sign tells side |
| Line to line | `intersect_line_line(a1, a2, b1, b2)` | the two closest points, or `None` if parallel |
| Point projected into triangle | `intersect_point_tri(pt, a, b, c)` | projected point if inside, else `None` |

Segment to segment closest points: take `intersect_line_line`, then clamp each parameter to `[0, 1]` and
re-project (Ericson, *Real-Time Collision Detection*, 5.1.9). If you need many, write the vectorized
numpy version once and test it on parallel and crossing segments.

### 6.2 Point to mesh

| Situation | Use |
|---|---|
| Inside Blender, one or a few queries | `obj.closest_point_on_mesh(p_l)` (local space) |
| Inside Blender, many queries | `BVHTree.FromObject(obj, depsgraph)` then `tree.find_nearest(p_l)` |
| All points within radius `r` of a surface | `tree.find_nearest_range(p_l, r)` |
| Outside Blender | `trimesh.proximity.closest_point` / `mesh.nearest.on_surface` |
| Point cloud only, no surface | KD-tree (section 9.2) |

`find_nearest` returns `(location, normal, index, distance)` or `(None, None, None, None)` when nothing is
inside `distance`. Always pass a `distance` cap for speed when you know the scale.

### 6.3 Mesh to mesh distance

| Need | Algorithm |
|---|---|
| Do two meshes touch? (yes/no) | `BVHTree.overlap(other)` for intersecting triangle pairs; for "touching within eps" see 28.2 |
| Minimum distance between two meshes | `trimesh.collision.CollisionManager.min_distance_single` (FCL, installed) |
| Minimum distance inside Blender | sample one mesh's vertices and edge midpoints, `find_nearest` on the other's BVH, take min, then refine; exact enough at 1 mm sampling |
| Max deviation between two versions of a mesh (LOD error) | one-sided Hausdorff: sample surface A, nearest on B, take max; do both directions for symmetric Hausdorff |
| Average deviation | mean of the same samples (or RMS) |

Hausdorff distance is the right metric for "how far is the LOD from the original". Report it in mm.
`scipy.spatial.distance.directed_hausdorff` works on point sets (vertices or surface samples) and is
installed in system Python.

### 6.4 Signed distance and inside/outside

| Situation | Use |
|---|---|
| Is a point inside a closed mesh (Blender)? | BVH `find_nearest` and check `dot(p - hit, normal) < 0`; robust for watertight meshes with correct normals |
| Same, robust to small holes | Cast 3 rays in random directions with BVH, count hits (odd = inside), take majority vote |
| Many points, voxel accuracy is fine | voxelize (`trimesh` `voxelized(pitch).fill()`) and look up |
| Outside Blender | `mesh.contains(points)` / `trimesh.proximity.signed_distance` (needs a watertight mesh) |
| Convex shape only | all plane distances `<= 0` (half-space test) |

The normal-sign test fails near sharp concave corners and on non-watertight meshes; the ray parity test
fails exactly on edges and vertices. Majority voting over three random directions fixes both in practice.

---

## 7. Intersection tests (primitive vs primitive)

Reference: Ericson, *Real-Time Collision Detection*; Möller and Haines, *Real-Time Rendering*.

| Pair | Algorithm | Blender call |
|---|---|---|
| Ray vs triangle | Möller-Trumbore | `geometry.intersect_ray_tri(a, b, c, ray_dir, ray_orig, clip=True)` |
| Segment vs plane | parametric line-plane | `geometry.intersect_line_plane(p1, p2, plane_co, plane_no)` (infinite line; check `t` yourself for a segment) |
| Line vs sphere | quadratic | `geometry.intersect_line_sphere(p1, p2, center, radius, clip=True)` |
| Plane vs plane | cross of normals | `geometry.intersect_plane_plane(co_a, no_a, co_b, no_b)` -> `(point, direction)` |
| Three planes / half-space intersection | `geometry.points_in_planes(planes)` | 4D vectors `(nx, ny, nz, -d)` |
| Triangle vs triangle 3D | Möller (1997) or Devillers-Guigue | Many: `BVHTree.overlap` |
| Triangle vs triangle 2D | separating axis | `geometry.intersect_tri_tri_2d` |
| 2D segment vs segment | orientation tests | `geometry.intersect_line_line_2d` |
| Point in 2D triangle / quad | barycentric | `geometry.intersect_point_tri_2d`, `intersect_point_quad_2d` |
| Circle vs circle 2D | distance of centres | `geometry.intersect_sphere_sphere_2d` |
| AABB vs AABB | per-axis interval overlap | numpy: `np.all(minA <= maxB) and np.all(minB <= maxA)` |
| OBB vs OBB | separating axis theorem, 15 axes | own code (Gottschalk); or FCL boxes |
| Sphere vs sphere | `|c1 - c2| <= r1 + r2` | |
| Sphere vs AABB | clamp centre into box, compare distance | |
| Capsule vs capsule | segment-segment closest distance vs `r1 + r2` | section 6.1 |
| Convex vs convex (general) | GJK (distance) / EPA (penetration) | FCL via `trimesh.collision` |
| Mesh vs mesh | BVH-vs-BVH traversal | `BVHTree.overlap`, `CollisionManager.in_collision_internal` |

### 7.1 Separating axis theorem (SAT) in one paragraph

Two convex shapes do not intersect if and only if there is an axis on which their projections do not
overlap. Candidate axes: the face normals of both shapes and, in 3D, the cross products of each edge
direction pair. For two OBBs that is 3 + 3 + 9 = 15 axes. Use SAT for boxes and small convex hulls; use GJK
for anything with many faces.

### 7.2 Ray vs triangle details

`intersect_ray_tri` treats triangles as double-sided and returns the hit point. If you need the
parameter `t`, compute `(hit - orig).dot(dir)` with a unit `dir`. Pass `clip=False` to test the infinite
line instead of the ray.

### 7.3 Triangle-triangle intersection for self-intersection checks

```python
from mathutils.bvhtree import BVHTree
import bmesh
def self_intersections(obj, depsgraph):
    bm = bmesh.new(); bm.from_object(obj, depsgraph); bm.faces.ensure_lookup_table()
    tree = BVHTree.FromBMesh(bm, epsilon=0.0)
    pairs = tree.overlap(tree)
    # overlap() reports neighbours that share an edge or vertex: drop pairs that share a vertex
    bad = [(i, j) for i, j in pairs if i < j and
           not set(v.index for v in bm.faces[i].verts) & set(v.index for v in bm.faces[j].verts)]
    bm.free()
    return bad
```

Self-intersections matter for: booleans (solver may fail), 3D printing, cloth, lightmap baking. For a
low-poly game prop built from overlapping pieces, intersecting separate parts are normal and allowed;
check only within one connected piece.

---

## 8. Ray casting

### 8.1 Choosing the ray caster

| Situation | Use |
|---|---|
| One object, a few rays, inside Blender | `obj.ray_cast(origin_l, dir_l, distance=...)` |
| Whole scene, need which object was hit | `scene.ray_cast(depsgraph, origin_w, dir_w)` |
| One object, thousands of rays | `BVHTree.FromObject(obj, depsgraph)` once, then `tree.ray_cast` |
| Many objects, many rays | one BVH per object, transform rays into each object's local space |
| Outside Blender | `mesh.ray.intersects_location(origins, directions)` (`ray_triangle` backend: numpy + rtree, no embree; slower than Blender's BVH on big batches) |
| Visibility of millions of samples | render-based (Z buffer / ID pass) instead of rays |

### 8.2 Building rays correctly

- Direction must be normalized for the returned distance to be in metres.
- Start rays slightly off the surface (`origin + normal * 1e-4`) when casting from a surface point, or the
  ray hits its own triangle at distance 0.
- `scene.ray_cast`, `obj.ray_cast` and `BVHTree.FromObject` only see the evaluated geometry; call
  `depsgraph.update()` after edits made in the same script. Without it, `FromObject` on an object whose
  modifiers just changed can raise `ValueError: ... Cannot get a mesh from object` (seen on Blender 5.2).
- Hidden objects are skipped by `scene.ray_cast` depending on view-layer visibility; do not rely on it to
  test hidden helper meshes.

### 8.3 Common ray-cast jobs

| Job | Rays |
|---|---|
| Drop an object onto the ground | one ray from the object's lowest point straight down (`-Z`) |
| Find the floor height under many scatter points | grid of downward rays from above the bbox top |
| Inside/outside test | three random directions, parity, majority vote (section 6.4) |
| Ambient occlusion / cavity bake check | hemisphere of rays per vertex, cosine-weighted |
| Wall thickness | ray from each surface sample along `-normal`, distance to first hit on the same mesh |
| Silhouette from a direction | orthographic grid of rays; hit/miss mask (section 27) |
| Is a part hidden from all views? | rays from many camera positions (Fibonacci sphere, section 18.4) to sample points on the part |
| Line of sight for gameplay check | segment test: ray with `distance = |b - a|` |

### 8.4 Wall-thickness check

```python
from mathutils.bvhtree import BVHTree
def min_wall_thickness(obj, depsgraph, samples):   # samples: list of (point_l, normal_l)
    tree = BVHTree.FromObject(obj, depsgraph)
    out = []
    for p, n in samples:
        loc, nrm, idx, dist = tree.ray_cast(p - n * 1e-4, -n)
        if loc is not None:
            out.append(dist)
    return min(out) if out else None
```

Use for: 3D print exports, thin blades that z-fight, shells that render back faces.

---

## 9. Spatial indexing: BVH, KD-tree, grids

### 9.1 Which index

| Data | Query | Index |
|---|---|---|
| Triangles | ray, nearest point on surface, triangle overlap | BVH (`mathutils.bvhtree.BVHTree`) |
| Points | nearest point, k nearest, all within radius | KD-tree (`mathutils.kdtree.KDTree`; `scipy.spatial.cKDTree`) |
| Points, all pairs closer than `r` | pair search | `cKDTree.query_pairs(r)` (scipy) or a uniform grid |
| Uniformly sized objects in 2D/3D | neighbour lookup, scatter rejection | uniform hash grid (dict of cell -> list) |
| Very uneven object sizes | broad-phase culling | BVH over AABBs, or sort-and-sweep |
| Many moving AABBs | broad-phase | sort-and-sweep on one axis |

### 9.2 KD-tree in Blender

```python
from mathutils.kdtree import KDTree
kd = KDTree(len(points))
for i, p in enumerate(points):
    kd.insert(p, i)
kd.balance()                          # required before any query
co, index, dist = kd.find(q)          # nearest
hits = kd.find_n(q, 8)                # 8 nearest: list of (co, index, dist)
near = kd.find_range(q, 0.01)         # all within 1 cm
```

Use for: merging near-duplicate vertices across objects, matching vertices between LODs, snapping to the
nearest socket, Poisson disk rejection.

### 9.3 KD-tree outside Blender

```python
from scipy.spatial import cKDTree
tree = cKDTree(P)
d, i = tree.query(Q, k=1)                   # nearest for every row of Q
pairs = tree.query_pairs(r=1e-4)            # all pairs closer than r: duplicates
groups = tree.query_ball_point(Q, r=0.05)
```

`cKDTree.query_pairs` is the fastest way to find duplicate vertices in an exported file.

### 9.4 BVH in Blender

```python
from mathutils.bvhtree import BVHTree
dg = bpy.context.evaluated_depsgraph_get()
tree = BVHTree.FromObject(obj, dg)                # local space
tree = BVHTree.FromBMesh(bm)                      # bmesh space
tree = BVHTree.FromPolygons(verts, polys, all_triangles=False, epsilon=0.0)
tree.ray_cast(origin, direction, distance)
tree.find_nearest(point, distance)
tree.find_nearest_range(point, distance)
tree.overlap(other_tree)                          # list of (index_self, index_other)
```

To test two objects against each other with `overlap`, build both trees in the **same** space:
`FromPolygons` with world-space vertices of each object, or transform one into the other's local space.

### 9.5 Uniform hash grid

Write it when you need neighbour queries on points with a known radius and no library is available
(for example scatter rejection inside Blender with millions of candidates). Cell size = query radius;
check the 27 neighbouring cells. Keep it under 30 lines and test it against a brute-force check on 200
random points.

---

## 10. Bounding volumes: AABB, OBB, sphere, capsule, cylinder

### 10.1 Choosing a bounding volume

| Shape of the asset | Best simple collider / bound |
|---|---|
| Crate, cabinet, wall piece | box (OBB, often axis-aligned after transforms are applied) |
| Barrel, pillar, can, log | cylinder or capsule |
| Character limb, sword blade, pole | capsule |
| Rock, ball, round bush | sphere or convex hull |
| Irregular but convex-ish | convex hull |
| Concave (chair, arch, doorway) | several convex pieces (section 24) |

### 10.2 Computing them

| Volume | Algorithm | Call |
|---|---|---|
| AABB (world) | min/max of world-space vertices | numpy `P.min(0)`, `P.max(0)` |
| AABB (local, Blender) | `obj.bound_box` | 8 corners, local |
| OBB, fast | PCA of hull vertices (covariance eigenvectors) | numpy `np.linalg.eigh(np.cov(P.T))` |
| OBB, minimal volume | rotating calipers / O'Rourke | `trimesh.bounds.oriented_bounds(mesh)` (installed) |
| 2D minimal rectangle (footprint) | rotating calipers on 2D hull | `mathutils.geometry.box_fit_2d(points_2d)` -> angle |
| Bounding sphere, fast | Ritter's algorithm | own 15 lines |
| Bounding sphere, minimal | Welzl's algorithm | `trimesh.nsphere.minimum_nsphere(points)` |
| Minimal cylinder | search over axis directions | `trimesh.bounds.minimum_cylinder(mesh)` |
| Capsule | PCA main axis + max radial distance | own code |
| k-DOP | min/max along k fixed directions | numpy, `P @ dirs.T` |

PCA-based OBBs can be up to about 2x larger than the minimal one for symmetric shapes (a cube gives an
arbitrary eigenbasis). Use `oriented_bounds` when the box will become a collider.

```python
import numpy as np
def pca_obb(P):
    c = P.mean(0)
    _, vecs = np.linalg.eigh(np.cov((P - c).T))   # columns are axes
    L = (P - c) @ vecs
    lo, hi = L.min(0), L.max(0)
    center = c + vecs @ ((lo + hi) / 2)
    return center, vecs, (hi - lo)               # centre, axes, full extents
```

### 10.3 `obj.dimensions` is not the world AABB

`obj.dimensions` is the local bounding box scaled by object scale. For a rotated object, compute the world
AABB from `matrix_world @ v.co` for every vertex (or the 8 `bound_box` corners for a fast upper bound).

---

## 11. Convex hulls

| Situation | Use |
|---|---|
| Hull of a mesh inside Blender, result as geometry | `bmesh.ops.convex_hull(bm, input=bm.verts)` |
| Hull outside Blender | `trimesh` `mesh.convex_hull` or `scipy.spatial.ConvexHull(P)` (Qhull) |
| 2D hull (footprint, silhouette) | `mathutils.geometry.convex_hull_2d(points)` (indices) or `scipy.spatial.ConvexHull` |
| Hull with a face budget (collider) | hull, then decimate the hull, then re-hull (section 24.2) |
| Is the mesh convex? | `mesh.volume` vs `mesh.convex_hull.volume`: ratio > 0.99 means convex |
| Convexity defect / concavity measure | `1 - volume / hull_volume` |
| Point set too large for hull (scan) | hull of a random 10 % sample, then verify all points inside with plane tests |

`bmesh.ops.convex_hull` returns a dict with `geom`, `geom_interior`, `geom_unused` and `geom_holes`; delete
`geom_interior` and `geom_unused` to keep only the hull:

```python
import bmesh
bm = bmesh.new(); bm.from_mesh(obj.data)
res = bmesh.ops.convex_hull(bm, input=bm.verts, use_existing_faces=False)
bmesh.ops.delete(bm, geom=list(set(res['geom_interior']) | set(res['geom_unused'])), context='VERTS')
```

Qhull merges coplanar facets into triangles; `ConvexHull(P).simplices` are triangles, `.equations` are the
face planes `(nx, ny, nz, d)` with `n . x + d <= 0` inside. Use `.equations` for fast inside tests.

Hull algorithms: Quickhull (what Qhull and Blender use) is expected O(n log n). Do not write your own; the
degenerate cases (coplanar points, duplicates) are where hand-written hulls fail.

---

## 12. Polygons and triangulation

### 12.1 2D polygon basics

| Question | Algorithm |
|---|---|
| Area and orientation (CCW positive) | shoelace formula: `0.5 * sum(x_i y_{i+1} - x_{i+1} y_i)` |
| Centroid | shoelace-weighted centroid |
| Point in polygon | winding number (handles self-overlap) or even-odd ray crossing |
| Is polygon convex? | all consecutive 2D cross products have the same sign |
| Is polygon simple (no self-crossing)? | segment pair tests (Bentley-Ottmann for many edges) |
| Offset / inset a polygon | `shapely` `polygon.buffer(-d, join_style='mitre')` (system Python); in Blender: `bmesh.ops.inset_region` |
| Polygon boolean (2D) | `shapely` `union` / `difference` / `intersection` (system Python) |

```python
import numpy as np
def polygon_area_signed(xy):          # (n, 2), closed implicitly
    x, y = xy[:, 0], xy[:, 1]
    return 0.5 * (np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
```

Outside Blender, `shapely` (installed) does area, centroid, point-in-polygon and validity
(`Polygon(xy).area`, `.centroid`, `.contains(Point(p))`, `.is_valid`); use the numpy version inside Blender.

### 12.2 Triangulating polygons

| Situation | Use |
|---|---|
| Simple polygon, maybe concave, no holes | ear clipping: `mathutils.geometry.tessellate_polygon([pts])` |
| Polygon with holes | `tessellate_polygon([outer, hole1, hole2])` (handles nested loops) |
| Need good triangle shapes, constrained edges | constrained Delaunay: `mathutils.geometry.delaunay_2d_cdt(...)` |
| Point cloud to 2D mesh (terrain heightfield) | Delaunay: `scipy.spatial.Delaunay(xy)` or `delaunay_2d_cdt` with no edges |
| Faces of an existing mesh to triangles for export | `bmesh.ops.triangulate(bm, faces=bm.faces, quad_method='BEAUTY', ngon_method='BEAUTY')` |
| Improve triangle shapes on a flat region | `bmesh.ops.beautify_fill` (edge flips toward Delaunay) |
| Fill a hole in a mesh | `bmesh.ops.holes_fill` or `bmesh.ops.contextual_create` / `grid_fill` for quads |

`delaunay_2d_cdt(vert_coords, edges, faces, output_type, epsilon, need_ids=True)` returns new vertices,
edges and faces plus maps back to the input. Read `help(mathutils.geometry.delaunay_2d_cdt)` for the
`output_type` values before using it (they select full hull vs inside-only output).

Quad triangulation choice matters for low-poly flat-shaded assets: the split diagonal changes the
silhouette of a non-planar quad. Use `BEAUTY` by default; use `FIXED` when two LODs or two halves must
triangulate identically.

### 12.3 Delaunay, Voronoi and their uses

| Use | Structure |
|---|---|
| Terrain mesh from height samples | 2D Delaunay of xy |
| Shatter / fracture pieces | 3D Voronoi cells (`scipy.spatial.Voronoi`), each cell clipped to the mesh by boolean |
| Even stone / tile patterns on a wall | 2D Voronoi of Poisson disk points (section 18.3), cells inset |
| Nearest-socket regions | Voronoi of socket positions (or just a KD-tree) |
| Natural neighbour interpolation | Delaunay |

Voronoi cells for fracture: clip every cell with the asset's bounding box first (unbounded cells have
vertices at infinity, index `-1` in `scipy`), build each cell as a convex hull of its vertices, then
intersect with the mesh using the Boolean modifier.

---

## 13. Mesh topology and validation

### 13.1 What to check and how

| Property | Meaning | Blender (`bmesh`) | trimesh |
|---|---|---|---|
| Manifold edges | every edge has exactly 2 faces | `e.is_manifold` | `mesh.is_watertight` (implies) |
| Boundary edges | 1 face; open holes | `e.is_boundary` | `trimesh.grouping.group_rows(mesh.edges_sorted, require_count=1)` |
| Non-manifold edges | 3+ faces | `len(e.link_faces) > 2` | |
| Non-manifold vertices | bow-tie (two fans meet at a vertex) | `not v.is_manifold` | |
| Wire edges | 0 faces | `e.is_wire` | |
| Loose vertices | no edges | `not v.link_edges` | `mesh.referenced_vertices` |
| Watertight | closed, manifold | all edges manifold | `mesh.is_watertight` |
| Consistent winding | neighbour faces wind opposite on the shared edge | `e.is_contiguous` | `mesh.is_winding_consistent` |
| Outward normals | positive signed volume | section 17 | `mesh.is_volume` |
| Degenerate faces | area ~ 0 | `f.calc_area() < eps` | `mesh.nondegenerate_faces()` (mask) |
| Duplicate faces | same vertex set | sort vertex indices, group | `mesh.unique_faces()` (mask) |
| Duplicate vertices | same position, different index | `bmesh.ops.find_doubles` | `cKDTree.query_pairs` |
| Connected pieces | islands | flood fill over `link_edges` | `mesh.split()` / `mesh.body_count` |
| Genus | number of handles | `chi = V - E + F = 2 - 2g` per closed piece | `mesh.euler_number` |
| Non-planar n-gons | face vertices off the face plane | distance to plane > tol | |
| Concave n-gons | may triangulate badly | 2D convexity in face plane | |
| Zero-length edges | | `e.calc_length() < eps` | `mesh.edges_unique_length` |
| Sliver triangles | very thin, bad for shading and baking | aspect ratio (13.3) | |

### 13.2 Euler characteristic as a sanity check

For a single closed manifold piece: `V - E + F = 2 - 2g`. A crate (no handles) must give 2. A mug with one
handle gives 0. If a closed prop that should have no holes gives something else, there is a hidden
non-manifold region or an extra handle from overlapping parts welded together.

### 13.3 Triangle quality

| Measure | Formula | Bad when |
|---|---|---|
| Aspect ratio | longest edge / shortest altitude | > 20 |
| Minimum angle | smallest interior angle | < 5 degrees |
| Radius ratio | `2 * r_in / r_circ` (1 for equilateral) | < 0.1 |

Slivers are acceptable in flat-shaded low-poly regions that are coplanar with neighbours (they never shade
differently), but they hurt lightmaps, normal map bakes and physics. Report them; fix with
`bmesh.ops.beautify_fill` on coplanar regions or `dissolve_degenerate`.

### 13.4 Connected components

```python
import bmesh
def islands(bm):
    seen, out = set(), []
    for v in bm.verts:
        if v in seen: continue
        stack, comp = [v], []
        seen.add(v)
        while stack:
            x = stack.pop(); comp.append(x)
            for e in x.link_edges:
                o = e.other_vert(x)
                if o not in seen:
                    seen.add(o); stack.append(o)
        out.append(comp)
    return out
```

Outside Blender use `mesh.split(only_watertight=False)` or
`trimesh.graph.connected_components(mesh.face_adjacency, nodes=...)`.

Use component counts to catch: a prop that should be one piece but is two, floating parts (section 28.1),
and stray single triangles left by a boolean.

---

## 14. Mesh repair

Order matters. Do it in this order and re-validate after each step:

1. Remove loose vertices and wire edges (unless they are intended, such as guide edges).
2. Merge duplicate vertices: `bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)`.
3. Dissolve degenerate geometry: `bmesh.ops.dissolve_degenerate(bm, dist=1e-6, edges=bm.edges)`.
4. Delete duplicate faces.
5. Fix winding and normals: `bmesh.ops.recalc_face_normals(bm, faces=bm.faces)`.
6. Fill holes if the asset must be closed: `bmesh.ops.holes_fill(bm, edges=boundary_edges, sides=0)`.
7. Re-check manifoldness. Non-manifold edges left now need manual decisions (split or delete faces).

| Problem | Fix | Note |
|---|---|---|
| Open seams between parts that should be welded | `remove_doubles` with a slightly larger `dist` on the seam vertices only | never on the whole mesh with a large distance |
| Flipped faces | `recalc_face_normals` | needs consistent connectivity; separate pieces are handled per piece |
| Inverted whole mesh (negative volume) | `bmesh.ops.reverse_faces(bm, faces=bm.faces)` | after a negative-scale transform apply |
| Bow-tie vertex | `bmesh.utils.vert_separate(v, v.link_edges)` or split the fans | |
| Small holes | `holes_fill` with `sides` limit (e.g. 8) | big holes need modelling, not filling |
| T-junctions (vertex on another face's edge) | split the long edge at the vertex (`bmesh.utils.edge_split`) then merge | causes cracks in rendering |
| Interior faces (inside a closed volume) | ray parity from face centroid, or voxel remesh | common after joining overlapping parts |
| Messy boolean result | `dissolve_limit` on coplanar faces, then `remove_doubles` | |
| Hopeless topology (scan, kitbash soup) | `Remesh` modifier mode `VOXEL`, then decimate | loses sharp low-poly style; last resort |

Outside Blender, `trimesh` repairs that work now: `mesh.merge_vertices()`, `mesh.update_faces(mask)`,
`mesh.remove_unreferenced_vertices()`, `trimesh.repair.fix_normals(mesh)`,
`trimesh.repair.fix_winding`, `trimesh.repair.fix_inversion`, `trimesh.repair.fill_holes(mesh)`. Use them
for checking an export, not for producing the asset: the fix belongs in the Blender recipe.

---

## 15. Booleans and CSG

### 15.1 Which solver

| Situation | Solver |
|---|---|
| Both meshes watertight and manifold (normal for primitive-built props) | `MANIFOLD`: fastest, robust, needs closed manifold input |
| Input has holes, non-manifold edges or coplanar faces | `EXACT`: slower, handles self-intersection and coplanar input (option `use_self`, `use_hole_tolerant`) |
| Speed matters, input is simple, result is checked anyway | `FLOAT` |
| Outside Blender | do it in Blender; `trimesh.boolean` would spawn Blender itself (`manifold3d` is not installed) |

```python
mod = obj.modifiers.new("cut", 'BOOLEAN')
mod.operation = 'DIFFERENCE'               # 'INTERSECT', 'UNION', 'DIFFERENCE'
try:
    mod.solver = 'MANIFOLD'
except TypeError as e:                     # message lists valid solvers on other Blender versions
    mod.solver = 'EXACT'
mod.object = cutter
```

### 15.2 Avoiding boolean failures

- Avoid exactly coplanar faces between the operands. Move the cutter by `1e-4` m or scale it by 1.001
  along the cutting direction so faces cross cleanly.
- Make cutters watertight and with outward normals.
- Avoid edges of the cutter lying exactly on edges of the target.
- After the boolean: `remove_doubles`, `dissolve_limit` (angle 0.1 degree) on the new faces, then
  validate (section 13). Booleans often leave n-gons with collinear vertices and slivers.
- For many cuts (a row of windows), union the cutters first, then one difference.

### 15.3 When not to use a boolean

- Low-poly kit pieces that only need to touch: leave them as separate overlapping parts. Game engines
  render overlapping parts fine; booleans add triangles.
- Panels, grooves and rivets: inset and extrude (`bmesh.ops.inset_region`, `extrude_face_region`) is
  cleaner and cheaper than cutting.
- Holes through a thin plate in a low-poly style: model the hole with an n-gon ring and bridge
  (`bmesh.ops.bridge_loops`).

---

## 16. Plane cuts, sections and slicing

| Need | Use |
|---|---|
| Cut a mesh with a plane, keep one side (Blender) | `bmesh.ops.bisect_plane(bm, geom=..., plane_co, plane_no, clear_outer=True)`, then fill the cut with `holes_fill` or `contextual_create` |
| Mirror half-model workflow | cut at `x = 0` with `bisect_plane`, then `bmesh.ops.symmetrize` or a Mirror modifier |
| Cross-section outline (system Python) | `mesh.section(plane_origin=..., plane_normal=...)` -> `Path3D` |
| Many parallel sections (profile, contour) | `mesh.section_multiplane(plane_origin, plane_normal, heights)` |
| Raw segment soup, no path building | `trimesh.intersections.mesh_plane(mesh, plane_normal, plane_origin)` |
| Section area | `path.to_2D()[0].area` (shapely) |
| Slice, keep one side, open (system Python) | `mesh.slice_plane(plane_origin, plane_normal)` |
| Slice and cap (closed result) | do it in Blender; `slice_plane(..., cap=True)` needs `mapbox_earcut` or `triangle` (*not installed*) |
| Split an asset into chunks for streaming / destruction | repeated `bisect_plane` along a grid, fill caps, separate by islands |

Argument order trap: `mesh.section(plane_normal, plane_origin)` takes the normal first. Pass keywords.

Uses in this pipeline:

- Measure a cross-section width at a given height (a sword grip diameter, a column at mid-height) and
  compare with the brief.
- Compare profiles of a lathe asset against the reference profile.
- Verify that a cut for a modular kit piece is exactly at the grid line (section area > 0 at the grid,
  no geometry beyond it).

---

## 17. Measurement: area, volume, centroid, inertia

### 17.1 Formulas (divergence theorem)

For a closed, consistently outward-wound triangle mesh:

- Surface area: `sum 0.5 * |(b - a) x (c - a)|`
- Volume: `sum a . (b x c) / 6` (signed; negative means inverted normals)
- Volume centroid: `sum (a + b + c) / 4 * vol_i / V` with `vol_i = a . (b x c) / 6`
- Surface centroid: area-weighted mean of triangle centroids
- Vertex mean: **not** a centroid; biased toward dense regions. Do not use it for pivots or balance.

```python
import numpy as np
def mesh_measures(V, F):              # V: (n, 3) float64, F: (m, 3) int triangles
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    cr = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(cr, axis=1).sum()
    vol_i = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6.0
    vol = vol_i.sum()
    centroid = ((a + b + c) / 4.0 * vol_i[:, None]).sum(0) / vol
    return area, vol, centroid
```

Self-test: a unit cube gives area 6, volume 1, centroid at its centre.

### 17.2 Getting triangles out of Blender fast

```python
import numpy as np
me = obj.evaluated_get(dg).to_mesh()
me.calc_loop_triangles()
V = np.empty(len(me.vertices) * 3, dtype=np.float32); me.vertices.foreach_get("co", V)
F = np.empty(len(me.loop_triangles) * 3, dtype=np.int32); me.loop_triangles.foreach_get("vertices", F)
V = V.reshape(-1, 3).astype(np.float64); F = F.reshape(-1, 3)
obj.evaluated_get(dg).to_mesh_clear()
```

Apply `matrix_world` to `V` when you need world units (section 4.2).

### 17.3 Mass properties for physics

| Need | Use |
|---|---|
| Centre of mass (uniform density) | volume centroid (17.1); `trimesh` `mesh.center_mass` |
| Inertia tensor | `mesh.moment_inertia` (trimesh) with `mesh.density` set |
| Principal axes | `mesh.principal_inertia_vectors` |
| Mass | volume times density (wood ~ 600, steel ~ 7850, stone ~ 2500 kg/m^3) |

Use centre of mass to check that a standing prop does not tip: project the centre of mass onto the ground
and test it is inside the 2D convex hull of the ground contact points (section 28.4).

### 17.4 Area-based measures for game budgets

- Texel density (section 23) needs world surface area per UV island.
- Screen coverage estimates for LOD thresholds use the bounding sphere radius, not the triangle count.

---

## 18. Surface sampling and point distribution

| Need | Algorithm | Call |
|---|---|---|
| Uniform random points on a surface | area-weighted triangle choice + uniform barycentric (`sqrt` trick) | `trimesh.sample.sample_surface(mesh, n)` |
| Evenly spaced points on a surface (blue noise) | Poisson disk via dart throwing + rejection | `trimesh.sample.sample_surface_even(mesh, n, radius)` |
| Even points on a 2D region | Bridson's Poisson disk (O(n)) | own code, ~40 lines, with a grid (9.5) |
| Points spread on a sphere (view directions) | Fibonacci (golden spiral) lattice | 18.4 |
| Points on a curve, equal spacing | arc-length parameterization | section 19.3 |
| Low-discrepancy sampling in a box | Halton / Sobol | `scipy.stats.qmc.Sobol`, `Halton` |
| Weighted scatter (by slope, by vertex group) | sample uniformly, then accept with probability = weight | |
| Scatter inside Blender at scale | Geometry Nodes `Distribute Points on Faces` (mode Poisson Disk) | keep it in a node group built by script |

### 18.1 Uniform point in a triangle

```python
import numpy as np
def sample_triangle(a, b, c, n, rng=np.random.default_rng(0)):
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    return (1 - s)[:, None] * a + (s * (1 - r2))[:, None] * b + (s * r2)[:, None] * c
```

Uniform `(u, v)` with `u + v <= 1` rejection also works; the `sqrt` form never rejects.

### 18.2 Seeds

Every random process in a recipe takes a seed so rebuilds are identical. Use `np.random.default_rng(seed)`
or `random.Random(seed)`; never the global random state.

### 18.3 Poisson disk (Bridson) in 2D

Use for: scattering rocks, trees, rivets, bricks without overlaps and without a visible grid. Minimum
distance `r`; background grid cell `r / sqrt(2)`; `k = 30` candidates per active point. Test: no two output
points closer than `r` (check with `cKDTree.query_pairs(r * 0.999)` being empty).

### 18.4 Fibonacci sphere for view directions

```python
import numpy as np
def fibonacci_sphere(n):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    theta = np.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], 1)
```

Use for: visibility checks from many directions, ambient occlusion rays, camera positions for turntable
inspection beyond the 8 fixed views.

---

## 19. Curves: Bezier, splines, arc length, frames

### 19.1 Which curve

| Need | Curve type |
|---|---|
| Authored smooth shape with handles (pipes, cables, handles of tools) | cubic Bezier |
| Smooth path through given points (no handles) | Catmull-Rom (centripetal, alpha 0.5, avoids loops and cusps) |
| Exact circles and conics | NURBS or explicit arcs |
| Smooth but not passing through points | B-spline |
| Piecewise straight (low-poly) | polyline; the low-poly style usually wants this after sampling |

Centripetal Catmull-Rom is the safe default for "smooth line through these points". Uniform Catmull-Rom
overshoots and can self-intersect on uneven spacing.

### 19.2 Evaluating Bezier curves in Blender

```python
from mathutils.geometry import interpolate_bezier
pts = interpolate_bezier(knot1, handle1, handle2, knot2, resolution)   # list of Vectors, ends included
```

For a `bpy` curve object, convert to mesh (`obj.evaluated_get(dg).to_mesh()`) to get the sampled points at
the curve's resolution.

### 19.3 Arc-length parameterization

Equal parameter steps are not equal distance steps. For evenly spaced rungs on a ladder, links on a chain or
planks on a rope bridge:

1. Sample the curve densely (e.g. 200 points per segment).
2. Cumulative segment lengths `s_i`.
3. For each target distance, binary search (`np.searchsorted`) and linear interpolate.

```python
import numpy as np
def resample_by_length(P, n):         # P: dense polyline (m, 3), returns n points evenly spaced
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    t = np.linspace(0, s[-1], n)
    return np.stack([np.interp(t, s, P[:, k]) for k in range(3)], 1)
```

### 19.4 Frames along a curve (for sweeps)

| Frame | Behaviour | Use |
|---|---|---|
| Frenet-Serret | defined by curvature; flips at inflection points, undefined on straight parts | almost never for modelling |
| Parallel transport (rotation-minimizing, double reflection method of Wang et al. 2008) | no twist, stable on straight parts | default for pipes, cables, sweeps |
| Fixed up vector | twist-free while the curve stays away from vertical | roads, rails, fences on mostly flat ground |
| Parallel transport + twist correction | closes a loop without a seam | closed rings, torus-like sweeps |

Double reflection frame step (Wang et al.):

```python
import numpy as np
def rmf(P, T, r0):                    # points, unit tangents, initial normal (perp to T[0])
    R = [r0]
    for i in range(len(P) - 1):
        v1 = P[i + 1] - P[i]; c1 = v1 @ v1
        rL = R[-1] - (2 / c1) * (v1 @ R[-1]) * v1
        tL = T[i] - (2 / c1) * (v1 @ T[i]) * v1
        v2 = T[i + 1] - tL; c2 = v2 @ v2
        R.append(rL - (2 / c2) * (v2 @ rL) * v2 if c2 > 1e-12 else rL)
    return np.array(R)                # binormal = cross(T, R)
```

LPM's `sweep` already builds the profile along a path; check its frame mode before adding your own.

### 19.5 Curve offset and thickness

Offsetting a curve by a constant distance in its plane fails where the radius of curvature is smaller than
the offset (cusps, self-intersection). Check `min radius of curvature > offset` (curvature
`|P' x P''| / |P'|^3`) before sweeping a thick profile along a tight curve; otherwise the tube folds
through itself.

---

## 20. Curvature and surface analysis

| Need | Measure | Call |
|---|---|---|
| Sharp edges for flat-shaded low poly | dihedral angle between adjacent faces | `bmesh` `e.calc_face_angle()`; `trimesh` `mesh.face_adjacency_angles` |
| Signed edge convexity (ridge vs valley) | `e.calc_face_angle_signed()` | positive = convex |
| Flat regions (facets) | group coplanar adjacent faces | `trimesh` `mesh.facets`; `bmesh.ops.dissolve_limit` to merge them |
| Gaussian curvature per vertex | angle defect `2*pi - sum(angles)` | `trimesh.curvature.discrete_gaussian_curvature_measure(mesh, points, radius)` |
| Mean curvature | cotangent Laplacian | `trimesh.curvature.discrete_mean_curvature_measure(mesh, points, radius)`; own cotan code inside Blender |
| Cavity / edge wear mask | vertex convexity from neighbour normals | Blender `Dirty Vertex Colors` operator, or angle defect |
| Developability (can it unwrap without stretch?) | Gaussian curvature ~ 0 | |
| Detect cylindrical / planar parts | fit primitives (RANSAC) to face groups | own code with numpy |

### 20.1 Crease detection for low-poly shading

Edges with dihedral angle above the threshold (default 30 degrees for low-poly props; 60 for rounder
organic forms) get marked sharp. Use the same angle for the Smooth by Angle modifier and for the
validator so they agree.

```python
import math
sharp = [e for e in bm.edges if e.is_manifold and e.calc_face_angle(0.0) > math.radians(30)]
```

### 20.2 Primitive fitting (RANSAC)

When a reference scan or a messy import must become clean low-poly parts, fit planes, cylinders and
spheres with RANSAC:

1. Pick a minimal sample (3 points for a plane).
2. Fit; count inliers within `tol` (e.g. 2 mm) whose normals also agree (dot > 0.95).
3. Keep the best; remove its inliers; repeat until few points remain.
4. Refine each fit by least squares on its inliers (plane: SVD of centred points; smallest singular vector
   is the normal).

Least-squares plane:

```python
import numpy as np
def fit_plane(P):
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c)
    return c, vt[-1]                  # point on plane, unit normal
```

---

## 21. Normals and shading

| Situation | Approach |
|---|---|
| Flat-shaded low poly (pipeline default) | all faces flat (`shade_flat`), no custom normals |
| Low poly with some smooth parts | Smooth by Angle (modifier / node group in Blender 4.1+) at a fixed angle, plus marked sharp edges |
| Hard-surface with bevels | weighted normals (Weighted Normal modifier, mode face area) so large flat faces stay flat |
| Foliage cards | normals transferred from a sphere/hemisphere proxy (Data Transfer modifier) |
| Normals after mirror / negative scale | recalc outside |
| Normals for an export check | compare exported vertex normals with face normals: dot < 0 means flipped |

Rules:

- Face winding defines the face normal. Fix winding (section 14) before touching custom normals.
- Recalculate outside (`bmesh.ops.recalc_face_normals`) relies on connectivity. For separate shells it
  works per shell; for open shells (a single plane) it cannot know "outside", so check against the
  intended direction (for example the plane's normal must point up: `n.z > 0`).
- Outward check for a closed piece: signed volume > 0 (section 17.1).
- Do not export custom split normals for a flat-shaded asset: they add vertex splits for nothing.
- Vertex count after export = number of unique (position, normal, UV) combinations, not Blender's vertex
  count. A flat-shaded cube is 24 vertices in the engine. Budget with that in mind.

---

## 22. Decimation, LOD and simplification

### 22.1 Which reduction

| Asset and goal | Method |
|---|---|
| Organic or scanned mesh, reduce to N triangles | Quadric error metrics (Garland-Heckbert): Decimate modifier `COLLAPSE` |
| Subdivided mesh back to its cage | Decimate `UNSUBDIV` |
| Flat-shaded low poly with coplanar faces | Decimate `DISSOLVE` (planar, angle limit 1-5 degrees) or `bmesh.ops.dissolve_limit` |
| Keep UV seams and sharp edges | `COLLAPSE` with `use_symmetry` / delimit options; protect seams via vertex group weights |
| Hard-surface far LOD | rebuild a simpler version from the recipe at lower facet counts (best result) |
| Very far LOD / impostor | billboard or octahedral impostor rendered from the asset |
| Outside Blender | `simplify_quadric_decimation` needs `fast_simplification` (*not installed*); do it in Blender |

For LPM / GameAssetTools assets the best LOD is usually the recipe rebuilt with lower segment counts
(`lathe` sides 12 -> 8 -> 6), because quadric decimation of an already low-poly asset damages the
silhouette. Use decimation only for organic shapes.

### 22.2 LOD targets and error checks

| LOD | Typical triangle ratio | Max surface deviation (Hausdorff) |
|---|---|---|
| LOD0 | 100 % | 0 |
| LOD1 | 50 % | ~ 0.5 % of bbox diagonal |
| LOD2 | 25 % | ~ 1.5 % of bbox diagonal |
| LOD3 | 10 % or impostor | ~ 4 % of bbox diagonal |

Check each LOD with:

- Triangle count vs target (`mesh_stats`).
- Symmetric Hausdorff distance to LOD0 (section 6.3), reported in mm.
- Silhouette IoU against LOD0 from the 8 views (section 27); keep it above about 0.97 for LOD1.
- Same pivot and same bounding box within tolerance (LOD pops otherwise).

### 22.3 Screen-size switching

Projected size `~ radius / (distance * tan(fov / 2))`. Choose LOD distances so that the Hausdorff error
of each LOD projects to under 1 pixel at the switch distance: `distance >= error * screen_height /
(2 * tan(fov / 2))`.

---

## 23. UVs: unwrapping checks, texel density, packing

### 23.1 Which unwrap

| Asset | Unwrap |
|---|---|
| Flat-shaded low poly with a palette texture | per-face or per-part UVs collapsed into palette swatches (LPM style); no stretch concern |
| Boxy hard-surface | Smart UV Project (angle ~66 degrees) or cube projection, then pack |
| Cylindrical parts | cylinder projection or seams along a hidden line, then unwrap |
| Organic | seams + angle-based unwrap (`ANGLE_BASED`) or conformal (`CONFORMAL`, LSCM); in 4.3+ also `MINIMUM_STRETCH` (read the enum first) |
| Lightmap UV2 | non-overlapping, padding >= 2 texels at lightmap resolution; `Lightmap Pack` or Smart UV with margin |

### 23.2 Measurements

| Check | Algorithm |
|---|---|
| Overlapping UVs | rasterize UV triangles into a grid and count, or BVH on UV triangles in 2D (`geometry.intersect_tri_tri_2d` for candidate pairs) |
| Flipped UV triangles | signed 2D area < 0 in UV space |
| Stretch per triangle | singular values of the 2x2 Jacobian from 3D triangle (in its own plane) to UV; ratio `s_max / s_min` |
| Area distortion | `uv_area / world_area` per triangle vs the island average |
| Texel density (px/m) | `sqrt(uv_area * tex_w * tex_h / world_area)` per island |
| UV bounds | all UVs in `[0, 1]` unless the material tiles on purpose |
| Island padding | minimum 2D distance between islands >= padding px / texture size |

Texel density per island:

```python
import numpy as np
def texel_density(uv_tris, xyz_tris, tex_px):           # (m,3,2), (m,3,3)
    e1, e2 = uv_tris[:, 1] - uv_tris[:, 0], uv_tris[:, 2] - uv_tris[:, 0]
    uv_a = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]).sum()   # numpy 2: no 2D np.cross
    w_a = 0.5 * np.linalg.norm(np.cross(xyz_tris[:, 1] - xyz_tris[:, 0],
                                        xyz_tris[:, 2] - xyz_tris[:, 0]), axis=1).sum()
    return tex_px * np.sqrt(uv_a / w_a)                   # px per metre
```

Pipeline targets usually live in `game_style.json` or the budgets reference; when none is set, first-person
props often use 512-1024 px/m and environment props 256-512 px/m.

### 23.3 Packing

- Blender's `Pack Islands` (with rotation, margin method `FRACTION` or `ADD`) is the default.
- `mathutils.geometry.box_pack_2d(boxes)` packs axis-aligned rectangles (atlas of trim sheets, sprite
  sheets) and returns the total width and height; the list is updated in place with positions.
- For a palette-swatch workflow, snapping UVs to swatch centres is not packing: write the UVs directly.

---

## 24. Collision meshes and convex decomposition

### 24.1 Choosing collision geometry

| Gameplay need | Collider |
|---|---|
| Static prop, player bumps into it | 1 box / capsule / cylinder, or a few |
| Physics object that rolls or tumbles | convex hull (max 255 vertices in PhysX/Unity; keep well under, ~32-64) |
| Concave static object (arch, table you walk under) | several convex pieces, or a simplified triangle mesh collider (static only) |
| Precise bullet hits on a character | capsules per bone |
| Trigger volume | box or sphere |

Engines treat mesh colliders on moving bodies as convex (Unity) or forbid them; only static colliders can
be concave triangle meshes.

### 24.2 Building a convex collider with a vertex budget

1. Convex hull of the render mesh (section 11).
2. If too many vertices: Decimate `COLLAPSE` on the hull to the budget.
3. Hull again (decimation can make it slightly concave).
4. Check it encloses the render mesh: every render vertex has signed distance <= `+tol` to the hull planes
   (hull `equations`, section 11). A collider that is a few mm small is fine for most props; say so in the
   report.
5. Name and place by convention: `UCX_<Name>_##` for Unreal; the `COLLISION` collection for the pipeline
   validators.

### 24.3 Convex decomposition

| Option | Status here |
|---|---|
| V-HACD (`trimesh` `convex_decomposition`, needs `vhacdx`) | *not installed* |
| CoACD (better on concave parts) | *not installed* |
| Manual: split the mesh into parts the recipe already has, hull each part | always available, preferred for kit-built assets |
| Approximate: voxelize, merge voxels into boxes (greedy meshing) | own code; good for architecture |

For assets built from primitives (LPM, GameAssetTools), the recipe already knows the convex parts. Hull each
part and merge hulls that overlap heavily. This beats automatic decomposition on hard-surface props.

### 24.4 Checking colliders

- Count: pieces and vertices per piece vs engine limit.
- Coverage: sample the render surface (section 18); fraction of samples within `tol` of a collider surface
  or inside a collider should be > 0.98.
- Over-coverage: collider volume / render volume (convex hull volume as proxy for open meshes); flag > 1.5.
- No collider sticks below the floor plane when the prop sits on it.

---

## 25. Placement, snapping and scattering

| Job | Algorithm |
|---|---|
| Put a prop on the ground | translate by `-min_z` of its world AABB (flat ground) or ray down (uneven ground) |
| Align a prop to a sloped surface | ray down, take the hit normal, rotate up axis to the normal (`Vector((0,0,1)).rotation_difference(n)`), keep yaw |
| Rest a prop stably on uneven ground | three-point contact: ray from the footprint's convex-hull corners, fit a plane (20.2), align to it |
| Snap to a grid | `round(x / g) * g` per axis on the pivot, not on vertices |
| Snap modular kit pieces | sockets (empties) at connection points; match socket positions with a KD-tree, then align socket frames |
| Avoid overlaps between scattered props | Poisson disk on footprints (radius = bounding-circle radius), or BVH `overlap` check per placement |
| Place along a path | arc-length resampling (19.3) + rotation-minimizing frame (19.4) |
| Fill a region with tiles / planks | 2D grid clipped by the region polygon (point-in-polygon, 12.1), or Voronoi cells for stones |
| Wrap decals / details onto a curved surface | shrinkwrap (closest point via BVH) then offset along normal by 0.5-1 mm to avoid z-fighting |
| Stack objects (crates on crates) | sort by height; drop each by ray onto the union of placed objects' BVHs |

### 25.1 Z-fighting rule

Coplanar overlapping surfaces from different parts flicker in the engine. Any decal, panel or trim placed
on a surface sits at least 0.5 mm (props) to 2 mm (buildings) off it, or the underlying faces are removed.
Detect with BVH `overlap` plus coplanarity (normals dot > 0.999 and plane distance < 1e-4).

---

## 26. Alignment, registration and symmetry

| Need | Algorithm | Call |
|---|---|---|
| Best rigid transform between corresponding point sets | Kabsch / orthogonal Procrustes (SVD) | `trimesh.registration.procrustes(a, b)`; `scipy.spatial.transform.Rotation.align_vectors` |
| Align two meshes without correspondences | ICP (iterative closest point) | `trimesh.registration.icp(points, mesh)` or `registration.mesh_other`; inside Blender: own ICP with `KDTree` + Kabsch |
| Coarse alignment before ICP | match principal axes (PCA), try the 4 sign flips / 24 orientations, keep the best | numpy |
| Align an imported model to "standing upright" | PCA longest axis or the base's largest planar facet normal -> down | `mesh.facets`, `facets_area` |
| Detect symmetry plane | reflect across candidate planes (PCA planes, coordinate planes), measure Hausdorff | own code |
| Detect rotational symmetry (wheel, column) | `trimesh` `mesh.symmetry` (returns `radial` / `spherical` / `None`) | installed |
| Enforce mirror symmetry | `bmesh.ops.symmetrize(bm, input=..., direction='X')` or Mirror modifier | |

Kabsch with numpy, for when corresponding points are known (matching sockets, LOD vertices):

```python
import numpy as np
def kabsch(A, B):                     # find R, t with R @ a + t ~ b
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca
```

The `d` term prevents a reflection when the points are nearly planar; dropping it is the classic Kabsch
bug.

### 26.1 Symmetry check for a mirrored asset

```python
from mathutils.kdtree import KDTree
def mirror_error(verts):              # verts: list of Vector, mirror plane x = 0
    kd = KDTree(len(verts))
    for i, v in enumerate(verts): kd.insert(v, i)
    kd.balance()
    return max(kd.find((-v.x, v.y, v.z))[2] for v in verts)
```

Report the max error in mm; above the merge distance means the asset is not symmetric (or the pivot is off
centre: check the bbox centre x first).

---

## 27. 2D silhouette and image comparison

Used by blender-image-to-3d's `world_gate.py` and for LOD checks.

| Need | Algorithm |
|---|---|
| Silhouette mask from a view | orthographic render with a flat emission/holdout material, threshold alpha; or ray grid (section 8.3) |
| Compare two masks | IoU = `|A & B| / |A | B|` |
| Where do they differ? | XOR mask; report bounding boxes of XOR blobs (`scipy.ndimage.label`) |
| Boundary accuracy | Chamfer / Hausdorff distance between mask contours: `scipy.ndimage.distance_transform_edt` on the inverted masks |
| Align reference and render before comparing | match bounding boxes of the masks (scale + translate), then IoU |
| Proportions from a reference | measure mask extents per row/column (width profile), compare profiles |
| Contour extraction | `skimage.measure.find_contours` (*not installed*); `scipy.ndimage` boundary = mask XOR eroded mask |

IoU alone hides thin missing parts (an antenna is a few pixels). Combine IoU with a boundary distance:
`max contour distance < 2 % of image size` catches missing thin features.

```python
import numpy as np
from scipy import ndimage
def silhouette_scores(A, B):          # boolean masks, same size
    iou = (A & B).sum() / max((A | B).sum(), 1)
    dA = ndimage.distance_transform_edt(~A)
    dB = ndimage.distance_transform_edt(~B)
    edgeA = A & ~ndimage.binary_erosion(A)
    edgeB = B & ~ndimage.binary_erosion(B)
    hd = max(dB[edgeA].max(initial=0), dA[edgeB].max(initial=0))
    return iou, hd                    # hd in pixels
```

This needs `scipy`, so run it in system Python on rendered PNGs (read with `numpy` from Blender-saved
images, or with `imageio` / `PIL` if present; check first).

---

## 28. Game-asset geometry checks (recipes)

Each recipe: what it catches, algorithm, tolerance. blender-modeler's `check_geometry` already covers
floating parts, gaps and contacts for modelkit builds; use these recipes for files built elsewhere or for
checks it does not do.

### 28.1 Floating parts

Catches: a part that should touch the body but hangs in the air (a handle 3 mm off the mug).

1. Split into connected components (13.4) or use the recipe's part objects.
2. For each part, build a BVH of the others (world space, `FromPolygons`).
3. Distance from the part to the rest: `find_nearest` from the part's vertices and edge midpoints; min.
4. FAIL if min distance > 1 mm and the part is not on the "allowed floating" list (e.g. particles, VFX
   anchors).

### 28.2 Gaps and contacts

Catches: two parts meant to sit flush leave a visible gap or penetrate too deep.

- Gap: min distance between the two parts > 1 mm and < 20 mm means a likely unintended gap.
- Penetration: use `trimesh.collision.CollisionManager` with `return_data=True` to get contact depth, or
  sample part A's vertices and test inside part B (6.4); depth > a few mm is fine for kit-bashing but a
  problem for parts that animate (lids, doors).
- Contact area: sample A's surface, count samples within 1 mm of B; a stool leg needs > 0 contact with the
  seat.

### 28.3 Grounding

Catches: a floor prop that floats above or sinks below the ground at z = 0.

- World AABB `min_z` within `+-0.5` mm of 0.
- At least 3 non-collinear contact points within 1 mm of z = 0 for stable standing props (chair: 4 feet).

### 28.4 Stability

Catches: a prop that would tip over in physics.

- Contact points with the ground (28.3); 2D convex hull of them (11).
- Project the centre of mass (17.3) to the ground; PASS if inside the hull with margin > 5 % of hull size.

### 28.5 Pivot checks

| Asset type | Pivot rule | Check |
|---|---|---|
| Floor prop | bottom centre | origin xy = AABB centre xy (tol 1 mm), origin z = AABB min z |
| Wall prop | back centre at wall plane | origin on the back face plane |
| Door / lid | on the hinge axis | origin on the hinge edge line (`intersect_point_line`) |
| Hand-held weapon | grip | origin inside the grip part (inside test, 6.4) |
| Modular kit piece | grid corner or centre per kit rules | origin on grid (25), dimensions multiples of the grid |

### 28.6 Modular kit fit

- Dimensions are exact multiples of the grid unit (tol 0.1 mm).
- Open edges on connection faces lie exactly on the grid plane (`distance_point_to_plane` < 1e-4).
- Two neighbouring pieces placed by grid: their boundary vertices on the shared plane match one to one
  (KD-tree, `find` distance < 1e-4) so there are no cracks.

### 28.7 Interpenetration of moving parts

For assets with animated parts (wheels, doors, gun bolts):

1. Sample the animation range (e.g. 12 frames) or the hinge angles.
2. At each sample, BVH `overlap` between the moving part and the static body (world space trees).
3. FAIL on any overlap that is not on an allowed-contact list (axles in hubs).

### 28.8 Thin geometry

Catches: blades and sheets that are too thin to render without z-fighting, or that break as colliders.

- Wall thickness by inward rays (8.4); flag < 2 mm for props, < 1 cm for buildings.
- Single-sided planes are fine for foliage cards; for solid objects, flag open shells (13.1).

### 28.9 Hidden and wasted triangles

Catches: triangles the player never sees (inside other parts, under the floor).

- Triangles whose centroid is inside another part (6.4) -> hidden.
- Triangles facing straight down at z = 0 on floor props -> usually removable (bottom faces).
- Report the share of hidden triangles vs the budget; > 10 % is worth removing.

### 28.10 Dimension check vs brief

- Measure the world AABB extents (10.3) and important cross-sections (16).
- Compare each to the brief's numbers with the tolerance of section 2.1.
- Report measured vs brief vs tolerance for each, and mark inferred dimensions as inferred.

---

## 29. Performance: numpy over Python loops

| Slow | Fast |
|---|---|
| `for v in mesh.vertices: v.co` | `mesh.vertices.foreach_get("co", arr)` (17.2) |
| Setting coordinates in a loop | `mesh.vertices.foreach_set("co", arr.ravel()); mesh.update()` |
| `bpy.ops` inside loops | `bmesh` or data API; `bpy.ops` needs context and redraws |
| Distance from every point to every point | KD-tree (9) |
| Point vs every triangle | BVH (9.4) |
| Python list of `Vector` for math | `(n, 3)` numpy array; `einsum`, `cross`, broadcasting |
| Rebuilding a BVH per query | build once per mesh state, reuse |
| `obj.evaluated_get(dg).to_mesh()` per query | once, then `to_mesh_clear()` |
| Reading attributes one by one | `mesh.attributes[name].data.foreach_get("value" / "vector" / "color", arr)` |

Rough cost guide (one core, order of magnitude):

| Operation | 100k triangles |
|---|---|
| `foreach_get` coordinates | ~ 1 ms |
| Build `BVHTree.FromObject` | ~ 50 ms |
| 100k BVH ray casts | ~ 200 ms |
| Python loop over 100k `bmesh` faces with a little math | ~ 1 s |
| Same in numpy | ~ 10 ms |
| Qhull convex hull of 100k points | ~ 50 ms |

If a check takes more than a few seconds on a game prop, the algorithm is wrong (quadratic loop), not the
machine.

---

## 30. Anti-patterns

Do not:

1. Hand-write ray-triangle, point-triangle, hull or triangulation code when `mathutils.geometry`, `bmesh.ops`,
   `scipy.spatial` or `trimesh` has it (section 1).
2. Use the vertex average as a centroid, pivot or centre of mass (17.1).
3. Use `obj.dimensions` as the world size of a rotated object (10.3).
4. Mix local and world space; `BVHTree.FromObject` and `obj.ray_cast` are local (4.1).
5. Transform normals with the model matrix under non-uniform scale (4.2).
6. Compare floats with `==` or use tolerances unrelated to the asset scale (2.1).
7. Call `acos` on an unclamped dot product, or use it for tiny angles (2.4).
8. Use `cross(n, up)` to build a frame without a fallback (3.3).
9. Add Euler angles to compose rotations, or randomize all three Euler angles for a "random rotation" (5).
10. Use Frenet frames for sweeps (19.4).
11. Run booleans on coplanar operands or non-manifold input with the `MANIFOLD` solver (15.2).
12. Boolean everything: touching kit parts do not need to be merged (15.3).
13. Decimate an already low-poly recipe asset for LODs instead of rebuilding with lower counts (22.1).
14. Hardcode enum identifiers (`solver`, `decimate_type`, unwrap `method`); read
    `bl_rna.properties[...].enum_items` and assign inside `try/except TypeError`.
15. Use `bpy.ops` in loops over many objects when `bmesh` or the data API does the same (29).
16. Import `trimesh` or `scipy` in a Blender script (1).
17. Trust `mesh.section(normal, origin)` positional order; pass keywords (16).
18. Report a check as PASS without its tolerance and measured value.
19. Fix an exported file with `trimesh` repairs instead of fixing the recipe; the fix belongs at the source.
20. Use global random state; every random step takes a seed (18.2).

---

## 31. Quick lookup by situation

| Situation | Algorithm | Where | Section |
|---|---|---|---|
| "Does this part touch the body?" | BVH nearest distance between parts | Blender `BVHTree` | 28.1 |
| "Is there a gap between lid and box?" | min distance, 1-20 mm band | `BVHTree` / FCL | 28.2 |
| "Do these two parts intersect?" | BVH vs BVH overlap | `BVHTree.overlap` | 7, 9.4 |
| "How far apart are these meshes?" | GJK / BVH distance | `CollisionManager.min_distance_single` | 6.3 |
| "Is this point inside the mesh?" | ray parity, 3-direction vote | `BVHTree.ray_cast` | 6.4 |
| "Drop the prop onto the terrain" | ray down + normal align | `scene.ray_cast` | 25 |
| "What is the real centre of mass?" | divergence-theorem centroid | numpy / `center_mass` | 17 |
| "What is the volume?" | signed tetrahedron sum | numpy / `mesh.volume` | 17 |
| "Is the mesh closed and manifold?" | edge-face counts | `bmesh` / `is_watertight` | 13 |
| "Are normals pointing outward?" | signed volume > 0, recalc | `recalc_face_normals` | 21 |
| "Merge duplicate vertices" | KD-tree merge within 0.1 mm | `remove_doubles` / `cKDTree.query_pairs` | 14, 9 |
| "How many separate pieces?" | connected components | flood fill / `mesh.split` | 13.4 |
| "Make a convex collider" | Quickhull + decimate + rehull | `bmesh.ops.convex_hull` | 24.2 |
| "Make a box collider" | minimal OBB | `trimesh.bounds.oriented_bounds` | 10 |
| "Capsule for a limb" | PCA axis + max radial distance | numpy | 10.2 |
| "Collider for a concave prop" | hull per recipe part | `bmesh.ops.convex_hull` per part | 24.3 |
| "Footprint size / rotation" | 2D rotating calipers | `geometry.box_fit_2d` | 10.2 |
| "Triangulate an n-gon with holes" | ear clipping | `geometry.tessellate_polygon` | 12.2 |
| "Nice triangles inside a boundary" | constrained Delaunay | `geometry.delaunay_2d_cdt` | 12.2 |
| "Terrain from points" | 2D Delaunay | `scipy.spatial.Delaunay` | 12.3 |
| "Shatter into pieces" | 3D Voronoi + boolean | `scipy.spatial.Voronoi` + Boolean | 12.3 |
| "Cut the model in half" | plane bisect + fill | `bmesh.ops.bisect_plane` | 16 |
| "Width of the grip at 10 cm" | plane section + extents | `mesh.section` | 16 |
| "Mirror the model" | bisect + symmetrize | `bmesh.ops.symmetrize` | 26 |
| "Is it symmetric?" | reflect + KD-tree max error | `KDTree` | 26.1 |
| "Align scan to model" | PCA coarse + ICP + Kabsch | numpy + `cKDTree` | 26 |
| "Sweep a pipe along a curve" | rotation-minimizing frame | double reflection | 19.4 |
| "Evenly spaced chain links" | arc-length resampling | numpy `interp` | 19.3 |
| "Smooth path through points" | centripetal Catmull-Rom | own / Bezier handles | 19.1 |
| "Scatter rocks without overlap" | Poisson disk | Bridson / `sample_surface_even` | 18.3 |
| "Random points on surface" | area-weighted barycentric | `sample.sample_surface` | 18.1 |
| "Camera / view directions around the asset" | Fibonacci sphere | numpy | 18.4 |
| "Which edges should be sharp?" | dihedral angle > 30 degrees | `calc_face_angle` | 20.1 |
| "Merge coplanar faces" | limited dissolve | `bmesh.ops.dissolve_limit` | 22.1 |
| "Reduce triangles on organic mesh" | quadric error collapse | Decimate `COLLAPSE` | 22.1 |
| "How bad is this LOD?" | Hausdorff + silhouette IoU | BVH / `directed_hausdorff` | 22.2 |
| "Does the model match the reference?" | silhouette IoU + boundary distance | `scipy.ndimage` | 27 |
| "Texel density per island" | sqrt of UV area / world area | numpy | 23.2 |
| "Overlapping / flipped UVs" | signed UV area, 2D tri overlap | numpy / `intersect_tri_tri_2d` | 23.2 |
| "Pack an atlas of rectangles" | box packing | `geometry.box_pack_2d` | 23.3 |
| "Random rotation" | yaw only, or Shoemake / `Rotation.random` | `mathutils` / scipy | 5 |
| "Rotate A to point at B" | minimal-arc quaternion / track quat | `rotation_difference`, `to_track_quat` | 5 |
| "Frame from a surface normal" | Duff et al. ONB | numpy | 3.3 |
| "Angle of the door" | signed angle about hinge axis | `atan2` | 3.2 |
| "Wall too thin?" | inward ray distance | `BVHTree.ray_cast` | 8.4 |
| "Will it tip over?" | CoM inside contact hull | hull + centroid | 28.4 |
| "Is the pivot right?" | origin vs AABB / hinge line | `intersect_point_line` | 28.5 |
| "Do kit pieces line up?" | grid multiples + boundary KD match | `KDTree` | 28.6 |
| "Does the door hit the frame when it opens?" | BVH overlap over sampled angles | `BVHTree.overlap` | 28.7 |
| "Hidden triangles inside parts" | centroid inside test | BVH rays | 28.9 |
| "Fit a plane to points" | SVD least squares | numpy | 20.2 |
| "Find flat / round parts in a scan" | RANSAC primitive fit | numpy | 20.2 |
| "Polygon area / orientation" | shoelace | numpy | 12.1 |
| "Point in polygon" | winding number | own / `intersect_point_tri_2d` per triangle | 12.1 |
| "Duplicate faces" | sort indices + group | `mesh.unique_faces()` | 13.1 |
| "Holes in the mesh" | boundary edge loops | `e.is_boundary`, `holes_fill` | 13, 14 |
| "Self-intersecting mesh" | BVH self-overlap minus neighbours | `BVHTree.overlap(self)` | 7.3 |
| "Z-fighting decals" | coplanar overlap test | `BVHTree.overlap` + normals | 25.1 |
| "Too slow" | numpy, KD-tree, BVH; no `bpy.ops` loops | | 29 |

---

## References

- Christer Ericson, *Real-Time Collision Detection* (2004): closest points, SAT, GJK, BVH.
- Tomas Möller, Ben Trumbore, "Fast, Minimum Storage Ray/Triangle Intersection" (1997).
- Michael Garland, Paul Heckbert, "Surface Simplification Using Quadric Error Metrics" (1997).
- Wenping Wang et al., "Computation of Rotation Minimizing Frames" (2008): double reflection.
- Tom Duff et al., "Building an Orthonormal Basis, Revisited" (2017).
- Robert Bridson, "Fast Poisson Disk Sampling in Arbitrary Dimensions" (2007).
- Wolfgang Kabsch (1976) / orthogonal Procrustes: rigid alignment.
- Barber, Dobkin, Huhdanpaa, "The Quickhull Algorithm for Convex Hulls" (1996): Qhull.
- Emo Welzl, "Smallest Enclosing Disks (Balls and Ellipsoids)" (1991).
- Blender Python API: `mathutils.geometry`, `mathutils.bvhtree`, `mathutils.kdtree`, `bmesh.ops`.
- trimesh documentation: https://trimesh.org
