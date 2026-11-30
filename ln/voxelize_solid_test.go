package ln

import (
	"math"
	"testing"
)

// cubeMesh builds a closed, consistently-wound triangulated cube spanning
// [min, max] on every axis.
func cubeMesh(min, max float64) *Mesh {
	x0, x1 := min, max
	y0, y1 := min, max
	z0, z1 := min, max
	c := [8]Vector{
		{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
		{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1},
	}
	face := func(a, b, d, e int) []*Triangle {
		return []*Triangle{
			NewTriangle(c[a], c[b], c[d]),
			NewTriangle(c[a], c[d], c[e]),
		}
	}
	tris := make([]*Triangle, 0, 12)
	tris = append(tris, face(0, 3, 2, 1)...) // z = min
	tris = append(tris, face(4, 5, 6, 7)...) // z = max
	tris = append(tris, face(0, 1, 5, 4)...) // y = min
	tris = append(tris, face(3, 7, 6, 2)...) // y = max
	tris = append(tris, face(0, 4, 7, 3)...) // x = min
	tris = append(tris, face(1, 2, 6, 5)...) // x = max
	return NewMesh(tris)
}

// openCubeMesh returns the same cube but with one face removed, so the
// surface is no longer watertight.
func openCubeMesh(min, max float64) *Mesh {
	mesh := cubeMesh(min, max)
	return NewMesh(mesh.Triangles[2:]) // drops the two z = min triangles
}

func TestVoxelizeSolidCube27(t *testing.T) {
	mesh := cubeMesh(0, 3)
	cubes := mesh.VoxelizeSolid(Vector{}, 1, 0)
	if len(cubes) != 27 {
		t.Fatalf("expected 27 occupied voxels, got %d", len(cubes))
	}

	// Output must be unique.
	seen := make(map[Vector]bool)
	for _, c := range cubes {
		center := c.Box.Center()
		if seen[center] {
			t.Fatalf("duplicate voxel at %v", center)
		}
		seen[center] = true
	}

	// The exact middle voxel center must be occupied.
	middle := Vector{1.5, 1.5, 1.5}
	if !seen[middle] {
		t.Fatalf("center voxel %v not occupied", middle)
	}

	// Every occupied cell is a unit cube and sits on the expected grid.
	for _, c := range cubes {
		size := c.Box.Size()
		if size != (Vector{1, 1, 1}) {
			t.Fatalf("unexpected cube size %v", size)
		}
		center := c.Box.Center()
		for _, x := range center.components() {
			r := math.Mod(x, 1.0)
			if math.Abs(r-0.5) > EPS {
				t.Fatalf("voxel center %v off the grid", center)
			}
		}
	}
}

func TestVoxelizeSolidOrderDeterministic(t *testing.T) {
	mesh := cubeMesh(0, 3)
	first := mesh.VoxelizeSolid(Vector{}, 1, 0)
	second := mesh.VoxelizeSolid(Vector{}, 1, 0)
	if len(first) != len(second) {
		t.Fatalf("inconsistent result lengths: %d vs %d", len(first), len(second))
	}
	for i := range first {
		if first[i].Box != second[i].Box {
			t.Fatalf("output order/contents differ at index %d", i)
		}
	}
}

func TestVoxelizeSolidOpenMeshNotSolid(t *testing.T) {
	mesh := openCubeMesh(0, 3)
	cubes := mesh.VoxelizeSolid(Vector{}, 1, 0)
	if len(cubes) != 0 {
		t.Fatalf("open mesh reported %d solid voxels, want 0", len(cubes))
	}
}

func TestVoxelizeSolidTranslated(t *testing.T) {
	mesh := cubeMesh(0, 2)
	mesh.Transform(Translate(Vector{10, -4, 7}))
	cubes := mesh.VoxelizeSolid(Vector{10, -4, 7}, 1, 0)
	if len(cubes) != 8 {
		t.Fatalf("translated cube: expected 8 voxels, got %d", len(cubes))
	}
	want := Vector{11.5, -2.5, 8.5} // translated center of the (1,1,1) cell
	found := false
	for _, c := range cubes {
		if c.Box.Center() == want {
			found = true
		}
	}
	if !found {
		t.Fatalf("translated center voxel %v missing", want)
	}
}

func TestVoxelizeSolidGridOrigin(t *testing.T) {
	// The same cube sampled on a shifted grid must place voxel centers at
	// origin + (i+0.5)*size rather than assuming the world origin. The shift
	// is chosen so no cell center lands exactly on a cube face.
	mesh := cubeMesh(0, 2)
	origin := Vector{0.1, 0.1, 0.1}
	size := 0.5
	cubes := mesh.VoxelizeSolid(origin, size, 0)
	if len(cubes) == 0 {
		t.Fatal("shifted grid produced no voxels")
	}
	origins := origin.components()
	seen := make(map[Vector]bool)
	for _, c := range cubes {
		center := c.Box.Center()
		seen[center] = true
		for axis, got := range center.components() {
			// Cells sit at origin + (index + 0.5) * size.
			idx := (got-origins[axis])/size - 0.5
			if frac := math.Abs(idx - math.Round(idx)); frac > 1e-12 {
				t.Fatalf("center %v not aligned to origin %v", center, origin)
			}
		}
	}
	// A center that belongs to this shifted grid is occupied.
	want := Vector{0.35, 0.35, 0.35}
	if !seen[want] {
		t.Fatalf("shifted-grid center %v missing", want)
	}
	// A world-aligned center is not a cell center on the shifted grid.
	if seen[Vector{0.5, 0.5, 0.5}] {
		t.Fatal("shifted grid unexpectedly contains a world-aligned center")
	}
}

// meshSurfaces builds the internal ray-test surface list for direct testing.
func meshSurfaces(mesh *Mesh) []triSurface {
	surfaces := make([]triSurface, len(mesh.Triangles))
	for i, tr := range mesh.Triangles {
		n := tr.V2.Sub(tr.V1).Cross(tr.V3.Sub(tr.V1))
		surfaces[i] = triSurface{tr, n, n.Length()}
	}
	return surfaces
}

func TestVoxelizeSolidRotated(t *testing.T) {
	mesh := cubeMesh(-1, 1)
	mesh.Transform(Rotate(Vector{0, 0, 1}, Radians(37)))
	// Rotation keeps the origin-centered cube interior around the origin;
	// the origin itself must still be classified as inside.
	surfaces := meshSurfaces(mesh)
	if !pointInsideClosed(surfaces, Vector{}, EPS*10) {
		t.Fatal("origin not detected inside rotated cube")
	}
	// A point clearly outside the rotated cube stays outside.
	if pointInsideClosed(surfaces, Vector{10, 10, 10}, EPS*10) {
		t.Fatal("exterior point misclassified as inside rotated cube")
	}
}

func TestVoxelizeSolidEmptyAndInvalid(t *testing.T) {
	empty := NewMesh(nil)
	if got := empty.VoxelizeSolid(Vector{}, 1, 0); got != nil {
		t.Fatalf("empty mesh: expected nil, got %d cubes", len(got))
	}

	mesh := cubeMesh(0, 1)
	for _, size := range []float64{0, -1, math.NaN(), math.Inf(1), math.Inf(-1)} {
		if got := mesh.VoxelizeSolid(Vector{}, size, 0); got != nil {
			t.Fatalf("size %v: expected nil, got %d cubes", size, len(got))
		}
	}
	for _, bad := range []Vector{
		{math.NaN(), 0, 0},
		{0, math.Inf(1), 0},
		{0, 0, math.Inf(-1)},
	} {
		if got := mesh.VoxelizeSolid(bad, 1, 0); got != nil {
			t.Fatalf("origin %v: expected nil, got %d cubes", bad, len(got))
		}
	}
}

func TestVoxelizeSolidBoundaryTolerance(t *testing.T) {
	mesh := cubeMesh(0, 2)
	surfaces := meshSurfaces(mesh)
	// A point just inside a face, within the tolerance, counts as boundary.
	nearFace := Vector{1, 1, 0.0001}
	if !pointInsideClosed(surfaces, nearFace, 0.01) {
		t.Fatal("point within tolerance of face not treated as boundary")
	}
	// Beyond the tolerance the point is still genuinely inside, so parity
	// must also report it occupied.
	if !pointInsideClosed(surfaces, Vector{1, 1, 0.5}, EPS) {
		t.Fatal("deep interior point reported outside")
	}
	// Exterior points are never occupied.
	if pointInsideClosed(surfaces, Vector{1, 1, 3}, EPS) {
		t.Fatal("exterior point reported inside")
	}
}

func TestRayParitySharedEdgesCountOnce(t *testing.T) {
	mesh := cubeMesh(0, 2)
	surfaces := meshSurfaces(mesh)
	// Rays through interior points cross the closed surface an odd number
	// of times in every axis direction; rays from outside cross an even
	// number. Shared edges/vertices must not break the parity.
	inside := Vector{0.5, 0.5, 0.5}
	outside := Vector{5, 5, 5}
	dirs := [6]Vector{
		{1, 0, 0}, {-1, 0, 0},
		{0, 1, 0}, {0, -1, 0},
		{0, 0, 1}, {0, 0, -1},
	}
	for _, dir := range dirs {
		if rayParity(surfaces, Ray{inside, dir})%2 == 0 {
			t.Fatalf("inside point: even parity along %v", dir)
		}
		if rayParity(surfaces, Ray{outside, dir})%2 != 0 {
			t.Fatalf("outside point: odd parity along %v", dir)
		}
	}

	// A ray that grazes a cube edge exactly (x and y on the edge) must keep
	// even parity for an exterior point instead of double-counting the two
	// triangles meeting at that edge.
	grazing := Vector{0, 0, 5}
	if p := rayParity(surfaces, Ray{grazing, Vector{0, 0, -1}}); p%2 != 0 {
		t.Fatalf("edge-grazing ray gave odd parity %d", p)
	}
}

func TestPointInsideConsistentAllDirections(t *testing.T) {
	// Every interior probe must be inside in all six directions and every
	// exterior probe outside in all six; disagreement would indicate a parity
	// bug on generic (not just axis-aligned) coordinates.
	mesh := cubeMesh(0, 4)
	surfaces := meshSurfaces(mesh)
	dirs := [6]Vector{
		{1, 0, 0}, {-1, 0, 0},
		{0, 1, 0}, {0, -1, 0},
		{0, 0, 1}, {0, 0, -1},
	}
	probe := func(p Vector, want bool) {
		for _, d := range dirs {
			got := rayParity(surfaces, Ray{p, d})%2 == 1
			if got != want {
				t.Fatalf("point %v dir %v: parity inside=%v want %v", p, d, got, want)
			}
		}
	}
	for x := 0.3; x <= 3.7; x += 0.37 {
		for y := 0.3; y <= 3.7; y += 0.41 {
			for z := 0.3; z <= 3.7; z += 0.43 {
				probe(Vector{x, y, z}, true)
			}
		}
	}
	for _, p := range []Vector{
		{-1, 2, 2}, {5, 2, 2}, {2, -1, 2}, {2, 5, 2},
		{2, 2, -1}, {2, 2, 5}, {10, -10, 20},
	} {
		probe(p, false)
	}
}

// tetrahedronMesh builds a closed regular tetrahedron centered near origin.
func tetrahedronMesh() *Mesh {
	v := [4]Vector{
		{1, 1, 1}, {-1, -1, 1}, {-1, 1, -1}, {1, -1, -1},
	}
	tris := []*Triangle{
		NewTriangle(v[0], v[1], v[2]),
		NewTriangle(v[0], v[3], v[1]),
		NewTriangle(v[0], v[2], v[3]),
		NewTriangle(v[1], v[3], v[2]),
	}
	return NewMesh(tris)
}

func TestVoxelizeSolidTetrahedron(t *testing.T) {
	mesh := tetrahedronMesh()
	surfaces := meshSurfaces(mesh)
	// The tetrahedron encloses the origin; an external corner does not.
	if !pointInsideClosed(surfaces, Vector{}, EPS*10) {
		t.Fatal("origin not detected inside tetrahedron")
	}
	if pointInsideClosed(surfaces, Vector{5, 5, 5}, EPS*10) {
		t.Fatal("exterior point misclassified inside tetrahedron")
	}
	cubes := mesh.VoxelizeSolid(Vector{-2, -2, -2}, 0.5, 0)
	if len(cubes) == 0 {
		t.Fatal("tetrahedron produced no solid voxels")
	}
	// Deterministic, duplicate-free output.
	seen := make(map[Vector]bool)
	for _, c := range cubes {
		center := c.Box.Center()
		if seen[center] {
			t.Fatalf("duplicate voxel %v", center)
		}
		seen[center] = true
	}
}

func TestVoxelizeSurfaceBehaviorUnchanged(t *testing.T) {
	// The original surface-only Voxelize must still compile and run and must
	// not fill the interior of the cube.
	mesh := cubeMesh(0, 2)
	surface := mesh.Voxelize(1)
	solid := mesh.VoxelizeSolid(Vector{}, 1, 0)
	if len(surface) == 0 {
		t.Fatal("surface Voxelize returned no cubes")
	}
	if len(solid) != 8 {
		t.Fatalf("solid voxelization should fill all 8 cells, got %d", len(solid))
	}
	interior := Vector{1.5, 1.5, 1.5}
	surfaceSet := make(map[Vector]bool)
	for _, c := range surface {
		surfaceSet[c.Box.Center()] = true
	}
	if surfaceSet[interior] {
		t.Fatal("surface Voxelize unexpectedly filled the interior center")
	}
	solidSet := make(map[Vector]bool)
	for _, c := range solid {
		solidSet[c.Box.Center()] = true
	}
	if !solidSet[interior] {
		t.Fatal("solid voxelization missing the interior center")
	}
}

func (v Vector) components() []float64 {
	return []float64{v.X, v.Y, v.Z}
}
