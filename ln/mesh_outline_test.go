package ln

import (
	"math"
	"sort"
	"strconv"
	"testing"
)

// --- geometry helpers for the tests -----------------------------------------

func squareMesh() *Mesh {
	// Unit square in the z=0 plane, split into two triangles along the
	// diagonal (0,0)-(1,1).
	a := Vector{0, 0, 0}
	b := Vector{1, 0, 0}
	c := Vector{1, 1, 0}
	d := Vector{0, 1, 0}
	t1 := NewTriangle(a, b, c)
	t2 := NewTriangle(a, c, d)
	return NewMesh([]*Triangle{t1, t2})
}

func cubeMesh(min, max float64) *Mesh {
	x1, y1, z1 := min, min, min
	x2, y2, z2 := max, max, max
	p := func(x, y, z float64) Vector { return Vector{x, y, z} }
	// Outward winding for every face.
	quads := [][4]Vector{
		{p(x1, y1, z1), p(x1, y2, z1), p(x2, y2, z1), p(x2, y1, z1)}, // -z
		{p(x1, y1, z2), p(x2, y1, z2), p(x2, y2, z2), p(x1, y2, z2)}, // +z
		{p(x1, y1, z1), p(x2, y1, z1), p(x2, y1, z2), p(x1, y1, z2)}, // -y
		{p(x1, y2, z1), p(x1, y2, z2), p(x2, y2, z2), p(x2, y2, z1)}, // +y
		{p(x1, y1, z1), p(x1, y1, z2), p(x1, y2, z2), p(x1, y2, z1)}, // -x
		{p(x2, y1, z1), p(x2, y2, z1), p(x2, y2, z2), p(x2, y1, z2)}, // +x
	}
	var triangles []*Triangle
	for _, q := range quads {
		triangles = append(triangles,
			NewTriangle(q[0], q[1], q[2]),
			NewTriangle(q[0], q[2], q[3]))
	}
	return NewMesh(triangles)
}

func testEdgeKey(a, b Vector) string {
	ra := testRound(a)
	rb := testRound(b)
	if ra > rb {
		ra, rb = rb, ra
	}
	return ra + "|" + rb
}

func testRound(v Vector) string {
	return mathFloatString(v.X) + "," + mathFloatString(v.Y) + "," + mathFloatString(v.Z)
}

func mathFloatString(f float64) string {
	if f == 0 {
		return "0" // collapse -0 and 0
	}
	return strconv.FormatFloat(math.Round(f*1e9)/1e9, 'f', -1, 64)
}

// outlineEdgeSet converts paths to their undirected edge set.
func outlineEdgeSet(paths Paths) map[string]int {
	set := make(map[string]int)
	for _, path := range paths {
		for i := 0; i+1 < len(path); i++ {
			set[testEdgeKey(path[i], path[i+1])]++
		}
	}
	return set
}

// independentOutlineEdges computes the expected silhouette directly from
// triangle normals and edge adjacency, without reusing the implementation
// under test.
func independentOutlineEdges(m *Mesh, eye Vector) map[string]int {
	type edgeFaces struct {
		front []bool
	}
	index := make(map[string]*edgeFaces)
	for _, t := range m.Triangles {
		n := t.V2.Sub(t.V1).Cross(t.V3.Sub(t.V1))
		center := t.V1.Add(t.V2).Add(t.V3).DivScalar(3)
		f := n.Dot(eye.Sub(center)) > 0
		verts := []Vector{t.V1, t.V2, t.V3}
		for i := 0; i < 3; i++ {
			a, b := verts[i], verts[(i+1)%3]
			key := testEdgeKey(a, b)
			e, ok := index[key]
			if !ok {
				e = &edgeFaces{}
				index[key] = e
			}
			e.front = append(e.front, f)
		}
	}
	result := make(map[string]int)
	for key, e := range index {
		if len(e.front) == 1 {
			result[key]++
			continue
		}
		hasFront, hasBack := false, false
		for _, f := range e.front {
			if f {
				hasFront = true
			} else {
				hasBack = true
			}
		}
		if hasFront && hasBack {
			result[key]++
		}
	}
	return result
}

func countUniqueEdges(paths Paths) int {
	return len(outlineEdgeSet(paths))
}

// --- tests ------------------------------------------------------------------

func TestMeshOutlineSquareHasNoDiagonal(t *testing.T) {
	mesh := squareMesh()
	paths := mesh.OutlinePaths(Vector{0, 0, 10})
	edges := outlineEdgeSet(paths)
	if len(edges) != 4 {
		t.Fatalf("expected 4 edges, got %d (%v)", len(edges), edges)
	}
	diagonal := testEdgeKey(Vector{0, 0, 0}, Vector{1, 1, 0})
	if _, ok := edges[diagonal]; ok {
		t.Fatalf("triangulation diagonal was emitted: %v", paths)
	}
	// The square must be one closed contour: 5 points including the repeat.
	if len(paths) != 1 || len(paths[0]) != 5 {
		t.Fatalf("expected one closed 4-edge path, got %v", paths)
	}
	if paths[0][0] != paths[0][len(paths[0])-1] {
		t.Fatalf("closed contour does not repeat its first point: %v", paths[0])
	}
}

func TestMeshOutlineSquareReversedWinding(t *testing.T) {
	a := Vector{0, 0, 0}
	b := Vector{1, 0, 0}
	c := Vector{1, 1, 0}
	d := Vector{0, 1, 0}
	// Second triangle wound in the opposite direction to the first.
	mesh := NewMesh([]*Triangle{
		NewTriangle(a, b, c),
		NewTriangle(a, d, c),
	})
	for _, eye := range []Vector{{0, 0, 10}, {0, 0, -10}} {
		paths := mesh.OutlinePaths(eye)
		if n := countUniqueEdges(paths); n != 4 {
			t.Fatalf("eye %v: expected 4 edges, got %d (%v)", eye, n, paths)
		}
		edges := outlineEdgeSet(paths)
		if _, ok := edges[testEdgeKey(a, c)]; ok {
			t.Fatalf("eye %v: diagonal emitted with reversed winding: %v", eye, paths)
		}
	}
}

func TestMeshOutlineWeldsNearlyEqualVertices(t *testing.T) {
	// The two triangles do not share bit-identical corner positions; the
	// mismatch is far below the welding tolerance but above float noise.
	eps := 1e-9
	a := Vector{0, 0, 0}
	b := Vector{1, 0, 0}
	c := Vector{1, 1, 0}
	d := Vector{0, 1, 0}
	t1 := NewTriangle(a, b, c)
	t2 := NewTriangle(Vector{a.X + eps, a.Y - eps, 0}, Vector{c.X - eps, c.Y + eps, 0}, d)
	mesh := NewMesh([]*Triangle{t1, t2})
	paths := mesh.OutlinePaths(Vector{0, 0, 10})
	if n := countUniqueEdges(paths); n != 4 {
		t.Fatalf("expected 4 welded edges, got %d (%v)", n, paths)
	}
	if len(paths) != 1 || len(paths[0]) != 5 {
		t.Fatalf("welding should keep the square a single closed contour, got %v", paths)
	}
}

func TestMeshOutlineCubeMatchesIndependentEdges(t *testing.T) {
	mesh := cubeMesh(-1, 1)
	eye := Vector{3, 4, 5}
	want := independentOutlineEdges(mesh, eye)
	got := outlineEdgeSet(mesh.OutlinePaths(eye))
	if len(got) != len(want) {
		t.Fatalf("edge count mismatch: got %d want %d", len(got), len(want))
	}
	for key := range want {
		if _, ok := got[key]; !ok {
			t.Fatalf("missing silhouette edge %s", key)
		}
	}
	// A cube silhouette seen from a generic direction is a hexagon.
	if len(got) != 6 {
		t.Fatalf("expected a 6-edge cube silhouette, got %d", len(got))
	}
	if len(mesh.OutlinePaths(eye)) != 1 {
		t.Fatalf("cube silhouette should be one closed contour, got %d paths", len(mesh.OutlinePaths(eye)))
	}
}

func TestMeshOutlineCubeWindingAndOrderInvariance(t *testing.T) {
	base := cubeMesh(-1, 1)
	eye := Vector{-2, 3, 4}
	want := outlineEdgeSet(base.OutlinePaths(eye))

	// Reverse the winding of every other triangle and shuffle the order.
	reversed := cubeMesh(-1, 1)
	for i, tri := range reversed.Triangles {
		if i%2 == 0 {
			tri.V2, tri.V3 = tri.V3, tri.V2
		}
	}
	sort.Slice(reversed.Triangles, func(i, j int) bool {
		a := reversed.Triangles[i]
		b := reversed.Triangles[j]
		ka := testEdgeKey(a.V1, a.V2)
		kb := testEdgeKey(b.V1, b.V2)
		return ka > kb
	})
	got := outlineEdgeSet(reversed.OutlinePaths(eye))
	if len(got) != len(want) {
		t.Fatalf("winding/order changed edge count: got %d want %d", len(got), len(want))
	}
	for key := range want {
		if _, ok := got[key]; !ok {
			t.Fatalf("winding/order changed the silhouette, missing %s", key)
		}
	}
}

func TestMeshOutlineDuplicateTriangles(t *testing.T) {
	base := cubeMesh(-1, 1)
	eye := Vector{3, 4, 5}
	want := outlineEdgeSet(base.OutlinePaths(eye))

	duplicated := cubeMesh(-1, 1)
	extra := make([]*Triangle, 0, len(duplicated.Triangles))
	for _, tri := range duplicated.Triangles {
		extra = append(extra, NewTriangle(tri.V1, tri.V2, tri.V3))
		// Also duplicate one triangle with reversed winding.
		extra = append(extra, NewTriangle(tri.V1, tri.V3, tri.V2))
	}
	duplicated.Triangles = append(duplicated.Triangles, extra...)
	duplicated.UpdateBoundingBox()
	got := outlineEdgeSet(duplicated.OutlinePaths(eye))
	if len(got) != len(want) {
		t.Fatalf("duplicate triangles changed edge count: got %d want %d", len(got), len(want))
	}
	for key := range want {
		if _, ok := got[key]; !ok {
			t.Fatalf("duplicate triangles changed the silhouette, missing %s", key)
		}
	}
}

func TestMeshOutlineOpenBoundaryKept(t *testing.T) {
	a := Vector{0, 0, 0}
	b := Vector{2, 0, 0}
	c := Vector{0, 2, 0}
	mesh := NewMesh([]*Triangle{NewTriangle(a, b, c)})
	for _, eye := range []Vector{{0, 0, 10}, {0, 0, -10}} {
		paths := mesh.OutlinePaths(eye)
		if n := countUniqueEdges(paths); n != 3 {
			t.Fatalf("eye %v: a lone triangle should keep its 3 boundary edges, got %d", eye, n)
		}
	}
}

func TestMeshOutlineNonManifoldEdge(t *testing.T) {
	// Three triangles share the edge a-b and fan out in different planes.
	a := Vector{0, 0, 0}
	b := Vector{1, 0, 0}
	mesh := NewMesh([]*Triangle{
		NewTriangle(a, b, Vector{0.5, 1, 0}),
		NewTriangle(b, a, Vector{0.5, -1, 0}),
		NewTriangle(a, b, Vector{0.5, 0, 1}),
	})
	paths := mesh.OutlinePaths(Vector{0, 0, 10})
	edges := outlineEdgeSet(paths)
	key := testEdgeKey(a, b)
	if _, ok := edges[key]; !ok {
		t.Fatalf("non-manifold edge with mixed facing should be kept: %v", paths)
	}
	// Every edge has at least one adjacent face; each edge appears once.
	set := outlineEdgeSet(paths)
	for e, count := range set {
		if count > 1 {
			t.Fatalf("edge %s emitted %d times", e, count)
		}
	}
}

func TestMeshOutlineDoesNotChangeMeshPaths(t *testing.T) {
	mesh := cubeMesh(-1, 1)
	before := mesh.Paths()
	beforeCount := len(before)
	_ = mesh.OutlinePaths(Vector{3, 4, 5})
	after := mesh.Paths()
	if len(after) != beforeCount {
		t.Fatalf("Mesh.Paths changed: %d -> %d", beforeCount, len(after))
	}
	for i := range before {
		if len(before[i]) != len(after[i]) {
			t.Fatalf("Mesh.Paths changed at %d", i)
		}
		for j := range before[i] {
			if before[i][j] != after[i][j] {
				t.Fatalf("Mesh.Paths changed at %d,%d", i, j)
			}
		}
	}
}

func TestMeshOutlineEmptyAndDegenerate(t *testing.T) {
	if paths := NewMesh(nil).OutlinePaths(Vector{0, 0, 1}); paths != nil {
		t.Fatalf("empty mesh should produce no paths, got %v", paths)
	}
	// A zero-area triangle has no outline.
	mesh := NewMesh([]*Triangle{NewTriangle(
		Vector{0, 0, 0}, Vector{1, 0, 0}, Vector{2, 0, 0})})
	if paths := mesh.OutlinePaths(Vector{0, 0, 1}); len(paths) != 0 {
		t.Fatalf("degenerate triangle should produce no paths, got %v", paths)
	}
}

func TestMeshOutlineStableOrder(t *testing.T) {
	eye := Vector{3, 4, 5}
	a := cubeMesh(-1, 1)
	first := a.OutlinePaths(eye)

	b := cubeMesh(-1, 1)
	// Rotate the triangle order deterministically, several times.
	for round := 0; round < 3; round++ {
		if len(b.Triangles) > 1 {
			b.Triangles = append(b.Triangles[1:], b.Triangles[0])
		}
	}
	second := b.OutlinePaths(eye)

	if len(first) != len(second) {
		t.Fatalf("path count changed with input order: %d vs %d", len(first), len(second))
	}
	for i := range first {
		if len(first[i]) != len(second[i]) {
			t.Fatalf("path %d length changed with input order", i)
		}
		for j := range first[i] {
			if first[i][j] != second[i][j] {
				t.Fatalf("path %d point %d changed with input order: %v vs %v",
					i, j, first[i][j], second[i][j])
			}
		}
	}
}

func TestMeshOutlineSilhouetteSynonym(t *testing.T) {
	mesh := cubeMesh(0, 1)
	eye := Vector{2, 3, 4}
	a := mesh.OutlinePaths(eye)
	b := mesh.SilhouettePaths(eye)
	if len(a) != len(b) {
		t.Fatalf("SilhouettePaths disagrees with OutlinePaths")
	}
	for i := range a {
		if len(a[i]) != len(b[i]) {
			t.Fatalf("SilhouettePaths disagrees with OutlinePaths")
		}
		for j := range a[i] {
			if a[i][j] != b[i][j] {
				t.Fatalf("SilhouettePaths disagrees with OutlinePaths")
			}
		}
	}
}

func TestMeshOutlineTolerance(t *testing.T) {
	// A gap larger than the tolerance must be preserved; a smaller one is
	// welded. Both cases are checked through explicit tolerances.
	a := Vector{0, 0, 0}
	b := Vector{1, 0, 0}
	c := Vector{1, 1, 0}
	d := Vector{0, 1, 0}
	gap := 1e-4
	mesh := NewMesh([]*Triangle{
		NewTriangle(a, b, c),
		NewTriangle(Vector{a.X + gap, a.Y, 0}, Vector{c.X, c.Y + gap, 0}, d),
	})
	tight := mesh.OutlinePathsWithTolerance(Vector{0, 0, 10}, 1e-7)
	if len(tight) != 2 {
		t.Fatalf("with a tight tolerance the two halves should stay separate, got %v", tight)
	}
	loose := mesh.OutlinePathsWithTolerance(Vector{0, 0, 10}, 1e-3)
	if len(loose) != 1 || len(loose[0]) != 5 {
		t.Fatalf("with a loose tolerance the square should close, got %v", loose)
	}
}

func TestMeshOutlineAllTrianglesReversed(t *testing.T) {
	// Flipping every triangle keeps the surface but inverts all normals.
	// With consistent orientation propagation the silhouette is unchanged
	// because front/back labels flip together.
	base := cubeMesh(-1, 1)
	eye := Vector{2, -3, 4}
	want := outlineEdgeSet(base.OutlinePaths(eye))
	flipped := cubeMesh(-1, 1)
	for _, tri := range flipped.Triangles {
		tri.V2, tri.V3 = tri.V3, tri.V2
	}
	got := outlineEdgeSet(flipped.OutlinePaths(eye))
	if len(got) != len(want) {
		t.Fatalf("reversing all triangles changed edge count: got %d want %d", len(got), len(want))
	}
	for key := range want {
		if _, ok := got[key]; !ok {
			t.Fatalf("reversing all triangles changed the silhouette, missing %s", key)
		}
	}
}

func TestMeshOutlineEyeInsideClosedMesh(t *testing.T) {
	mesh := cubeMesh(-1, 1)
	eye := Vector{0, 0, 0}
	want := independentOutlineEdges(mesh, eye)
	got := outlineEdgeSet(mesh.OutlinePaths(eye))
	if len(got) != len(want) {
		t.Fatalf("inside eye edge count: got %d want %d", len(got), len(want))
	}
	for key := range want {
		if _, ok := got[key]; !ok {
			t.Fatalf("inside eye missing edge %s", key)
		}
	}
}

func TestMeshOutlineTetrahedron(t *testing.T) {
	// A closed tetrahedron: every edge is a silhouette edge from a generic
	// viewpoint, and the contour is a triangle.
	a := Vector{0, 0, 0}
	b := Vector{1, 0, 0}
	c := Vector{0, 1, 0}
	d := Vector{0, 0, 1}
	mesh := NewMesh([]*Triangle{
		NewTriangle(a, c, b),
		NewTriangle(a, b, d),
		NewTriangle(b, c, d),
		NewTriangle(a, d, c),
	})
	eye := Vector{2, 2, 2}
	want := independentOutlineEdges(mesh, eye)
	got := outlineEdgeSet(mesh.OutlinePaths(eye))
	if len(want) != 3 {
		t.Fatalf("independent calculation should find a 3-edge contour, got %d", len(want))
	}
	if len(got) != len(want) {
		t.Fatalf("tetrahedron edge count: got %d want %d", len(got), len(want))
	}
	for key := range want {
		if _, ok := got[key]; !ok {
			t.Fatalf("tetrahedron missing edge %s", key)
		}
	}
}

func TestMeshOutlineFlatGridHasOnlyBoundary(t *testing.T) {
	// A 4x4 grid of coplanar triangles: all interior edges are coplanar
	// diagonals or shared face edges and must vanish; only the 16 border
	// edges remain.
	const n = 4
	grid := func(i, j int) Vector {
		return Vector{float64(i), float64(j), 0}
	}
	var triangles []*Triangle
	for i := 0; i < n; i++ {
		for j := 0; j < n; j++ {
			triangles = append(triangles,
				NewTriangle(grid(i, j), grid(i+1, j), grid(i+1, j+1)),
				NewTriangle(grid(i, j), grid(i+1, j+1), grid(i, j+1)))
		}
	}
	mesh := NewMesh(triangles)
	paths := mesh.OutlinePaths(Vector{0, 0, 5})
	edges := outlineEdgeSet(paths)
	if len(edges) != 4*n {
		t.Fatalf("flat grid outline should have %d border edges, got %d", 4*n, len(edges))
	}
	if len(paths) != 1 || len(paths[0]) != 4*n+1 {
		t.Fatalf("flat grid outline should be one closed contour, got %d paths", len(paths))
	}
}

func TestMeshOutlineViewDependence(t *testing.T) {
	// From directly above, only the top face of a cube is silhouetted; from
	// the side the silhouette is a different set of edges.
	mesh := cubeMesh(-1, 1)
	top := outlineEdgeSet(mesh.OutlinePaths(Vector{0, 0, 10}))
	side := outlineEdgeSet(mesh.OutlinePaths(Vector{10, 0, 0}))
	if len(top) != 4 {
		t.Fatalf("view from +z should see the 4 top edges, got %d", len(top))
	}
	if len(side) != 4 {
		t.Fatalf("view from +x should see the 4 +x face edges, got %d", len(side))
	}
	// Every edge in the top view lies in the top face plane z = 1. Every
	// edge in the side view lies in the +x face plane x = 1.
	topEdges := outlineEdgeVectorsPairs(mesh.OutlinePaths(Vector{0, 0, 10}))
	for _, pair := range topEdges {
		if pair[0].Z != 1 || pair[1].Z != 1 {
			t.Fatalf("top view emitted an edge outside the top face: %v", pair)
		}
	}
	sideEdges := outlineEdgeVectorsPairs(mesh.OutlinePaths(Vector{10, 0, 0}))
	for _, pair := range sideEdges {
		if pair[0].X != 1 || pair[1].X != 1 {
			t.Fatalf("side view emitted an edge outside the +x face: %v", pair)
		}
	}
}

// outlineEdgeVectorsPairs returns the endpoint pairs of every emitted edge.
func outlineEdgeVectorsPairs(paths Paths) [][2]Vector {
	var pairs [][2]Vector
	for _, path := range paths {
		for i := 0; i+1 < len(path); i++ {
			pairs = append(pairs, [2]Vector{path[i], path[i+1]})
		}
	}
	return pairs
}
