package ln

import (
	"math"
	"sort"
)

// Mesh outline extraction.
//
// Mesh.Paths returns the three edges of every triangle. For a triangulated
// quad that includes the diagonal that splits the quad, and for a closed
// mesh it includes edges on both the near and the far side of the surface.
// A line drawing made from those paths looks like a wireframe rather than a
// clean mechanical outline.
//
// OutlinePaths computes the view-dependent silhouette instead:
//
//   - an edge adjacent to a single triangle is an open boundary and is kept,
//   - a shared edge is kept when its adjacent triangles disagree about
//     whether they face the viewer (one front-facing, one back-facing).
//     Those are exactly the edges where the surface turns away from the
//     camera.
//
// Everything else -- coplanar triangulation diagonals, interior edges
// between two front-facing or two back-facing triangles, and edges on the
// hidden side of a closed surface -- is dropped. Creasing edges between two
// front-facing faces are not silhouette edges and are dropped too.
//
// The result is independent of per-triangle winding: orientation is
// propagated across shared edges before facing is tested, so a triangle whose
// vertex order is reversed still agrees with its neighbours. Vertices whose
// coordinates differ only by round-off are welded, which keeps the outline
// connected when adjacent faces do not share bit-identical positions.
// Duplicate triangles are removed. Edges shared by three or more triangles
// are kept when their adjacent faces disagree about facing, so non-manifold
// input produces a stable result instead of silently duplicating edges.
//
// Kept edges are joined end to end into polylines. Each polyline is oriented
// and emitted in an order derived from the welded vertex coordinates, so the
// output does not depend on map iteration order or on the order in which
// triangles were added to the mesh. Closed contours repeat their first point
// at the end, matching the convention used by the built-in OutlineSphere,
// OutlineCylinder and OutlineCone shapes.

const (
	// outlineRelativeTolerance is the default vertex welding tolerance,
	// relative to the mesh bounding box diagonal.
	outlineRelativeTolerance = 1e-6

	// outlineMinTolerance keeps welding finite for degenerate meshes whose
	// bounding box diagonal is zero or non-finite.
	outlineMinTolerance = 1e-12
)

// OutlineOptions configures OutlinePathsWithOptions.
type OutlineOptions struct {
	// Eye is the viewpoint the silhouette is computed for. Only the
	// direction from a triangle to Eye matters, so it may be anywhere
	// outside or inside the mesh.
	Eye Vector

	// Tolerance is the vertex welding distance in world units. Vertices
	// closer than this are treated as the same vertex. Zero or negative
	// selects the default, a small fraction of the mesh bounding box
	// diagonal.
	Tolerance float64
}

// OutlinePaths returns the view-dependent silhouette of the mesh as seen from
// eye. Open boundary edges are always kept; shared edges are kept only where
// the adjacent faces disagree about facing the viewer. Triangulation
// diagonals inside a flat face are never emitted.
//
// The returned paths are 3D polylines in world space. Closed contours repeat
// their first point at the end. OutlinePaths does not modify the mesh, and
// Mesh.Paths is unaffected.
func (m *Mesh) OutlinePaths(eye Vector) Paths {
	return m.OutlinePathsWithOptions(OutlineOptions{Eye: eye})
}

// OutlinePathsWithTolerance is OutlinePaths with an explicit vertex welding
// tolerance. A zero or negative tolerance selects the default.
func (m *Mesh) OutlinePathsWithTolerance(eye Vector, tolerance float64) Paths {
	return m.OutlinePathsWithOptions(OutlineOptions{Eye: eye, Tolerance: tolerance})
}

// SilhouettePaths is a synonym for OutlinePaths.
func (m *Mesh) SilhouettePaths(eye Vector) Paths {
	return m.OutlinePaths(eye)
}

// OutlinePathsWithOptions returns the view-dependent silhouette using the
// supplied options.
func (m *Mesh) OutlinePathsWithOptions(options OutlineOptions) Paths {
	if len(m.Triangles) == 0 {
		return nil
	}

	tolerance := m.outlineTolerance(options.Tolerance)
	positions, cornerIDs, valid := m.outlineVertices(tolerance)
	faces := m.outlineFaces(positions, cornerIDs, valid, tolerance)
	if len(faces) == 0 {
		return nil
	}

	edges := outlineEdges(faces)
	outlineOrientFaces(faces, edges)
	front := outlineFrontFacing(positions, faces, options.Eye)
	kept := outlineKeptEdges(edges, front)

	paths := outlineAssemble(positions, kept)
	outlineSortPaths(paths)
	return paths
}

// outlineTolerance resolves a caller-supplied welding tolerance. The default
// scales with the mesh so the same mesh behaves the same way at any size.
func (m *Mesh) outlineTolerance(tolerance float64) float64 {
	if math.IsNaN(tolerance) || math.IsInf(tolerance, 0) || tolerance <= 0 {
		scale := m.Box.Size().Length()
		if !(scale > 0) || math.IsInf(scale, 0) || math.IsNaN(scale) {
			scale = 1
		}
		tolerance = scale * outlineRelativeTolerance
	}
	if !(tolerance > 0) {
		tolerance = outlineMinTolerance
	}
	return tolerance
}

// outlineRef is one triangle corner before welding. It is sorted by position
// so welding and vertex numbering do not depend on triangle order.
type outlineRef struct {
	position Vector
	triangle int
	corner   int
}

func outlineVectorFinite(v Vector) bool {
	return !math.IsNaN(v.X) && !math.IsNaN(v.Y) && !math.IsNaN(v.Z) &&
		!math.IsInf(v.X, 0) && !math.IsInf(v.Y, 0) && !math.IsInf(v.Z, 0)
}

// outlineVertices welds triangle corners that are within tolerance of each
// other and returns the representative position of each welded vertex, the
// welded corner indices of every triangle, and which triangles are usable.
//
// Welding order is coordinate order, so the representative of a cluster is
// its lexicographically smallest position and vertex IDs increase
// lexicographically. Both properties are what make the final output stable.
func (m *Mesh) outlineVertices(tolerance float64) ([]Vector, [][3]int, []bool) {
	n := len(m.Triangles)
	valid := make([]bool, n)
	refs := make([]outlineRef, 0, n*3)
	for i, triangle := range m.Triangles {
		if triangle == nil {
			continue
		}
		v1, v2, v3 := triangle.V1, triangle.V2, triangle.V3
		if !outlineVectorFinite(v1) || !outlineVectorFinite(v2) || !outlineVectorFinite(v3) {
			continue
		}
		valid[i] = true
		refs = append(refs,
			outlineRef{v1, i, 0},
			outlineRef{v2, i, 1},
			outlineRef{v3, i, 2})
	}

	sort.Slice(refs, func(i, j int) bool {
		a, b := refs[i], refs[j]
		if a.position.X != b.position.X {
			return a.position.X < b.position.X
		}
		if a.position.Y != b.position.Y {
			return a.position.Y < b.position.Y
		}
		if a.position.Z != b.position.Z {
			return a.position.Z < b.position.Z
		}
		if a.triangle != b.triangle {
			return a.triangle < b.triangle
		}
		return a.corner < b.corner
	})

	inv := 1 / tolerance
	grid := make(map[[3]int64][]int)
	positions := make([]Vector, 0, len(refs))
	cornerIDs := make([][3]int, n)
	for _, ref := range refs {
		cell := outlineCell(ref.position, inv)
		best := -1
		for dx := int64(-1); dx <= 1; dx++ {
			for dy := int64(-1); dy <= 1; dy++ {
				for dz := int64(-1); dz <= 1; dz++ {
					neighbor := [3]int64{cell[0] + dx, cell[1] + dy, cell[2] + dz}
					for _, id := range grid[neighbor] {
						if positions[id].DistanceSquared(ref.position) <= tolerance*tolerance {
							// IDs are assigned in sorted order; the smallest
							// match is the lexicographically earliest
							// representative, which is deterministic.
							if best == -1 || id < best {
								best = id
							}
						}
					}
				}
			}
		}
		if best == -1 {
			best = len(positions)
			positions = append(positions, ref.position)
			grid[cell] = append(grid[cell], best)
		}
		cornerIDs[ref.triangle][ref.corner] = best
	}
	return positions, cornerIDs, valid
}

// outlineCell maps a position to a spatial hash cell. Values are saturated so
// enormous or subnormal coordinates cannot overflow the integer conversion.
func outlineCell(p Vector, inv float64) [3]int64 {
	return [3]int64{
		outlineSaturate(math.Floor(p.X * inv)),
		outlineSaturate(math.Floor(p.Y * inv)),
		outlineSaturate(math.Floor(p.Z * inv)),
	}
}

func outlineSaturate(f float64) int64 {
	const limit = float64(1 << 62)
	if math.IsNaN(f) {
		return 0
	}
	if f > limit {
		return int64(1 << 62)
	}
	if f < -limit {
		return -int64(1 << 62)
	}
	return int64(f)
}

// outlineFace is a usable triangle expressed in welded vertex IDs.
type outlineFace struct {
	v [3]int
}

// outlineFaces converts triangles to welded faces, dropping degenerate
// (zero-area or collapsed) triangles and exact duplicates. Duplicates are
// compared as unordered vertex sets, so a triangle repeated with reversed
// winding is also removed. Keeping both copies would otherwise make every
// edge of that face look like a front/back boundary.
func (m *Mesh) outlineFaces(positions []Vector, cornerIDs [][3]int, valid []bool, tolerance float64) []outlineFace {
	faces := make([]outlineFace, 0, len(m.Triangles))
	seen := make(map[[3]int]bool)
	areaLimit := tolerance * tolerance
	for i, triangle := range m.Triangles {
		if triangle == nil || !valid[i] {
			continue
		}
		ids := cornerIDs[i]
		if ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2] {
			continue
		}
		p1 := positions[ids[0]]
		p2 := positions[ids[1]]
		p3 := positions[ids[2]]
		normal := p2.Sub(p1).Cross(p3.Sub(p1))
		if normal.Length() <= areaLimit {
			continue
		}
		key := outlineSortedTriple(ids)
		if seen[key] {
			continue
		}
		seen[key] = true
		faces = append(faces, outlineFace{ids})
	}
	return faces
}

func outlineSortedTriple(v [3]int) [3]int {
	a, b, c := v[0], v[1], v[2]
	if a > b {
		a, b = b, a
	}
	if b > c {
		b, c = c, b
	}
	if a > b {
		a, b = b, a
	}
	return [3]int{a, b, c}
}

// outlineEdge records the faces adjacent to a welded edge. dirs[i] is +1 when
// the face traverses the edge from the lower to the higher vertex ID, and -1
// otherwise. Winding consistency requires adjacent faces to use opposite
// directions.
type outlineEdge struct {
	a, b  int
	faces []int
	dirs  []int8
}

func outlineEdges(faces []outlineFace) []outlineEdge {
	index := make(map[[2]int]int)
	edges := make([]outlineEdge, 0, len(faces)*3/2)
	for fi, face := range faces {
		for k := 0; k < 3; k++ {
			a := face.v[k]
			b := face.v[(k+1)%3]
			key := [2]int{a, b}
			dir := int8(1)
			if a > b {
				key = [2]int{b, a}
				dir = -1
			}
			ei, ok := index[key]
			if !ok {
				ei = len(edges)
				index[key] = ei
				edges = append(edges, outlineEdge{a: key[0], b: key[1]})
			}
			edges[ei].faces = append(edges[ei].faces, fi)
			edges[ei].dirs = append(edges[ei].dirs, dir)
		}
	}
	return edges
}

// outlineOrientFaces propagates a consistent winding across manifold edges.
// The absolute orientation of a connected component does not matter for the
// silhouette, but neighbouring faces must agree, otherwise a flat face whose
// second triangle was wound backwards would report a false front/back edge on
// its diagonal.
func outlineOrientFaces(faces []outlineFace, edges []outlineEdge) {
	flipped := make([]bool, len(faces))
	visited := make([]bool, len(faces))
	// Build per-face edge incidence once so the traversal is linear.
	incident := make([][]int, len(faces))
	for ei := range edges {
		for _, fi := range edges[ei].faces {
			incident[fi] = append(incident[fi], ei)
		}
	}
	queue := make([]int, 0, len(faces))
	for start := range faces {
		if visited[start] {
			continue
		}
		visited[start] = true
		queue = append(queue[:0], start)
		for len(queue) > 0 {
			fi := queue[0]
			queue = queue[1:]
			for _, ei := range incident[fi] {
				edge := edges[ei]
				if len(edge.faces) != 2 {
					continue
				}
				neighbor := edge.faces[0]
				dirNeighbor := edge.dirs[0]
				if neighbor == fi {
					neighbor = edge.faces[1]
					dirNeighbor = edge.dirs[1]
				}
				if visited[neighbor] {
					continue
				}
				dirHere := int8(1)
				if edge.faces[0] == fi {
					dirHere = edge.dirs[0]
				} else {
					dirHere = edge.dirs[1]
				}
				if flipped[fi] {
					dirHere = -dirHere
				}
				// Consistent neighbours traverse the shared edge in
				// opposite directions.
				flipped[neighbor] = dirHere == dirNeighbor
				visited[neighbor] = true
				queue = append(queue, neighbor)
			}
		}
	}
	for fi := range faces {
		if flipped[fi] {
			faces[fi].v[1], faces[fi].v[2] = faces[fi].v[2], faces[fi].v[1]
		}
	}
}

// outlineFrontFacing reports, for each face, whether its (consistently wound)
// normal points toward eye.
func outlineFrontFacing(positions []Vector, faces []outlineFace, eye Vector) []bool {
	front := make([]bool, len(faces))
	for fi, face := range faces {
		v1 := positions[face.v[0]]
		v2 := positions[face.v[1]]
		v3 := positions[face.v[2]]
		normal := v2.Sub(v1).Cross(v3.Sub(v1))
		center := v1.Add(v2).Add(v3).DivScalar(3)
		front[fi] = normal.Dot(eye.Sub(center)) > 0
	}
	return front
}

// outlineKeptEdges decides which edges belong to the silhouette. Boundary
// edges are always kept. Shared edges are kept when their faces disagree
// about facing; for the common two-face case that is exactly "one front, one
// back", and for non-manifold edges it keeps the edge if any face is front
// and any other is back.
func outlineKeptEdges(edges []outlineEdge, front []bool) []outlineEdge {
	kept := make([]outlineEdge, 0, len(edges))
	for _, edge := range edges {
		if len(edge.faces) == 0 {
			continue
		}
		if len(edge.faces) == 1 {
			kept = append(kept, edge)
			continue
		}
		hasFront, hasBack := false, false
		for _, fi := range edge.faces {
			if front[fi] {
				hasFront = true
			} else {
				hasBack = true
			}
		}
		if hasFront && hasBack {
			kept = append(kept, edge)
		}
	}
	return kept
}

// outlineAssemble joins kept edges into polylines. Edges are consumed in
// sorted order and at branch vertices the straightest unused continuation is
// chosen, which keeps separate contours from swapping ends. A chain is grown
// from both of its ends, and every consumed edge contributes its endpoints to
// the output, so no edge is silently lost when the silhouette graph branches
// or touches itself.
func outlineAssemble(positions []Vector, edges []outlineEdge) Paths {
	if len(edges) == 0 {
		return nil
	}
	sort.Slice(edges, func(i, j int) bool {
		if edges[i].a != edges[j].a {
			return edges[i].a < edges[j].a
		}
		return edges[i].b < edges[j].b
	})

	edgeA := make([]int, len(edges))
	edgeB := make([]int, len(edges))
	adjacent := make(map[int][]int, len(edges)*2)
	for ei, edge := range edges {
		edgeA[ei] = edge.a
		edgeB[ei] = edge.b
		adjacent[edge.a] = append(adjacent[edge.a], ei)
		adjacent[edge.b] = append(adjacent[edge.b], ei)
	}
	for vertex := range adjacent {
		list := adjacent[vertex]
		sort.Slice(list, func(i, j int) bool {
			wi := outlineOtherVertex(edgeA, edgeB, list[i], vertex)
			wj := outlineOtherVertex(edgeA, edgeB, list[j], vertex)
			if wi != wj {
				return wi < wj
			}
			return list[i] < list[j]
		})
	}

	tracer := outlineTracer{
		positions: positions,
		edgeA:     edgeA,
		edgeB:     edgeB,
		adjacent:  adjacent,
		used:      make([]bool, len(edges)),
	}

	// Build chains from both ends. A head prepend buffer is kept reversed
	// and merged once at the end, so growth stays linear.
	var chains [][]int
	for ei := range edges {
		if tracer.used[ei] {
			continue
		}
		tracer.used[ei] = true
		body := []int{edgeA[ei], edgeB[ei]}
		var headRev []int // vertices prepended before body, latest last

		closed := false
		for !closed {
			progressed := false

			// Chain head and the vertex just after it.
			head, next := body[0], body[1]
			if len(headRev) > 0 {
				head = headRev[len(headRev)-1]
				if len(headRev) > 1 {
					next = headRev[len(headRev)-2]
				}
			}
			tail, prev := body[len(body)-1], body[len(body)-2]

			// Grow the tail.
			if e, other, ok := tracer.step(tail, positions[tail].Sub(positions[prev])); ok {
				tracer.used[e] = true
				body = append(body, other)
				progressed = true
				if other == head {
					closed = true
					break
				}
			}

			// Grow the head.
			if e, other, ok := tracer.step(head, positions[head].Sub(positions[next])); ok {
				tracer.used[e] = true
				headRev = append(headRev, other)
				progressed = true
				if other == tail {
					closed = true
					break
				}
			}

			if !progressed {
				break
			}
		}

		chain := make([]int, 0, len(headRev)+len(body))
		for i := len(headRev) - 1; i >= 0; i-- {
			chain = append(chain, headRev[i])
		}
		chain = append(chain, body...)
		chains = append(chains, outlineCanonicalChain(chain))
	}

	paths := make(Paths, 0, len(chains))
	for _, chain := range chains {
		path := make(Path, len(chain))
		for i, id := range chain {
			path[i] = positions[id]
		}
		paths = append(paths, path)
	}
	return paths
}

// outlineTracer walks the silhouette edge graph.
type outlineTracer struct {
	positions []Vector
	edgeA     []int
	edgeB     []int
	adjacent  map[int][]int
	used      []bool
}

// step picks the unused edge at vertex that continues most straight from
// direction dir. Ties are broken by the smaller vertex ID so the choice is
// stable.
func (t *outlineTracer) step(vertex int, dir Vector) (int, int, bool) {
	if length := dir.Length(); length > 0 {
		dir = dir.DivScalar(length)
	}
	bestEdge := -1
	bestOther := -1
	bestScore := math.Inf(-1)
	for _, ei := range t.adjacent[vertex] {
		if t.used[ei] {
			continue
		}
		other := outlineOtherVertex(t.edgeA, t.edgeB, ei, vertex)
		step := t.positions[other].Sub(t.positions[vertex])
		score := -1.0
		if length := step.Length(); length > 0 {
			score = step.DivScalar(length).Dot(dir)
		}
		better := false
		if bestEdge == -1 {
			better = true
		} else if score > bestScore+1e-12 {
			better = true
		} else if math.Abs(score-bestScore) <= 1e-12 && other < bestOther {
			better = true
		}
		if better {
			bestEdge = ei
			bestOther = other
			bestScore = score
		}
	}
	if bestEdge == -1 {
		return 0, 0, false
	}
	return bestEdge, bestOther, true
}

func outlineOtherVertex(edgeA, edgeB []int, edge, vertex int) int {
	if edgeA[edge] == vertex {
		return edgeB[edge]
	}
	return edgeA[edge]
}

// outlineCanonicalChain orients a traced chain deterministically: open chains
// start at their lexicographically smallest vertex, and closed chains start
// there too and run toward the smaller of their two neighbours. Closed chains
// repeat the first vertex at the end.
func outlineCanonicalChain(chain []int) []int {
	if len(chain) < 2 {
		return chain
	}
	if chain[0] == chain[len(chain)-1] {
		body := chain[:len(chain)-1]
		n := len(body)
		if n < 2 {
			return chain
		}
		minIndex := 0
		for i := 1; i < n; i++ {
			if body[i] < body[minIndex] {
				minIndex = i
			}
		}
		next := body[(minIndex+1)%n]
		prev := body[(minIndex-1+n)%n]
		rotated := make([]int, 0, n+1)
		if next <= prev {
			for k := 0; k < n; k++ {
				rotated = append(rotated, body[(minIndex+k)%n])
			}
		} else {
			for k := 0; k < n; k++ {
				rotated = append(rotated, body[(minIndex-k+n)%n])
			}
		}
		rotated = append(rotated, rotated[0])
		return rotated
	}
	if chain[len(chain)-1] < chain[0] {
		reversed := make([]int, len(chain))
		for i := range chain {
			reversed[i] = chain[len(chain)-1-i]
		}
		return reversed
	}
	return chain
}

// outlineSortPaths orders polylines lexicographically by their coordinates.
// Together with canonical vertex ordering this makes the output independent
// of the input triangle order.
func outlineSortPaths(paths Paths) {
	sort.Slice(paths, func(i, j int) bool {
		a, b := paths[i], paths[j]
		n := len(a)
		if len(b) < n {
			n = len(b)
		}
		for k := 0; k < n; k++ {
			if a[k].X != b[k].X {
				return a[k].X < b[k].X
			}
			if a[k].Y != b[k].Y {
				return a[k].Y < b[k].Y
			}
			if a[k].Z != b[k].Z {
				return a[k].Z < b[k].Z
			}
		}
		return len(a) < len(b)
	})
}
