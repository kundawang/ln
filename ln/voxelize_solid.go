package ln

import "math"

// triSurface pairs a triangle with its plane normal so the ray-parity test
// does not recompute normals for every probe direction.
type triSurface struct {
	tri  *Triangle
	n    Vector
	nLen float64
}

// VoxelizeSolid fills the interior of a closed triangle mesh with solid
// voxels. Unlike Voxelize, which only emits cubes where slicing planes cross
// the mesh surface, VoxelizeSolid occupies every voxel whose center lies on
// or inside the closed surface.
//
// origin is the corner of the voxel grid: voxel centers are placed at
// origin + (i+0.5, j+0.5, k+0.5) * size for integer indices. Each occupied
// voxel is returned as a Cube spanning one size-wide cell. The existing
// Voxelize behavior is left unchanged.
//
// A non-positive, NaN or infinite size, or non-finite origin coordinates,
// are rejected with a nil result. An empty mesh also yields nil.
//
// Occupancy is decided with a ray-parity (even-odd) test along all six
// axis-aligned directions. A point is only occupied when every direction
// agrees it is inside, which keeps an open (non-watertight) mesh from being
// reported as solid. Points within tol of any triangle surface count as
// boundary points. Pass tol <= 0 to use a scale-appropriate default.
func (m *Mesh) VoxelizeSolid(origin Vector, size, tol float64) []*Cube {
	if size <= 0 || math.IsNaN(size) || math.IsInf(size, 0) {
		return nil
	}
	if !vectorIsFinite(origin) {
		return nil
	}
	if len(m.Triangles) == 0 {
		return nil
	}

	surfaces := make([]triSurface, len(m.Triangles))
	for i, t := range m.Triangles {
		n := t.V2.Sub(t.V1).Cross(t.V3.Sub(t.V1))
		surfaces[i] = triSurface{t, n, n.Length()}
	}

	// Scale the boundary tolerance with the mesh so results are stable for
	// meshes of any size, while keeping it well below one voxel.
	scale := math.Max(1.0, m.Box.Size().Length())
	if tol <= 0 || math.IsNaN(tol) || math.IsInf(tol, 0) {
		tol = EPS * scale
	}
	if tol >= size/2 {
		tol = size * 0.25
	}

	// Enumerate the voxel cells whose centers fall inside the mesh bounding
	// box. Index math keeps the iteration order deterministic and avoids
	// floating-point drift in the loop variable.
	lo := m.Box.Min
	hi := m.Box.Max
	i0 := axisFirstIndex(lo.X, origin.X, size)
	i1 := axisLastIndex(hi.X, origin.X, size)
	j0 := axisFirstIndex(lo.Y, origin.Y, size)
	j1 := axisLastIndex(hi.Y, origin.Y, size)
	k0 := axisFirstIndex(lo.Z, origin.Z, size)
	k1 := axisLastIndex(hi.Z, origin.Z, size)
	if i1 < i0 || j1 < j0 || k1 < k0 {
		return nil
	}

	result := make([]*Cube, 0)
	half := size / 2
	for i := i0; i <= i1; i++ {
		x := origin.X + (float64(i)+0.5)*size
		for j := j0; j <= j1; j++ {
			y := origin.Y + (float64(j)+0.5)*size
			for k := k0; k <= k1; k++ {
				z := origin.Z + (float64(k)+0.5)*size
				center := Vector{x, y, z}
				if !pointInsideClosed(surfaces, center, tol) {
					continue
				}
				result = append(result, NewCube(
					center.SubScalar(half), center.AddScalar(half)))
			}
		}
	}
	return result
}

// pointInsideClosed reports whether p lies inside or on the boundary of the
// closed surface. Boundary points (within tol of any triangle) are always
// occupied. Otherwise the ray-parity test must classify p as inside along
// all six axis-aligned directions; disagreement means the surface is open
// and the point is rejected.
func pointInsideClosed(surfaces []triSurface, p Vector, tol float64) bool {
	if pointOnBoundary(surfaces, p, tol) {
		return true
	}
	dirs := [6]Vector{
		{1, 0, 0}, {-1, 0, 0},
		{0, 1, 0}, {0, -1, 0},
		{0, 0, 1}, {0, 0, -1},
	}
	for _, dir := range dirs {
		if rayParity(surfaces, Ray{p, dir})%2 == 0 {
			return false
		}
	}
	return true
}

// pointOnBoundary reports whether p is within tol of any triangle surface.
func pointOnBoundary(surfaces []triSurface, p Vector, tol float64) bool {
	tol2 := tol * tol
	for _, s := range surfaces {
		t := s.tri
		q := closestPointOnTriangle(p, t.V1, t.V2, t.V3)
		if q.DistanceSquared(p) <= tol2 {
			return true
		}
	}
	return false
}

// rayParity counts the triangles intersected by a ray. The ray direction is
// axis aligned.
//
// Each triangle is intersected in the 2D plane perpendicular to the ray axis
// using the canonical winding-independent half-open ray-crossing rule (the
// PNPOLY test). That rule makes two triangles sharing an edge or vertex count
// the shared feature exactly once, so the parity stays correct even when the
// ray grazes an edge, runs along a triangulation diagonal, or passes through a
// vertex. Every crossing strictly in front of the origin is counted, giving
// the full crossing count rather than only the nearest hit.
func rayParity(surfaces []triSurface, r Ray) int {
	axis := dominantAxis(r.Direction)
	sign := axisCoord(r.Direction, axis)
	u, v := perpAxes(axis)
	pu, pv := axisCoord(r.Origin, u), axisCoord(r.Origin, v)
	pw := axisCoord(r.Origin, axis)
	parity := 0
	for _, s := range surfaces {
		nw := axisCoord(s.n, axis)
		// A ray parallel to the triangle plane can never properly cross it.
		if math.Abs(nw) <= EPS*s.nLen {
			continue
		}
		t := s.tri
		u0, v0, w0 := axisCoord(t.V1, u), axisCoord(t.V1, v), axisCoord(t.V1, axis)
		u1, v1 := axisCoord(t.V2, u), axisCoord(t.V2, v)
		u2, v2 := axisCoord(t.V3, u), axisCoord(t.V3, v)

		if !pointInTriangle2D(pu, pv, u0, v0, u1, v1, u2, v2) {
			continue
		}

		// Coordinate of the plane crossing along the ray axis, solved from
		// n dot (q - v1) = 0. Only crossings strictly in front of the ray
		// origin are counted.
		nu := axisCoord(s.n, u)
		nv := axisCoord(s.n, v)
		qw := w0 - (nu*(pu-u0)+nv*(pv-v0))/nw
		if sign*qw > sign*pw {
			parity++
		}
	}
	return parity
}

// pointInTriangle2D reports whether the point (px, py) is inside the triangle
// (a0,b0),(a1,b1),(a2,b2) using the canonical winding-independent half-open
// ray-crossing (PNPOLY) rule. A point on a shared edge is claimed by exactly
// one of the two adjacent triangles, so shared edges, triangulation diagonals
// and vertices are counted once instead of twice or zero times. A
// scale-relative epsilon resolves the floating-point tie when a point lies on
// an edge or diagonal, where two triangles could otherwise disagree about a
// mathematically-identical crossing coordinate.
func pointInTriangle2D(px, py, a0, b0, a1, b1, a2, b2 float64) bool {
	eps := EPS * math.Max(1.0,
		math.Abs(a0)+math.Abs(b0)+math.Abs(a1)+math.Abs(b1)+
			math.Abs(a2)+math.Abs(b2))
	inside := false
	if crossesHorizontal(b0, b1, py, eps) {
		if x := a0 + (py-b0)/(b1-b0)*(a1-a0); px+eps < x {
			inside = !inside
		}
	}
	if crossesHorizontal(b1, b2, py, eps) {
		if x := a1 + (py-b1)/(b2-b1)*(a2-a1); px+eps < x {
			inside = !inside
		}
	}
	if crossesHorizontal(b2, b0, py, eps) {
		if x := a2 + (py-b2)/(b0-b2)*(a0-a2); px+eps < x {
			inside = !inside
		}
	}
	return inside
}

// crossesHorizontal reports whether the half-open vertical span of an edge
// contains the horizontal line py. The strict inequality on the upper bound
// is the half-open convention that assigns a shared vertex to exactly one of
// the edges meeting there.
func crossesHorizontal(b0, b1, py, eps float64) bool {
	if b0 < b1 {
		return py >= b0-eps && py < b1-eps
	}
	return py >= b1-eps && py < b0-eps
}

// dominantAxis returns the index (0, 1 or 2) of the largest-magnitude
// component of v.
func dominantAxis(v Vector) int {
	ax, ay, az := math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)
	if ax >= ay && ax >= az {
		return 0
	}
	if ay >= az {
		return 1
	}
	return 2
}

// perpAxes returns the two axes perpendicular to the given ray axis, ordered
// so they form a right-handed basis with it.
func perpAxes(axis int) (int, int) {
	switch axis {
	case 0:
		return 1, 2
	case 1:
		return 2, 0
	default:
		return 0, 1
	}
}

func axisCoord(v Vector, axis int) float64 {
	switch axis {
	case 0:
		return v.X
	case 1:
		return v.Y
	default:
		return v.Z
	}
}

// closestPointOnTriangle returns the point on triangle abc nearest to p,
// following Christer Ericson's Real-Time Collision Detection algorithm.
func closestPointOnTriangle(p, a, b, c Vector) Vector {
	ab := b.Sub(a)
	ac := c.Sub(a)
	ap := p.Sub(a)
	d1 := ab.Dot(ap)
	d2 := ac.Dot(ap)
	if d1 <= 0 && d2 <= 0 {
		return a
	}
	bp := p.Sub(b)
	d3 := ab.Dot(bp)
	d4 := ac.Dot(bp)
	if d3 >= 0 && d4 <= d3 {
		return b
	}
	vc := d1*d4 - d3*d2
	if vc <= 0 && d1 >= 0 && d3 <= 0 {
		v := d1 / (d1 - d3)
		return a.Add(ab.MulScalar(v))
	}
	cp := p.Sub(c)
	d5 := ab.Dot(cp)
	d6 := ac.Dot(cp)
	if d6 >= 0 && d5 <= d6 {
		return c
	}
	vb := d5*d2 - d1*d6
	if vb <= 0 && d2 >= 0 && d6 <= 0 {
		w := d2 / (d2 - d6)
		return a.Add(ac.MulScalar(w))
	}
	va := d3*d6 - d5*d4
	if va <= 0 && (d4-d3) >= 0 && (d5-d6) >= 0 {
		w := (d4 - d3) / ((d4 - d3) + (d5 - d6))
		return b.Add(c.Sub(b).MulScalar(w))
	}
	denom := 1 / (va + vb + vc)
	v := vb * denom
	w := vc * denom
	return a.Add(ab.MulScalar(v)).Add(ac.MulScalar(w))
}

func vectorIsFinite(v Vector) bool {
	if math.IsNaN(v.X) || math.IsInf(v.X, 0) {
		return false
	}
	if math.IsNaN(v.Y) || math.IsInf(v.Y, 0) {
		return false
	}
	if math.IsNaN(v.Z) || math.IsInf(v.Z, 0) {
		return false
	}
	return true
}

// axisFirstIndex returns the smallest voxel index whose center is at or above
// the given bound along one axis.
func axisFirstIndex(bound, origin, size float64) int {
	return int(math.Ceil((bound-origin)/size - 0.5))
}

// axisLastIndex returns the largest voxel index whose center is at or below
// the given bound along one axis.
func axisLastIndex(bound, origin, size float64) int {
	return int(math.Floor((bound-origin)/size - 0.5))
}
