package ln

import (
	"math"
	"testing"
)

// filterFunc adapts a plain predicate into a Filter.
type filterFunc func(Vector) (Vector, bool)

func (f filterFunc) Filter(v Vector) (Vector, bool) {
	return f(v)
}

// lineShape is a shape that only contributes a path; it never occludes.
type lineShape struct {
	path Path
}

func (s *lineShape) Compile()                      {}
func (s *lineShape) BoundingBox() Box              { return s.path.BoundingBox() }
func (s *lineShape) Contains(Vector, float64) bool { return false }
func (s *lineShape) Intersect(Ray) Hit             { return NoHit }
func (s *lineShape) Paths() Paths                  { return Paths{s.path} }

func approxEqual(a, b, tol float64) bool {
	return math.Abs(a-b) <= tol
}

// TestFilterVisibleFindsNarrowOcclusion checks that a hidden run much
// narrower than a coarse initial step is still found, and that the run ends
// on the analytic occlusion boundary.
func TestFilterVisibleFindsNarrowOcclusion(t *testing.T) {
	const w = 0.05
	path := Path{{-2.03, 0, 0}, {1.97, 0, 0}}
	visible := func(v Vector) bool { return math.Abs(v.X) >= w }
	const tol = 1e-6
	paths := path.FilterVisible(visible, tol)
	if len(paths) != 2 {
		t.Fatalf("got %d visible paths, want 2: %v", len(paths), paths)
	}
	if !approxEqual(paths[0][0].X, -2.03, tol) || !approxEqual(paths[0][len(paths[0])-1].X, -w, tol) {
		t.Errorf("left run = %v, want [-2.03, -%g]", paths[0], w)
	}
	if !approxEqual(paths[1][0].X, w, tol) || !approxEqual(paths[1][len(paths[1])-1].X, 1.97, tol) {
		t.Errorf("right run = %v, want [%g, 1.97]", paths[1], w)
	}
}

// TestFilterVisibleMultipleOccluders checks two hidden runs produce three
// visible runs in order.
func TestFilterVisibleMultipleOccluders(t *testing.T) {
	path := Path{{0, 0, 0}, {10, 0, 0}}
	visible := func(v Vector) bool {
		a := v.X < 3
		b := v.X > 4 && v.X < 6
		c := v.X > 8
		return a || b || c
	}
	paths := path.FilterVisible(visible, 1e-6)
	if len(paths) != 3 {
		t.Fatalf("got %d visible paths, want 3: %v", len(paths), paths)
	}
	want := [][2]float64{{0, 3}, {4, 6}, {8, 10}}
	for i, p := range paths {
		if !approxEqual(p[0].X, want[i][0], 1e-6) || !approxEqual(p[len(p)-1].X, want[i][1], 1e-6) {
			t.Errorf("path %d = %v, want [%g, %g]", i, p, want[i][0], want[i][1])
		}
	}
}

// TestFilterVisibleEndpoints checks hidden and visible path endpoints.
func TestFilterVisibleEndpoints(t *testing.T) {
	path := Path{{-1, 0, 0}, {1, 0, 0}}
	// Hidden near the start and near the end.
	visible := func(v Vector) bool { return v.X > -0.5 && v.X < 0.5 }
	paths := path.FilterVisible(visible, 1e-6)
	if len(paths) != 1 {
		t.Fatalf("got %d visible paths, want 1: %v", len(paths), paths)
	}
	p := paths[0]
	if !approxEqual(p[0].X, -0.5, 1e-6) || !approxEqual(p[len(p)-1].X, 0.5, 1e-6) {
		t.Errorf("run = %v, want [-0.5, 0.5]", p)
	}

	// Fully hidden path yields nothing.
	hidden := func(Vector) bool { return false }
	if got := path.FilterVisible(hidden, 1e-6); len(got) != 0 {
		t.Errorf("fully hidden path produced %v", got)
	}

	// Fully visible path yields the original endpoints.
	all := func(Vector) bool { return true }
	got := path.FilterVisible(all, 1e-6)
	if len(got) != 1 || len(got[0]) != 2 ||
		!approxEqual(got[0][0].X, -1, 1e-9) || !approxEqual(got[0][1].X, 1, 1e-9) {
		t.Errorf("fully visible path = %v", got)
	}
}

// TestFilterVisibleZeroWidthOcclusion checks an occlusion that is a single
// point (a tangent) has no width at any tolerance above floating point noise,
// so the path is not split and the search terminates.
func TestFilterVisibleZeroWidthOcclusion(t *testing.T) {
	path := Path{{-1, 0, 0}, {1, 0, 0}}
	visible := func(v Vector) bool { return v.X != 0 }
	for _, tol := range []float64{1e-6, 1e-9, 1e-12} {
		paths := path.FilterVisible(visible, tol)
		if len(paths) != 1 {
			t.Fatalf("tol %g: tangent occlusion produced %d paths, want 1: %v", tol, len(paths), paths)
		}
		if !approxEqual(paths[0][0].X, -1, 1e-9) || !approxEqual(paths[0][len(paths[0])-1].X, 1, 1e-9) {
			t.Errorf("tol %g: tangent path = %v", tol, paths[0])
		}
	}
}

// TestFilterVisibleTinyTolerance checks very small tolerances stay bounded and
// do not change the visible result.
func TestFilterVisibleTinyTolerance(t *testing.T) {
	const w = 0.05
	path := Path{{-2, 0, 0}, {2, 0, 0}}
	visible := func(v Vector) bool { return math.Abs(v.X) >= w }
	for _, tol := range []float64{1e-9, 1e-60, 1e-300} {
		paths := path.FilterVisible(visible, tol)
		if len(paths) != 2 {
			t.Fatalf("tol %g: got %d paths, want 2", tol, len(paths))
		}
		if !approxEqual(paths[0][len(paths[0])-1].X, -w, 1e-8) {
			t.Errorf("tol %g: left boundary %g, want %g", tol, paths[0][len(paths[0])-1].X, -w)
		}
	}
}

// TestFilterAdaptiveFallbackMatchesFilter checks tolerance <= 0 keeps the old
// per-point behaviour exactly.
func TestFilterAdaptiveFallbackMatchesFilter(t *testing.T) {
	path := Path{{-2, 0, 0}, {-1, 1, 0}, {1, 1, 0}, {2, 0, 0}}
	f := filterFunc(func(v Vector) (Vector, bool) {
		return v.Add(Vector{0, 0, 1}), math.Abs(v.X) > 0.25
	})
	want := path.Filter(f)
	got := path.FilterAdaptive(f, 0)
	if len(got) != len(want) {
		t.Fatalf("got %d paths, want %d", len(got), len(want))
	}
	for i := range want {
		if got[i].String() != want[i].String() {
			t.Errorf("path %d = %v, want %v", i, got[i], want[i])
		}
	}
}

// TestFilterVisibleKeepsInteriorVertices checks that a visible run spanning
// several input vertices keeps the polyline shape.
func TestFilterVisibleKeepsInteriorVertices(t *testing.T) {
	path := Path{{0, 0, 0}, {1, 1, 0}, {2, 0, 0}, {3, 1, 0}}
	paths := path.FilterVisible(func(Vector) bool { return true }, 1e-6)
	if len(paths) != 1 {
		t.Fatalf("got %d paths", len(paths))
	}
	if len(paths[0]) != len(path) {
		t.Fatalf("visible path has %d points, want %d: %v", len(paths[0]), len(path), paths[0])
	}
	for i := range path {
		if paths[0][i] != path[i] {
			t.Errorf("point %d = %v, want %v", i, paths[0][i], path[i])
		}
	}
}

// occluder delegates every Shape method except Paths, which is empty. It lets
// a test hide geometry without also drawing the occluder itself.
type occluder struct {
	Shape
}

func (s *occluder) Paths() Paths { return nil }

// occludingLineScene builds a horizontal line along X with a cube straddling
// the line at the origin. The camera looks along +Y from (0,-10,0).
func occludingLineScene(x0, x1, halfX float64) *Scene {
	scene := &Scene{}
	scene.Add(&lineShape{Path{{x0, 0, 0}, {x1, 0, 0}}})
	scene.Add(&occluder{NewCube(Vector{-halfX, -1, -1}, Vector{halfX, 1, 1})})
	scene.Compile()
	return scene
}

// analyticBoundary returns the X coordinate where a ray from (x,0,0) to the
// eye at (0,-10,0) grazes the side of the cube, so points with |x| below it
// are hidden behind the cube.
func analyticBoundary(halfX float64) float64 {
	// The ray crosses y = -1 at x' = 0.9 x; hidden while |x'| <= halfX.
	return halfX / 0.9
}

// TestRenderAdaptiveMatchesAnalyticBoundary checks the rendered endpoints sit
// on the independently computed occlusion boundary.
func TestRenderAdaptiveMatchesAnalyticBoundary(t *testing.T) {
	const halfX = 0.05
	const tol = 1e-4
	eye := Vector{0, -10, 0}
	center := Vector{0, 0, 0}
	up := Vector{0, 0, 1}
	const width, height, fovy, near, far = 100.0, 100.0, 90.0, 0.1, 100.0

	scene := occludingLineScene(-2.03, 1.97, halfX)
	paths := scene.RenderAdaptive(eye, center, up, width, height, fovy, near, far, 0.5, tol)
	if len(paths) != 2 {
		t.Fatalf("got %d visible paths, want 2: %v", len(paths), paths)
	}

	// Rebuild the projection used by Render to compare in image space.
	clip := LookAt(eye, center, up).Perspective(fovy, width/height, near, far)
	image := Translate(Vector{1, 1, 0}).Scale(Vector{width / 2, height / 2, 0})
	project := func(v Vector) Vector { return image.MulPosition(clip.MulPositionW(v)) }

	b := analyticBoundary(halfX)
	// Perspective magnifies world tolerance; 1e-2 pixel is a safe bound for
	// a 1e-4 world tolerance at this camera distance.
	const pixelTol = 1e-2
	left := project(Vector{-b, 0, 0})
	right := project(Vector{b, 0, 0})
	if d := paths[0][len(paths[0])-1].Distance(left); d > pixelTol {
		t.Errorf("left boundary off by %g px: %v vs %v", d, paths[0][len(paths[0])-1], left)
	}
	if d := paths[1][0].Distance(right); d > pixelTol {
		t.Errorf("right boundary off by %g px: %v vs %v", d, paths[1][0], right)
	}
}

// TestRenderAdaptiveStepIndependent checks coarse and fine initial steps give
// identical results, and that the coarse step would miss the narrow occluder
// in the regular renderer.
func TestRenderAdaptiveStepIndependent(t *testing.T) {
	const halfX = 0.05
	const tol = 1e-4
	eye := Vector{0, -10, 0}
	center := Vector{0, 0, 0}
	up := Vector{0, 0, 1}
	const width, height, fovy, near, far = 100.0, 100.0, 90.0, 0.1, 100.0

	// The hidden run is [-0.0555, 0.0555]. With step 0.5 sampled from -2.25,
	// the nearest samples are -0.25 and 0.25: the coarse step jumps right
	// over the occluder.
	scene := occludingLineScene(-2.25, 1.75, halfX)

	// Premise: the fixed-step renderer misses the occluder entirely.
	plain := scene.Render(eye, center, up, width, height, fovy, near, far, 0.5)
	if len(plain) != 1 {
		t.Fatalf("premise failed: plain coarse render produced %d paths, want 1 (occluder missed): %v", len(plain), plain)
	}

	coarse := scene.RenderAdaptive(eye, center, up, width, height, fovy, near, far, 0.5, tol)
	fine := scene.RenderAdaptive(eye, center, up, width, height, fovy, near, far, 0.01, tol)
	if len(coarse) != 2 {
		t.Fatalf("coarse adaptive got %d visible paths, want 2: %v", len(coarse), coarse)
	}
	if coarse.String() != fine.String() {
		t.Fatalf("step changed adaptive result:\ncoarse: %s\nfine: %s", coarse, fine)
	}
}

// TestRenderAdaptiveToleranceZeroMatchesRender checks the compatibility
// fallback.
func TestRenderAdaptiveToleranceZeroMatchesRender(t *testing.T) {
	eye := Vector{4, 3, 2}
	center := Vector{0, 0, 0}
	up := Vector{0, 0, 1}
	scene := &Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	scene.Add(NewSphere(Vector{1.5, 0, 0}, 0.5))
	want := scene.Render(eye, center, up, 200, 200, 50, 0.1, 100, 0.05)
	got := scene.RenderAdaptive(eye, center, up, 200, 200, 50, 0.1, 100, 0.05, 0)
	if got.String() != want.String() {
		t.Errorf("tolerance 0 differs from Render")
	}
}

// TestRenderAdaptiveNoOcclusion checks a fully visible scene is unchanged in
// shape when refinement is enabled.
func TestRenderAdaptiveNoOcclusion(t *testing.T) {
	scene := &Scene{}
	scene.Add(&lineShape{Path{{-1, 0, 0}, {1, 0, 0}}})
	scene.Compile()
	paths := scene.RenderAdaptive(Vector{0, -10, 0}, Vector{}, Vector{0, 0, 1},
		100, 100, 90, 0.1, 100, 0.5, 1e-4)
	if len(paths) != 1 || len(paths[0]) != 2 {
		t.Fatalf("got %v, want one two-point path", paths)
	}
}

// TestFilterVisibleSubToleranceOcclusionIsResolved checks that an occluder
// wider than the tolerance is still reported as a break, while one narrower
// than the tolerance is joined (it cannot be told apart from a tangency).
func TestFilterVisibleSubToleranceOcclusionIsResolved(t *testing.T) {
	path := Path{{-1, 0, 0}, {1, 0, 0}}
	// A hidden run 2e-3 wide.
	visible := func(v Vector) bool { return math.Abs(v.X) >= 1e-3 }

	if got := path.FilterVisible(visible, 1e-4); len(got) != 2 {
		t.Errorf("tolerance 1e-4: got %d paths, want 2 (occluder wider than tolerance)", len(got))
	}
	if got := path.FilterVisible(visible, 1e-2); len(got) != 1 {
		t.Errorf("tolerance 1e-2: got %d paths, want 1 (occluder narrower than tolerance)", len(got))
	}
}

// TestFilterVisibleMultiSegmentBoundary checks a transition that falls in the
// middle of a multi-segment polyline keeps its position and that the visible
// run keeps the vertices beyond the transition.
func TestFilterVisibleMultiSegmentBoundary(t *testing.T) {
	// The hidden run [-0.5, 0.5] lies inside the first segment. The vertices
	// at 1 and 2 are visible and must be preserved in the right-hand run.
	path := Path{{-2, 0, 0}, {1, 0, 0}, {2, 0, 0}}
	visible := func(v Vector) bool { return v.X < -0.5 || v.X > 0.5 }
	paths := path.FilterVisible(visible, 1e-6)
	if len(paths) != 2 {
		t.Fatalf("got %d paths, want 2: %v", len(paths), paths)
	}
	if !approxEqual(paths[0][len(paths[0])-1].X, -0.5, 1e-6) {
		t.Errorf("left boundary %g, want -0.5", paths[0][len(paths[0])-1].X)
	}
	if !approxEqual(paths[1][0].X, 0.5, 1e-6) {
		t.Errorf("right boundary %g, want 0.5", paths[1][0].X)
	}
	// The right run must still contain the original vertices at x = 1 and 2.
	if len(paths[1]) != 3 || paths[1][1].X != 1 || paths[1][2].X != 2 {
		t.Errorf("right run lost interior vertices: %v", paths[1])
	}
}

// TestFilterVisibleDegeneratePaths checks empty, single-point,
// duplicate-point and NaN paths terminate with no output.
func TestFilterVisibleDegeneratePaths(t *testing.T) {
	all := func(Vector) bool { return true }
	nan := math.NaN()
	cases := []Path{
		nil,
		{{0, 0, 0}},
		{{1, 1, 1}, {1, 1, 1}, {1, 1, 1}},
		{{nan, 0, 0}, {1, 0, 0}},
		{{0, 0, 0}, {math.Inf(1), 0, 0}},
	}
	for i, p := range cases {
		if got := p.FilterVisible(all, 1e-4); len(got) != 0 {
			t.Errorf("case %d: got %v, want no paths", i, got)
		}
	}
}

// TestFilterVisibleNonFiniteTolerance checks non-finite tolerances fall back
// to the exact per-vertex behaviour.
func TestFilterVisibleNonFiniteTolerance(t *testing.T) {
	path := Path{{-1, 0, 0}, {1, 0, 0}}
	visible := func(v Vector) bool { return math.Abs(v.X) >= 0.5 }
	for _, tol := range []float64{math.NaN(), math.Inf(1), math.Inf(-1)} {
		got := path.FilterVisible(visible, tol)
		// Per-vertex behaviour: both endpoints are visible, so the whole
		// two-point path is emitted unchanged, exactly as Path.Filter would.
		want := path.Filter(filterFunc(func(v Vector) (Vector, bool) { return v, visible(v) }))
		if got.String() != want.String() {
			t.Errorf("tol %v: got %v, want %v", tol, got, want)
		}
	}
}

// TestRenderAdaptiveRejectsNonFiniteDimensions checks non-finite canvas
// dimensions and step yield no paths rather than NaNs.
func TestRenderAdaptiveRejectsNonFiniteDimensions(t *testing.T) {
	scene := &Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	nan := math.NaN()
	inf := math.Inf(1)
	if scene.RenderAdaptive(Vector{0, -10, 0}, Vector{}, Vector{0, 0, 1}, nan, 100, 50, 0.1, 100, 0.1, 1e-3) != nil {
		t.Error("NaN width should yield nil")
	}
	if scene.RenderAdaptive(Vector{0, -10, 0}, Vector{}, Vector{0, 0, 1}, 100, inf, 50, 0.1, 100, 0.1, 1e-3) != nil {
		t.Error("Inf height should yield nil")
	}
	if scene.RenderAdaptive(Vector{0, -10, 0}, Vector{}, Vector{0, 0, 1}, 100, 100, 50, 0.1, 100, nan, 1e-3) != nil {
		t.Error("NaN step should yield nil")
	}
}

// TestFilterVisiblePerSegmentResolution checks that an extremely long segment
// hitting the sample cap does not raise the merge resolution enough to erase a
// resolved occlusion on another, short segment.
func TestFilterVisiblePerSegmentResolution(t *testing.T) {
	// Segment 1 is 1e9 long; with tolerance 1e-6 it hits the sample cap and
	// has coarse spacing. Segment 2 is short and carries a 2e-3-wide occluder
	// that the cap on segment 1 must not erase.
	huge := 1e9
	path := Path{{0, 0, 0}, {huge, 0, 0}, {huge + 1, 0, 0}}
	visible := func(v Vector) bool {
		if v.X >= huge {
			return math.Abs(v.X-(huge+0.5)) >= 1e-3
		}
		return true
	}
	paths := path.FilterVisible(visible, 1e-6)
	if len(paths) != 2 {
		t.Fatalf("got %d paths, want 2: %v", len(paths), paths)
	}
	// The first run covers the long segment and the left part of the short
	// one; the second run is the right part after the occluder. Their facing
	// endpoints must sit on the occluder edges (1e-5 is ~80 ULP at x ~ 1e9).
	const edgeTol = 1e-5
	if !approxEqual(paths[0][len(paths[0])-1].X, huge+0.5-1e-3, edgeTol) {
		t.Errorf("left boundary %g, want %g", paths[0][len(paths[0])-1].X, huge+0.5-1e-3)
	}
	if !approxEqual(paths[1][0].X, huge+0.5+1e-3, edgeTol) {
		t.Errorf("right boundary %g, want %g", paths[1][0].X, huge+0.5+1e-3)
	}
}
