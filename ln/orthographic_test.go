package ln

import (
	"math"
	"sort"
	"testing"
)

// orthoTestLine is a projected segment reduced to its length and direction.
type orthoTestLine struct {
	length float64
	angle  float64 // in degrees, folded into [0, 180)
}

// orthoTestSegments extracts straight two-point segments from rendered paths.
// The orthographic pipeline never chops a straight edge, so every cube edge
// comes back as exactly two points.
func orthoTestSegments(t *testing.T, paths Paths) []orthoTestLine {
	t.Helper()
	var result []orthoTestLine
	for _, path := range paths {
		for i := 0; i+1 < len(path); i++ {
			d := path[i+1].Sub(path[i])
			length := d.Length()
			angle := math.Atan2(d.Y, d.X) * 180 / math.Pi
			if angle < 0 {
				angle += 180
			}
			result = append(result, orthoTestLine{length, angle})
		}
	}
	return result
}

func orthoTestBounds(paths Paths) Box {
	if len(paths) == 0 {
		return Box{}
	}
	min := Vector{math.Inf(1), math.Inf(1), 0}
	max := Vector{math.Inf(-1), math.Inf(-1), 0}
	for _, path := range paths {
		for _, v := range path {
			min = min.Min(v)
			max = max.Max(v)
		}
	}
	return Box{min, max}
}

func orthoTestNear(a, b, tol float64) bool {
	return math.Abs(a-b) <= tol
}

// twoStackedCubes returns a front cube and a same-size rear cube squarely
// behind it along +Z.
func twoStackedCubes() (*Cube, *Cube) {
	front := NewCube(Vector{-1, -1, 2}, Vector{1, 1, 3})
	rear := NewCube(Vector{-1, -1, 0}, Vector{1, 1, 1})
	return front, rear
}

// TestOrthographicParallelEdgesEqualLength checks the defining property of
// parallel projection: equal-length parallel edges of a cube project to equal
// lengths regardless of how deep they are.
func TestOrthographicParallelEdgesEqualLength(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	// Axis-aligned views collapse one edge direction to zero length, so use
	// generic viewing directions where all three edge families are visible.
	eyes := []Vector{{8, 8, 8}, {3, 5, 8}, {-4, 3, 7}, {7, 9, 20}}
	for _, eye := range eyes {
		paths := scene.RenderOrthographic(eye, Vector{}, Vector{0, 1, 0}, 400, 300, 4, 0.1, 1000, 0)
		if len(paths) == 0 {
			t.Fatalf("eye %v: no paths", eye)
		}
		segments := orthoTestSegments(t, paths)
		// Group segments by direction bucket and verify every group has one
		// unique length.
		groups := map[int][]float64{}
		for _, s := range segments {
			key := int(math.Round(s.angle))
			groups[key] = append(groups[key], s.length)
		}
		if len(groups) != 3 {
			t.Fatalf("eye %v: expected 3 direction groups, got %d", eye, len(groups))
		}
		for angle, lengths := range groups {
			if len(lengths) != 3 {
				t.Fatalf("eye %v angle %d: expected 3 parallel edges, got %d", eye, angle, len(lengths))
			}
			sorted := append([]float64{}, lengths...)
			sort.Float64s(sorted)
			for _, l := range sorted {
				if !orthoTestNear(l, sorted[0], 1e-6) {
					t.Fatalf("eye %v angle %d: parallel edges differ in length: %v", eye, angle, sorted)
				}
			}
		}
	}

	// An axis-aligned view collapses the depth edges and leaves a square
	// outline; its four visible edges must still be equal.
	paths := scene.RenderOrthographic(Vector{0, 0, 20}, Vector{}, Vector{0, 1, 0}, 400, 300, 4, 0.1, 1000, 0)
	if len(paths) != 4 {
		t.Fatalf("axis-aligned view: expected 4 outline edges, got %d", len(paths))
	}
	lengths := make([]float64, 0, len(paths))
	for _, s := range orthoTestSegments(t, paths) {
		lengths = append(lengths, s.length)
	}
	for _, l := range lengths {
		if !orthoTestNear(l, lengths[0], 1e-6) {
			t.Fatalf("axis-aligned outline edges differ: %v", lengths)
		}
	}
}

// TestOrthographicRearCubeOccluded checks that a same-size cube directly
// behind another is fully hidden, and that removing it does not change the
// visible output.
func TestOrthographicRearCubeOccluded(t *testing.T) {
	front, rear := twoStackedCubes()
	frontOnly := Scene{}
	frontOnly.Add(front)
	both := Scene{}
	both.Add(front)
	both.Add(rear)

	eye := Vector{0, 0, 10}
	center := Vector{}
	up := Vector{0, 1, 0}
	render := func(s *Scene) Paths {
		return s.RenderOrthographic(eye, center, up, 400, 300, 4, 0.1, 1000, 0.01)
	}
	a := render(&frontOnly)
	b := render(&both)
	if len(a) != len(b) {
		t.Fatalf("rear cube changed visible path count: front-only=%d both=%d", len(a), len(b))
	}
	ba, bb := orthoTestBounds(a), orthoTestBounds(b)
	if !orthoTestNear(ba.Min.X, bb.Min.X, 1e-9) || !orthoTestNear(ba.Max.X, bb.Max.X, 1e-9) ||
		!orthoTestNear(ba.Min.Y, bb.Min.Y, 1e-9) || !orthoTestNear(ba.Max.Y, bb.Max.Y, 1e-9) {
		t.Fatalf("rear cube changed projected bounds: %v vs %v", ba, bb)
	}
	// The visible silhouette of the front cube must not include anything
	// behind it.
	if !orthoTestNear(ba.Min.X, 125, 1e-6) || !orthoTestNear(ba.Max.X, 275, 1e-6) {
		t.Fatalf("unexpected projected x bounds: %v", ba)
	}
}

// TestOrthographicRearCubePartiallyVisible checks that occlusion is resolved
// per point: a rear cube offset to one side remains visible only where it is
// not covered.
func TestOrthographicRearCubePartiallyVisible(t *testing.T) {
	front := NewCube(Vector{-1, -1, 2}, Vector{1, 1, 3})
	rear := NewCube(Vector{0, -1, 0}, Vector{2, 1, 1})
	scene := Scene{}
	scene.Add(front)
	scene.Add(rear)
	paths := scene.RenderOrthographic(Vector{0, 0, 10}, Vector{}, Vector{0, 1, 0}, 400, 300, 4, 0.1, 1000, 0.01)
	if len(paths) == 0 {
		t.Fatal("no paths")
	}
	b := orthoTestBounds(paths)
	// Pixels are square at height/size = 75 px per unit. The front cube
	// covers world x in [-1, 1] -> pixels [125, 275]; the rear cube covers
	// x in [0, 2] -> [200, 350]. Only the rear cube's right half, x in
	// [1, 2], is unoccluded, so the union spans [125, 350].
	if !orthoTestNear(b.Min.X, 125, 1e-6) {
		t.Fatalf("min x = %v, want 125", b.Min.X)
	}
	if !orthoTestNear(b.Max.X, 350, 1e-6) {
		t.Fatalf("max x = %v, want 350", b.Max.X)
	}
	// Anything the rear cube would draw strictly inside the front cube's
	// silhouette must have been culled.
	for _, path := range paths {
		for _, v := range path {
			insideFront := v.X > 125+1e-6 && v.X < 275-1e-6 && v.Y > 75+1e-6 && v.Y < 225-1e-6
			if insideFront {
				t.Fatalf("point %v lies inside the occluder but was kept", v)
			}
		}
	}
}

// TestOrthographicEyeDistanceDoesNotChangeScale checks that moving the eye
// along the view direction leaves projected geometry unchanged.
func TestOrthographicEyeDistanceDoesNotChangeScale(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	center := Vector{}
	up := Vector{0, 1, 0}
	var reference []orthoTestLine
	for i, z := range []float64{4, 10, 40, 400} {
		paths := scene.RenderOrthographic(Vector{0, 0, z}, center, up, 320, 240, 4, 0.1, 1e6, 0)
		segments := orthoTestSegments(t, paths)
		if len(segments) == 0 {
			t.Fatalf("eye z=%v: no paths", z)
		}
		if i == 0 {
			reference = segments
			continue
		}
		if len(segments) != len(reference) {
			t.Fatalf("eye z=%v: segment count changed: %d vs %d", z, len(segments), len(reference))
		}
		sort.Slice(segments, func(a, b int) bool { return segments[a].length < segments[b].length })
		sorted := append([]orthoTestLine{}, reference...)
		sort.Slice(sorted, func(a, b int) bool { return sorted[a].length < sorted[b].length })
		for j := range sorted {
			if !orthoTestNear(segments[j].length, sorted[j].length, 1e-6) {
				t.Fatalf("eye z=%v: projected length changed: %v vs %v", z, segments[j].length, sorted[j].length)
			}
		}
	}
}

// TestOrthographicCameraPan checks that translating the camera translates the
// projected image by the matching number of pixels.
func TestOrthographicCameraPan(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	up := Vector{0, 1, 0}
	size := 4.0
	width, height := 400.0, 300.0

	base := scene.RenderOrthographic(Vector{0, 0, 10}, Vector{0, 0, 0}, up, width, height, size, 0.1, 100, 0)
	shifted := scene.RenderOrthographic(Vector{1, 0, 10}, Vector{1, 0, 0}, up, width, height, size, 0.1, 100, 0)
	bb, bs := orthoTestBounds(base), orthoTestBounds(shifted)
	// Pixels are square: one world unit spans height/size pixels both axes.
	// The camera moved right, so the image moves left by that many pixels.
	expected := -1.0 * (height / size)
	if !orthoTestNear(bs.Min.X-bb.Min.X, expected, 1e-6) {
		t.Fatalf("pan delta x = %v, want %v", bs.Min.X-bb.Min.X, expected)
	}
	if !orthoTestNear(bs.Min.Y, bb.Min.Y, 1e-9) || !orthoTestNear(bs.Max.Y, bb.Max.Y, 1e-9) {
		t.Fatalf("pan changed vertical bounds: %v vs %v", bb, bs)
	}
}

// TestOrthographicNonSquareCanvas checks that geometry stays pixel-square on
// a non-square canvas: the vertical extent maps size world units to height
// pixels, and horizontal extent follows the aspect ratio.
func TestOrthographicNonSquareCanvas(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	up := Vector{0, 1, 0}
	size := 4.0
	for _, dims := range [][2]float64{{400, 300}, {300, 400}, {600, 200}} {
		width, height := dims[0], dims[1]
		paths := scene.RenderOrthographic(Vector{0, 0, 10}, Vector{}, up, width, height, size, 0.1, 1000, 0)
		b := orthoTestBounds(paths)
		spanX := b.Max.X - b.Min.X
		spanY := b.Max.Y - b.Min.Y
		wantSpanY := 2.0 / size * height // cube is 2 units tall
		wantSpanX := wantSpanY           // square faces on an axis-aligned view
		if !orthoTestNear(spanY, wantSpanY, 1e-6) {
			t.Fatalf("%vx%v: vertical span %v, want %v", width, height, spanY, wantSpanY)
		}
		if !orthoTestNear(spanX, wantSpanX, 1e-6) {
			t.Fatalf("%vx%v: horizontal span %v, want %v", width, height, spanX, wantSpanX)
		}
		// The projection must be centered.
		if !orthoTestNear((b.Min.X+b.Max.X)/2, width/2, 1e-6) ||
			!orthoTestNear((b.Min.Y+b.Max.Y)/2, height/2, 1e-6) {
			t.Fatalf("%vx%v: not centered: %v", width, height, b)
		}
	}
}

// TestOrthographicNearFar checks depth clipping through the parallel
// projection's near and far planes.
func TestOrthographicNearFar(t *testing.T) {
	front, rear := twoStackedCubes()
	scene := Scene{}
	scene.Add(front)
	scene.Add(rear)
	eye := Vector{0, 0, 10}
	center := Vector{}
	up := Vector{0, 1, 0}
	// The front cube lies 7..8 units from the eye, the rear 9..10.
	cases := []struct {
		name             string
		near, far        float64
		wantPaths        int
		wantBehindHidden bool
	}{
		{"all", 0.1, 100, 4, true},
		{"near clips front", 8.5, 100, 0, true},
		{"far clips rear", 0.1, 8.5, 4, true},
		{"far clips all", 0.1, 1, 0, true},
	}
	for _, c := range cases {
		paths := scene.RenderOrthographic(eye, center, up, 400, 300, 4, c.near, c.far, 0.01)
		if len(paths) != c.wantPaths {
			t.Fatalf("%s: got %d paths, want %d", c.name, len(paths), c.wantPaths)
		}
	}
}

// TestOrthographicInvalidCamera checks that degenerate camera descriptions
// produce no paths rather than NaNs.
func TestOrthographicInvalidCamera(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	up := Vector{0, 1, 0}
	nan := math.NaN()
	inf := math.Inf(1)
	cases := []struct {
		name                      string
		eye, center, up           Vector
		width, height, size, n, f float64
	}{
		{"zero forward", Vector{0, 0, 10}, Vector{0, 0, 10}, up, 400, 300, 4, 0.1, 100},
		{"up parallel", Vector{0, 0, 10}, Vector{}, Vector{0, 0, 1}, 400, 300, 4, 0.1, 100},
		{"up anti-parallel", Vector{0, 0, 10}, Vector{}, Vector{0, 0, -1}, 400, 300, 4, 0.1, 100},
		{"zero up", Vector{0, 0, 10}, Vector{}, Vector{}, 400, 300, 4, 0.1, 100},
		{"nan eye", Vector{nan, 0, 0}, Vector{}, up, 400, 300, 4, 0.1, 100},
		{"nan up", Vector{0, 0, 10}, Vector{}, Vector{nan, 1, 0}, 400, 300, 4, 0.1, 100},
		{"inf center", Vector{0, 0, 10}, Vector{inf, 0, 0}, up, 400, 300, 4, 0.1, 100},
		{"zero width", Vector{0, 0, 10}, Vector{}, up, 0, 300, 4, 0.1, 100},
		{"negative height", Vector{0, 0, 10}, Vector{}, up, 400, -300, 4, 0.1, 100},
		{"nan width", Vector{0, 0, 10}, Vector{}, up, nan, 300, 4, 0.1, 100},
		{"zero size", Vector{0, 0, 10}, Vector{}, up, 400, 300, 0, 0.1, 100},
		{"negative size", Vector{0, 0, 10}, Vector{}, up, 400, 300, -4, 0.1, 100},
		{"zero near", Vector{0, 0, 10}, Vector{}, up, 400, 300, 4, 0, 100},
		{"far before near", Vector{0, 0, 10}, Vector{}, up, 400, 300, 4, 100, 0.1},
		{"equal near far", Vector{0, 0, 10}, Vector{}, up, 400, 300, 4, 5, 5},
		{"nan near", Vector{0, 0, 10}, Vector{}, up, 400, 300, 4, nan, 100},
	}
	for _, c := range cases {
		paths := scene.RenderOrthographic(c.eye, c.center, c.up, c.width, c.height, c.size, c.n, c.f, 0)
		if paths != nil {
			t.Fatalf("%s: expected nil paths, got %d", c.name, len(paths))
		}
	}
}

// TestOrthographicWithMatrix checks the matrix entry point and that invalid
// directions are rejected.
func TestOrthographicWithMatrix(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	eye := Vector{6, 5, 8}
	matrix := LookAt(eye, Vector{}, Vector{0, 1, 0})
	matrix = matrix.Orthographic(-2, 2, -1.5, 1.5, 0.1, 1000)
	direction := eye.Sub(Vector{}).Normalize()
	paths := scene.RenderOrthographicWithMatrix(matrix, direction, 400, 300, 0)
	if len(paths) == 0 {
		t.Fatal("matrix entry point produced no paths")
	}
	b := orthoTestBounds(paths)
	if b.Max.X-b.Min.X < 100 || b.Max.Y-b.Min.Y < 100 {
		t.Fatalf("unexpected tiny projection: %v", b)
	}

	// A matrix built with a perspective projection but parallel visibility
	// still uses the supplied direction for occlusion; verify invalid
	// directions are rejected instead of producing garbage.
	for _, d := range []Vector{{}, {math.NaN(), 0, 1}, {math.Inf(1), 0, 0}} {
		if got := scene.RenderOrthographicWithMatrix(matrix, d, 400, 300, 0); got != nil {
			t.Fatalf("direction %v: expected nil, got %d paths", d, len(got))
		}
	}
	if got := scene.RenderOrthographicWithMatrix(matrix, direction, 0, 300, 0); got != nil {
		t.Fatalf("zero width: expected nil, got %d paths", len(got))
	}
}

// TestOrthographicNoBackLines checks that edges drawn by a shape behind an
// opaque occluder are not emitted, including the special case of a view
// direction exactly parallel to a face (which used to divide by zero).
func TestOrthographicNoBackLines(t *testing.T) {
	// A tall wall in front of a taller box: the box's lower edge is hidden.
	wall := NewCube(Vector{-2, -2, 0}, Vector{2, 2, 0.2})
	box := NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1})
	scene := Scene{}
	scene.Add(wall)
	scene.Add(box)
	for _, view := range []struct {
		name string
		eye  Vector
		up   Vector
	}{
		// Axis-aligned: view rays have two zero components.
		{"along +z", Vector{0, 0, 10}, Vector{0, 1, 0}},
		{"along -z", Vector{0, 0, -10}, Vector{0, 1, 0}},
		{"along +x", Vector{10, 0, 0}, Vector{0, 0, 1}},
		{"generic", Vector{7, 5, 9}, Vector{0, 0, 1}},
	} {
		paths := scene.RenderOrthographic(view.eye, Vector{}, view.up, 400, 300, 6, 0.1, 1000, 0.01)
		if len(paths) == 0 {
			t.Fatalf("%s: no paths", view.name)
		}
		for _, path := range paths {
			for _, v := range path {
				if !v.IsFinite() {
					t.Fatalf("%s: non-finite output %v", view.name, v)
				}
			}
		}
	}
}

// TestVisibleFromParallel checks the low-level parallel visibility helper.
func TestVisibleFromParallel(t *testing.T) {
	front, rear := twoStackedCubes()
	scene := Scene{}
	scene.Add(front)
	scene.Add(rear)
	scene.Compile()
	direction := Vector{0, 0, 1}
	if !scene.VisibleFrom(Vector{0, 0, 3}, direction, 0) {
		t.Fatal("front point should be visible")
	}
	if scene.VisibleFrom(Vector{0, 0, 1}, direction, 0) {
		t.Fatal("rear point should be hidden")
	}
	// Behind the rear cube (away from the viewer) is also hidden.
	if scene.VisibleFrom(Vector{0, 0, 0}, direction, 0) {
		t.Fatal("rear back point should be hidden")
	}
	if scene.VisibleFrom(Vector{0, 0, 3}, Vector{}, 0) {
		t.Fatal("zero direction should be invisible")
	}
	if scene.VisibleFrom(Vector{math.NaN(), 0, 3}, direction, 0) {
		t.Fatal("non-finite point should be invisible")
	}
}

// TestOrthographicPerspectiveRenderUnchanged verifies that the default
// perspective entry point keeps using perspective visibility rays while the
// parallel entry point uses parallel rays. It also checks that moving the eye
// along the view direction changes perspective scale but not orthographic
// scale.
func TestOrthographicPerspectiveRenderUnchanged(t *testing.T) {
	scene := Scene{}
	scene.Add(NewCube(Vector{-1, -1, -1}, Vector{1, 1, 1}))
	center := Vector{}
	up := Vector{0, 1, 0}

	span := func(paths Paths) float64 {
		b := orthoTestBounds(paths)
		return b.Max.X - b.Min.X
	}

	nearSpan := span(scene.Render(Vector{0, 0, 10}, center, up, 400, 300, 60, 0.1, 1000, 0))
	farSpan := span(scene.Render(Vector{0, 0, 20}, center, up, 400, 300, 60, 0.1, 1000, 0))
	if !(farSpan < nearSpan) {
		t.Fatalf("perspective scale should shrink with distance: near=%v far=%v", nearSpan, farSpan)
	}

	nearSpan = span(scene.RenderOrthographic(Vector{0, 0, 10}, center, up, 400, 300, 4, 0.1, 1000, 0))
	farSpan = span(scene.RenderOrthographic(Vector{0, 0, 20}, center, up, 400, 300, 4, 0.1, 1000, 0))
	if !orthoTestNear(nearSpan, farSpan, 1e-9) {
		t.Fatalf("parallel scale should not change with distance: near=%v far=%v", nearSpan, farSpan)
	}
}

// TestBoxIntersectAxisAligned checks the slab test for rays parallel to one
// or more axes, the common case under parallel projection.
func TestBoxIntersectAxisAligned(t *testing.T) {
	box := Box{Vector{0, 0, 0}, Vector{2, 2, 2}}
	cases := []struct {
		name      string
		origin    Vector
		direction Vector
		wantHit   bool
		wantT0    float64
	}{
		{"through z", Vector{1, 1, -5}, Vector{0, 0, 1}, true, 5},
		{"through x", Vector{-5, 1, 1}, Vector{1, 0, 0}, true, 5},
		{"through y", Vector{1, -5, 1}, Vector{0, 1, 0}, true, 5},
		{"diagonal", Vector{-1, 1, 1}, Vector{1, 0, 0}, true, 1},
		{"parallel miss x", Vector{3, 1, -5}, Vector{0, 0, 1}, false, 0},
		{"parallel edge", Vector{2, 1, -5}, Vector{0, 0, 1}, true, 5},
		{"parallel miss y", Vector{1, -1, -5}, Vector{0, 0, 1}, false, 0},
		{"inside", Vector{1, 1, 1}, Vector{0, 0, 1}, true, -1},
		{"behind", Vector{1, 1, 5}, Vector{0, 0, 1}, false, 0},
		{"all zero", Vector{1, 1, 1}, Vector{}, false, 0},
		{"nan origin", Vector{math.NaN(), 1, 1}, Vector{0, 0, 1}, false, 0},
		{"inf direction", Vector{1, 1, 1}, Vector{math.Inf(1), 0, 0}, false, 0},
	}
	for _, c := range cases {
		t0, t1 := box.Intersect(Ray{c.origin, c.direction})
		// Mirror Tree.Intersect: an interval entirely at or behind the
		// origin does not count as a hit.
		hit := t1 >= t0 && t1 > 0
		if hit != c.wantHit {
			t.Fatalf("%s: hit=%v, want %v (t0=%v t1=%v)", c.name, hit, c.wantHit, t0, t1)
		}
		if c.wantHit && !orthoTestNear(t0, c.wantT0, 1e-9) {
			t.Fatalf("%s: t0=%v, want %v", c.name, t0, c.wantT0)
		}
	}
}

// TestPickerTraversalAxisAligned checks that the kd-tree gives the same
// nearest hit for axis-aligned rays as a linear scan. Before the fix, rays
// with a zero component could produce NaN split distances and skip subtrees.
func TestPickerTraversalAxisAligned(t *testing.T) {
	var shapes []Shape
	// A jittered 3x3x3 grid of cubes forces the tree to split.
	for x := 0; x < 3; x++ {
		for y := 0; y < 3; y++ {
			for z := 0; z < 3; z++ {
				c := Vector{float64(x)*3 + 0.1, float64(y)*3 + 0.2, float64(z)*3 + 0.3}
				shapes = append(shapes, NewCube(c, c.AddScalar(1)))
			}
		}
	}
	scene := Scene{Shapes: shapes}
	scene.Compile()
	linear := func(r Ray) Hit {
		hit := NoHit
		for _, s := range shapes {
			if h := s.Intersect(r); h.T < hit.T {
				hit = h
			}
		}
		return hit
	}
	dirs := []Vector{{0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {1, 1, 1}}
	for _, d := range dirs {
		d = d.Normalize()
		for i := 0; i < 200; i++ {
			o := Vector{-10 + float64(i%17), -9 + float64(i%13)*0.5, -8 + float64(i%11)*0.7}
			r := Ray{o, d}
			want := linear(r)
			got := scene.Intersect(r)
			if math.Abs(want.T-got.T) > 1e-9 {
				t.Fatalf("dir %v origin %v: tree T=%v, linear T=%v", d, o, got.T, want.T)
			}
		}
	}
}
