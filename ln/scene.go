package ln

import "math"

type Scene struct {
	Shapes []Shape
	Tree   *Tree
}

func (s *Scene) Compile() {
	for _, shape := range s.Shapes {
		shape.Compile()
	}
	if s.Tree == nil {
		s.Tree = NewTree(s.Shapes)
	}
}

func (s *Scene) Add(shape Shape) {
	s.Shapes = append(s.Shapes, shape)
}

func (s *Scene) Intersect(r Ray) Hit {
	return s.Tree.Intersect(r)
}

func (s *Scene) Visible(eye, point Vector) bool {
	v := eye.Sub(point)
	r := Ray{point, v.Normalize()}
	hit := s.Intersect(r)
	return hit.T >= v.Length()
}

// VisibleFrom reports whether point is visible to a parallel (orthographic)
// camera. direction points from the scene toward the viewer and is the
// direction along which visibility rays are cast. Hits closer than epsilon
// along direction are ignored so a point on a surface is not treated as its
// own occluder; a non-positive epsilon selects a small default.
//
// Unlike Visible, the viewer is infinitely far away: every point uses the
// same ray direction instead of a ray toward a fixed eye.
func (s *Scene) VisibleFrom(point, direction Vector, epsilon float64) bool {
	if !point.IsFinite() || !direction.IsFinite() {
		return false
	}
	length := direction.Length()
	if length == 0 || !isFinite(length) {
		return false
	}
	return s.visibleFrom(point, direction.DivScalar(length), parallelEpsilon(epsilon))
}

func (s *Scene) visibleFrom(point Vector, direction Vector, epsilon float64) bool {
	hit := s.Intersect(Ray{point, direction})
	return !hit.Ok() || hit.T <= epsilon
}

func (s *Scene) Paths() Paths {
	var result Paths
	for _, shape := range s.Shapes {
		result = append(result, shape.Paths()...)
	}
	return result
}

// Render renders the scene with a perspective camera.
func (s *Scene) Render(eye, center, up Vector, width, height, fovy, near, far, step float64) Paths {
	aspect := width / height
	matrix := LookAt(eye, center, up)
	matrix = matrix.Perspective(fovy, aspect, near, far)
	return s.RenderWithMatrix(matrix, eye, width, height, step)
}

// RenderWithMatrix renders the scene using matrix and hides points that are
// not visible from eye. Visibility rays are perspective rays aimed at eye, so
// matrix must be a perspective projection (typically built from LookAt).
// Use RenderOrthographicWithMatrix for a parallel projection.
func (s *Scene) RenderWithMatrix(matrix Matrix, eye Vector, width, height, step float64) Paths {
	return s.render(matrix, width, height, step, &ClipFilter{matrix, eye, s})
}

// RenderOrthographic renders the scene with a parallel (orthographic)
// projection camera.
//
// eye, center and up define the camera exactly as in Render. size is the
// vertical extent of the view volume in world units: a segment of length size
// perpendicular to the view direction spans the full canvas height, and the
// horizontal extent follows width/height so pixels stay square on non-square
// canvases. near and far bound the visible depth range as distances along the
// view direction from eye, following the same convention as Render.
//
// Visibility is tested with parallel rays along the view direction rather
// than rays aimed at eye, so a point behind another object stays hidden
// regardless of how far eye is placed from the scene. If the camera
// description is degenerate (zero view direction, up parallel to the view
// direction, non-finite values, non-positive width, height, size, near or an
// empty near/far range), RenderOrthographic returns nil.
func (s *Scene) RenderOrthographic(eye, center, up Vector, width, height, size, near, far, step float64) Paths {
	matrix, direction, ok := orthographicView(eye, center, up, width, height, size, near, far)
	if !ok {
		return nil
	}
	return s.RenderOrthographicWithMatrix(matrix, direction, width, height, step)
}

// RenderOrthographicWithMatrix is the matrix-based counterpart of
// RenderOrthographic, mirroring RenderWithMatrix.
//
// direction points from the scene toward the viewer and defines the parallel
// visibility rays; it does not need to be normalized. matrix is the
// projection matrix, normally a LookAt matrix followed by Orthographic.
// Invalid dimensions or a zero, non-finite or degenerate direction cause it
// to return nil.
func (s *Scene) RenderOrthographicWithMatrix(matrix Matrix, direction Vector, width, height, step float64) Paths {
	if !isFinite(width) || !isFinite(height) || width <= 0 || height <= 0 {
		return nil
	}
	if !direction.IsFinite() {
		return nil
	}
	length := direction.Length()
	if length == 0 || !isFinite(length) {
		return nil
	}
	direction = direction.DivScalar(length)
	filter := &ParallelClipFilter{Matrix: matrix, Direction: direction, Scene: s}
	return s.render(matrix, width, height, step, filter)
}

// render is the shared path pipeline used by every render entry point.
func (s *Scene) render(matrix Matrix, width, height, step float64, filter Filter) Paths {
	s.Compile()
	paths := s.Paths()
	if step > 0 {
		paths = paths.Chop(step)
	}
	paths = paths.Filter(filter)
	if step > 0 {
		paths = paths.Simplify(1e-6)
	}
	matrix = Translate(Vector{1, 1, 0}).Scale(Vector{width / 2, height / 2, 0})
	paths = paths.Transform(matrix)
	return paths
}

const (
	orthographicMinCross = 1e-9
	orthographicMinSize  = 1e-9
)

// orthographicView builds the projection matrix and the toward-viewer
// direction for RenderOrthographic. It validates the camera parameters so
// that degenerate input produces no paths instead of NaNs.
func orthographicView(eye, center, up Vector, width, height, size, near, far float64) (Matrix, Vector, bool) {
	if !eye.IsFinite() || !center.IsFinite() || !up.IsFinite() {
		return Matrix{}, Vector{}, false
	}
	if !isFinite(width) || !isFinite(height) || !isFinite(size) || !isFinite(near) || !isFinite(far) {
		return Matrix{}, Vector{}, false
	}
	if width <= 0 || height <= 0 || size < orthographicMinSize || near <= 0 || far <= near {
		return Matrix{}, Vector{}, false
	}
	forward := center.Sub(eye)
	length := forward.Length()
	if length == 0 || !isFinite(length) {
		return Matrix{}, Vector{}, false
	}
	forward = forward.DivScalar(length)
	upLength := up.Length()
	if upLength == 0 || !isFinite(upLength) {
		return Matrix{}, Vector{}, false
	}
	up = up.DivScalar(upLength)
	if forward.Cross(up).Length() < orthographicMinCross {
		// Looking straight along the up axis leaves the camera roll
		// undefined.
		return Matrix{}, Vector{}, false
	}
	aspect := width / height
	ymax := size / 2
	xmax := ymax * aspect
	matrix := LookAt(eye, center, up)
	matrix = matrix.Orthographic(-xmax, xmax, -ymax, ymax, near, far)
	direction := forward.MulScalar(-1)
	return matrix, direction, true
}

func isFinite(f float64) bool {
	return !math.IsNaN(f) && !math.IsInf(f, 0)
}
