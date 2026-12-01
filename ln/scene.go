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

func (s *Scene) Paths() Paths {
	var result Paths
	for _, shape := range s.Shapes {
		result = append(result, shape.Paths()...)
	}
	return result
}

func (s *Scene) Render(eye, center, up Vector, width, height, fovy, near, far, step float64) Paths {
	aspect := width / height
	matrix := LookAt(eye, center, up)
	matrix = matrix.Perspective(fovy, aspect, near, far)
	return s.RenderWithMatrix(matrix, eye, width, height, step)
}

func (s *Scene) RenderWithMatrix(matrix Matrix, eye Vector, width, height, step float64) Paths {
	s.Compile()
	paths := s.Paths()
	if step > 0 {
		paths = paths.Chop(step)
	}
	paths = paths.Filter(&ClipFilter{matrix, eye, s})
	if step > 0 {
		paths = paths.Simplify(1e-6)
	}
	matrix = Translate(Vector{1, 1, 0}).Scale(Vector{width / 2, height / 2, 0})
	paths = paths.Transform(matrix)
	return paths
}

// RenderAdaptive is Render with adaptive visible-interval refinement.
//
// Visibility transitions along each path are located to within tolerance
// world units instead of being snapped to the fixed step grid, so an occluder
// narrower than step still hides its part of the path, and visible run
// endpoints no longer jump with the step. The tolerance controls the
// resolution of the search, so the output does not depend on step: a coarse
// and a fine step produce the same visible sub-paths.
//
// A tolerance that is zero, negative, NaN or infinite is exactly Render.
func (s *Scene) RenderAdaptive(eye, center, up Vector, width, height, fovy, near, far, step, tolerance float64) Paths {
	if !usableTolerance(tolerance) {
		return s.Render(eye, center, up, width, height, fovy, near, far, step)
	}
	aspect := width / height
	matrix := LookAt(eye, center, up)
	matrix = matrix.Perspective(fovy, aspect, near, far)
	return s.RenderWithMatrixAdaptive(matrix, eye, width, height, step, tolerance)
}

// RenderWithMatrixAdaptive is RenderWithMatrix with adaptive visible-interval
// refinement. The clip matrix and eye are applied exactly as in
// RenderWithMatrix; only the visibility filtering of the paths is replaced.
// step is accepted for API parity and does not affect the result; tolerance
// alone sets the resolution.
//
// A tolerance that is zero, negative, NaN or infinite is exactly
// RenderWithMatrix.
func (s *Scene) RenderWithMatrixAdaptive(matrix Matrix, eye Vector, width, height, step, tolerance float64) Paths {
	if !usableTolerance(tolerance) {
		return s.RenderWithMatrix(matrix, eye, width, height, step)
	}
	if math.IsNaN(width) || math.IsInf(width, 0) || math.IsNaN(height) || math.IsInf(height, 0) {
		return nil
	}
	if math.IsNaN(step) || math.IsInf(step, 0) {
		return nil
	}
	s.Compile()
	paths := s.Paths()
	filter := &ClipFilter{matrix, eye, s}
	paths = paths.FilterAdaptive(filter, tolerance)
	matrix = Translate(Vector{1, 1, 0}).Scale(Vector{width / 2, height / 2, 0})
	paths = paths.Transform(matrix)
	return paths
}
