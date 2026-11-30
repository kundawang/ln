package ln

type Filter interface {
	Filter(v Vector) (Vector, bool)
}

type ClipFilter struct {
	Matrix Matrix
	Eye    Vector
	Scene  *Scene
}

var ClipBox = Box{Vector{-1, -1, -1}, Vector{1, 1, 1}}

func (f *ClipFilter) Filter(v Vector) (Vector, bool) {
	w := f.Matrix.MulPositionW(v)
	if !f.Scene.Visible(f.Eye, v) {
		return w, false
	}
	if !ClipBox.Contains(w) {
		return w, false
	}
	return w, true
}

// ParallelClipFilter clips points seen by a parallel (orthographic) camera.
//
// Visibility rays all share Direction and are cast from each path point
// toward the viewer, rather than from a fixed Eye. This is the parallel
// analogue of ClipFilter and is what keeps geometry behind an occluder
// hidden no matter how far away the camera is placed.
type ParallelClipFilter struct {
	Matrix    Matrix
	Direction Vector
	Scene     *Scene
	// Epsilon is the distance along Direction within which a hit is ignored.
	// It stops the point being considered its own occluder.
	Epsilon float64
}

const defaultParallelEpsilon = 1e-5

func parallelEpsilon(epsilon float64) float64 {
	if epsilon > 0 {
		return epsilon
	}
	return defaultParallelEpsilon
}

func (f *ParallelClipFilter) Filter(v Vector) (Vector, bool) {
	if !v.IsFinite() {
		return Vector{}, false
	}
	w := f.Matrix.MulPositionW(v)
	if !w.IsFinite() {
		return Vector{}, false
	}
	if !f.Scene.VisibleFrom(v, f.Direction, f.Epsilon) {
		return w, false
	}
	if !ClipBox.Contains(w) {
		return w, false
	}
	return w, true
}
