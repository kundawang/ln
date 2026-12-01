package ln

import (
	"math"
	"sort"
)

// Adaptive visibility refinement.
//
// The regular Render pipeline chops every path at a fixed step and tests the
// visibility of each sample point. That is fast, but two things follow from
// the fixed sampling:
//
//   - an occluder that hides less than one step of the path can fall between
//     two samples and disappear entirely, and
//   - the endpoints of visible runs snap to sample positions, so they move
//     when the step changes.
//
// The helpers in this file locate the visibility transitions themselves. A
// path segment is first sampled densely enough that an occlusion wider than
// the requested tolerance cannot fall between samples. Each detected
// transition is then refined by bisection until the geometric width of the
// bracket is no larger than the tolerance. The visible runs are returned as
// continuous sub-paths whose endpoints are on the refined boundaries.
//
// Everything here uses the same per-point predicate as the regular render
// pipeline (the Scene ray test plus the clip filter), so scene intersection
// semantics are unchanged. The result depends on the tolerance and the scene,
// never on the step used by Render.

const (
	// adaptiveMinTolerance is the smallest geometric tolerance the adaptive
	// search will honour. Requested tolerances below it are raised to it,
	// which keeps the number of samples finite for degenerate input.
	adaptiveMinTolerance = 1e-9

	// adaptiveMaxSamplesPerSegment bounds the dense visibility scan on one
	// path segment. Together with adaptiveMinTolerance this bounds the work
	// done for arbitrarily long segments or arbitrarily small tolerances.
	adaptiveMaxSamplesPerSegment = 1 << 18

	// adaptiveMaxBisectDepth bounds the transition refinement in addition to
	// the tolerance test. It is a guard against floating point stagnation
	// when a tolerance cannot be represented at the point's magnitude.
	adaptiveMaxBisectDepth = 64

	// adaptiveIntervalEpsilon absorbs the rounding difference between the
	// end of one segment (t = 1) and the start of the next (t = 0) when
	// adjacent visible runs are joined.
	adaptiveIntervalEpsilon = 1e-9
)

// VisibleFunc reports whether a point is visible. It is the per-point
// predicate used by the adaptive search.
type VisibleFunc func(Vector) bool

// visibilityInterval is a visible range on a path expressed as a distance
// from the start of the path.
type visibilityInterval struct {
	start, end float64
}

// FilterVisible returns the visible sub-paths of p. Visibility transitions
// along each segment are resolved so that their distance to the true
// transition is at most tolerance world units. The returned points are the
// original path points plus the refined boundary points; no coordinate
// transform is applied.
//
// A tolerance that is zero, negative or not finite falls back to testing the
// path's own vertices, matching Path.Filter behaviour.
func (p Path) FilterVisible(visible VisibleFunc, tolerance float64) Paths {
	if !usableTolerance(tolerance) {
		var result Paths
		var run Path
		for _, v := range p {
			if visible(v) {
				run = append(run, v)
			} else {
				if len(run) > 1 {
					result = append(result, run)
				}
				run = nil
			}
		}
		if len(run) > 1 {
			result = append(result, run)
		}
		return result
	}
	if len(p) < 2 {
		return nil
	}
	return p.filterAdaptive(visible, tolerance, func(v Vector) Vector { return v })
}

// FilterAdaptive returns the visible sub-paths of p, using the supplied
// Filter as the visibility predicate. Visibility transitions are resolved to
// within tolerance world units. Output points are what the Filter returns for
// the corresponding 3D point, so this behaves like Path.Filter but with
// adaptive boundaries instead of step-sized gaps.
//
// A tolerance that is zero, negative or not finite is exactly Path.Filter.
func (p Path) FilterAdaptive(f Filter, tolerance float64) Paths {
	if !usableTolerance(tolerance) {
		return p.Filter(f)
	}
	if len(p) < 2 {
		return nil
	}
	visible := func(v Vector) bool {
		_, ok := f.Filter(v)
		return ok
	}
	return p.filterAdaptive(visible, tolerance, func(v Vector) Vector {
		w, _ := f.Filter(v)
		return w
	})
}

// usableTolerance reports whether tolerance selects the adaptive search. The
// remaining cases are handled by the exact per-vertex behaviour, which is
// also a safe fallback for NaN and infinities.
func usableTolerance(tolerance float64) bool {
	return tolerance > 0 && !math.IsInf(tolerance, 0) && !math.IsNaN(tolerance)
}

// filterAdaptive does the work for FilterVisible and FilterAdaptive. visible
// supplies the predicate; output maps a 3D point to the point stored in the
// result.
func (p Path) filterAdaptive(visible VisibleFunc, tolerance float64, output func(Vector) Vector) Paths {
	if tolerance < adaptiveMinTolerance {
		tolerance = adaptiveMinTolerance
	}

	// Cumulative arc length gives every segment a parameter range [cum[i],
	// cum[i+1]]. The tolerance is geometric, so this is the natural space in
	// which to merge runs and to decide when a bracket is small enough.
	cum := make([]float64, len(p))
	for i := 1; i < len(p); i++ {
		cum[i] = cum[i-1] + p[i-1].Distance(p[i])
	}
	if !(cum[len(p)-1] > 0) || math.IsInf(cum[len(p)-1], 0) || math.IsNaN(cum[len(p)-1]) {
		return nil
	}

	var intervals []visibilityInterval
	for i := 0; i+1 < len(p); i++ {
		segLen := cum[i+1] - cum[i]
		if !(segLen > 0) || math.IsInf(segLen, 0) || math.IsNaN(segLen) {
			// Zero-length, non-finite or NaN segment: nothing to scan. NaN
			// coordinates yield NaN lengths, and treating them as empty keeps
			// the sample count bounded.
			continue
		}
		a, b := p[i], p[i+1]
		segmentIntervals, spacing := segmentVisibleIntervals(a, b, cum[i], segLen, visible, tolerance)
		// Merge runs on this segment using its own scan resolution: a gap the
		// scan could not resolve is treated as a tangency, a wider one stays a
		// real break. Using each segment's own spacing keeps a cap hit on one
		// long segment from erasing a resolved occlusion on another.
		segmentIntervals = mergeVisibilityIntervals(segmentIntervals, spacing)
		intervals = append(intervals, segmentIntervals...)
	}
	// Runs from adjacent segments may meet at a shared vertex. Only the
	// rounding difference between the segment end and the next segment start
	// is bridged; a hidden run that spans the vertex stays a break.
	intervals = mergeVisibilityIntervals(intervals, adaptiveIntervalEpsilon)

	var result Paths
	for _, iv := range intervals {
		if iv.end <= iv.start {
			continue
		}
		var path Path
		add := func(v Vector) {
			w := output(v)
			if len(path) > 0 && samePoint(path[len(path)-1], w) {
				return
			}
			path = append(path, w)
		}
		// The refined boundaries.
		add(pathPointAtDistance(p, cum, iv.start))
		// Original vertices that lie strictly inside the run, so the visible
		// sub-path keeps the shape of the input polyline.
		first := sort.Search(len(cum), func(i int) bool { return cum[i] > iv.start+adaptiveIntervalEpsilon })
		last := sort.Search(len(cum), func(i int) bool { return cum[i] >= iv.end-adaptiveIntervalEpsilon }) - 1
		if first < 1 {
			first = 1
		}
		if last > len(p)-1 {
			last = len(p) - 1
		}
		for i := first; i <= last; i++ {
			add(p[i])
		}
		add(pathPointAtDistance(p, cum, iv.end))
		if len(path) > 1 {
			result = append(result, path)
		}
	}
	return result
}

// segmentVisibleIntervals finds the visible ranges on the segment a-b. base is
// the distance of a from the start of the path. The returned interval
// endpoints are in that same path-distance space; the second return value is
// the sample spacing in world units.
func segmentVisibleIntervals(a, b Vector, base, segLen float64, visible VisibleFunc, tolerance float64) ([]visibilityInterval, float64) {
	// Sample at half the tolerance so that an invisible run at least one
	// tolerance wide necessarily contains a sample. The cap keeps the scan
	// bounded when the tolerance is extremely small relative to the segment.
	ratio := 2 * segLen / tolerance
	var n int
	if ratio >= float64(adaptiveMaxSamplesPerSegment) || math.IsInf(ratio, 0) {
		n = adaptiveMaxSamplesPerSegment
	} else {
		n = int(math.Ceil(ratio))
		if n < 1 {
			n = 1
		}
	}
	dt := 1.0 / float64(n)
	spacing := dt * segLen
	sample := func(k int) bool {
		t := float64(k) * dt
		return visible(a.Add(b.Sub(a).MulScalar(t)))
	}

	vis := make([]bool, n+1)
	for k := 0; k <= n; k++ {
		vis[k] = sample(k)
	}

	var result []visibilityInterval
	inside := vis[0]
	start := 0.0
	for k := 0; k < n; k++ {
		if vis[k] == vis[k+1] {
			continue
		}
		t0 := float64(k) * dt
		t1 := float64(k+1) * dt
		tb := bisectTransition(a, b, t0, vis[k], segLen, tolerance, visible, t1)
		d := base + tb*segLen
		if inside {
			result = append(result, visibilityInterval{start, d})
			inside = false
		} else {
			start = d
			inside = true
		}
	}
	if inside {
		result = append(result, visibilityInterval{start, base + segLen})
	}
	return result, spacing
}

// bisectTransition refines a visibility change between tLo (whose visibility
// is vLo) and tHi. It stops when the bracket is no wider than tolerance in
// world units, or when the depth guard is hit, and returns the midpoint.
func bisectTransition(a, b Vector, tLo float64, vLo bool, segLen, tolerance float64, visible VisibleFunc, tHi float64) float64 {
	lo, hi := tLo, tHi
	for depth := 0; depth < adaptiveMaxBisectDepth; depth++ {
		if (hi-lo)*segLen <= tolerance {
			break
		}
		mid := (lo + hi) * 0.5
		if mid == lo || mid == hi {
			break
		}
		if visible(a.Add(b.Sub(a).MulScalar(mid))) == vLo {
			lo = mid
		} else {
			hi = mid
		}
	}
	return (lo + hi) * 0.5
}

// mergeVisibilityIntervals joins runs that meet at a shared path vertex, or
// that are separated by less than epsilon. The latter covers hidden gaps
// narrower than the search resolution: the scan cannot tell them apart from
// a tangency, so treating them as joined is the bounded, consistent choice.
func mergeVisibilityIntervals(intervals []visibilityInterval, epsilon float64) []visibilityInterval {
	if len(intervals) == 0 {
		return nil
	}
	result := make([]visibilityInterval, 0, len(intervals))
	result = append(result, intervals[0])
	for _, iv := range intervals[1:] {
		last := &result[len(result)-1]
		if iv.start <= last.end+epsilon {
			if iv.end > last.end {
				last.end = iv.end
			}
		} else {
			result = append(result, iv)
		}
	}
	return result
}

// pathPointAtDistance returns the point at distance d along the path.
func pathPointAtDistance(p Path, cum []float64, d float64) Vector {
	n := len(p) - 1
	if d <= 0 {
		return p[0]
	}
	if d >= cum[n] {
		return p[n]
	}
	i := sort.SearchFloat64s(cum, d)
	if i <= 0 {
		return p[0]
	}
	if cum[i] == d {
		return p[i]
	}
	// Skip back over any zero-length (duplicate-cumulative) segments so the
	// interpolation never divides by zero.
	j := i
	for j > 0 && cum[j] == cum[j-1] {
		j--
	}
	if j == 0 {
		return p[0]
	}
	segLen := cum[j] - cum[j-1]
	t := (d - cum[j-1]) / segLen
	return p[j-1].Add(p[j].Sub(p[j-1]).MulScalar(t))
}

// samePoint reports whether two path points are close enough to be treated as
// the same vertex. Points here have already been through the same filter, so
// only floating point noise separates a vertex emitted twice.
func samePoint(a, b Vector) bool {
	return a.DistanceSquared(b) <= adaptiveIntervalEpsilon*adaptiveIntervalEpsilon
}
