package main

import "github.com/fogleman/ln/ln"

// This example renders an exploded stack of plates with a parallel
// (orthographic) camera. Unlike Render, an orthographic drawing keeps
// parallel edges parallel and does not shrink with distance, which is what
// technical line art for mechanical parts usually wants.
func main() {
	scene := ln.Scene{}
	for _, z := range []float64{0, 0.6, 1.2} {
		scene.Add(ln.NewCube(ln.Vector{-1, -1, z}, ln.Vector{1, 1, z + 0.2}))
	}
	scene.Add(ln.NewCylinder(0.15, -0.5, 1.4))

	// define camera parameters
	eye := ln.Vector{6, 7, 5}      // camera position
	center := ln.Vector{0, 0, 0.6} // camera looks at
	up := ln.Vector{0, 0, 1}       // up direction

	// define rendering parameters
	width := 1024.0 // rendered width
	height := 768.0 // rendered height (aspect ratio is preserved)
	size := 3.0     // vertical world-space extent mapped to height pixels
	znear := 0.1    // near depth plane, distance along the view direction
	zfar := 100.0   // far depth plane, distance along the view direction
	step := 0.01    // how finely to chop the paths for visibility testing

	// compute 2D paths with a parallel projection camera
	paths := scene.RenderOrthographic(eye, center, up, width, height, size, znear, zfar, step)

	// save the result as a png and an svg
	paths.WriteToPNG("ortho.png", width, height)
	paths.WriteToSVG("ortho.svg", width, height)
}
