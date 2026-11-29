package pathing_test

import (
	"fmt"

	"github.com/quasilyte/pathing"
)

func ExampleSimplifyPath() {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * cellSize,
		WorldHeight: 3 * cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})

	// Plain tag 0 costs 1; walls (tag 1) are impassable.
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})

	// A staircase GridPath across an open 3x3 field:
	//
	//	A
	//	  .
	//	    B
	steps := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirDown,
		pathing.DirRight, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	// The four cell steps collapse into two waypoints because the
	// diagonal segment sweeps only traversable, equally cheap cells.
	waypoints := pathing.SimplifyPath(g, start, steps, layer)
	for _, wp := range waypoints {
		fmt.Printf("waypoint: (%.0f, %.0f)\n", wp.X, wp.Y)
	}

	// Closing the center cell makes every A->B diagonal touch a blocked
	// corner, so the direct line is rejected and the bends survive.
	g.SetCellTile(pathing.GridCoord{X: 1, Y: 1}, 1)
	waypoints = pathing.SimplifyPath(g, start, steps, layer)
	fmt.Println("waypoints after blocking the center:", len(waypoints))

	// Output:
	// waypoint: (16, 16)
	// waypoint: (80, 80)
	// waypoints after blocking the center: 4
}
