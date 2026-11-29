package pathing_test

import (
	"fmt"

	"github.com/quasilyte/pathing"
)

func ExampleArticulationFinder() {
	// A 1x5 corridor: every inner cell is a single-cell bottleneck.
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * 5,
		WorldHeight: 32,
	})
	for x := 0; x < g.NumCols(); x++ {
		g.SetCellTile(pathing.GridCoord{X: x, Y: 0}, 1)
	}
	layer := pathing.MakeGridLayer([8]uint8{1: 1})

	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	for _, point := range finder.FindArticulationPoints(g, layer) {
		fmt.Printf("cut cell %+v in region %d\n", point.Coord, point.Region)
	}
	// Output:
	// cut cell {X:1 Y:0} in region 0
	// cut cell {X:2 Y:0} in region 0
	// cut cell {X:3 Y:0} in region 0
}
