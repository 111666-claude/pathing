package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

func BenchmarkPathgridGetCellCost(b *testing.B) {
	p := pathing.NewGrid(pathing.GridConfig{WorldWidth: 1856, WorldHeight: 1856})
	l := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		p.GetCellCost(pathing.GridCoord{14, 5}, l)
	}
}

func BenchmarkPathgridSetCellTile(b *testing.B) {
	p := pathing.NewGrid(pathing.GridConfig{WorldWidth: 1856, WorldHeight: 1856})
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		p.SetCellTile(pathing.GridCoord{14, 5}, 1)
	}
}

func benchLongPathGrid(numCols, numRows int) (*pathing.Grid, pathing.GridLayer, pathing.GridCoord, pathing.GridCoord) {
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})
	// Fill the map with some walls, so the path is not a straight line.
	for y := 0; y < numRows; y++ {
		for x := 0; x < numCols; x++ {
			if x%7 == 0 && y%9 != 0 {
				g.SetCellTile(pathing.GridCoord{X: x, Y: y}, 1)
			}
		}
	}
	l := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	from := pathing.GridCoord{X: 1, Y: 1}
	to := pathing.GridCoord{X: numCols - 3, Y: numRows - 3}
	return g, l, from, to
}

func BenchmarkAStarLongPath(b *testing.B) {
	g, l, from, to := benchLongPathGrid(30, 30)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	if astar.BuildPath(g, from, to, l).Partial {
		b.Fatal("expected a complete path")
	}
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		astar.BuildPath(g, from, to, l)
	}
}

func BenchmarkGridIndexLongPath(b *testing.B) {
	g, l, from, to := benchLongPathGrid(30, 30)
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 8,
		Layer:     l,
	})
	if idx.BuildPath(from, to).Partial {
		b.Fatal("expected a complete path")
	}
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		idx.BuildPath(from, to)
	}
}

func BenchmarkGridIndexHugePath(b *testing.B) {
	// This path is way longer than the AStar's max path length (56),
	// so only the index can build it in one go.
	g, l, from, to := benchLongPathGrid(100, 100)
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 8,
		Layer:     l,
	})
	if idx.BuildPath(from, to).Partial {
		b.Fatal("expected a complete path")
	}
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		idx.BuildPath(from, to)
	}
}
