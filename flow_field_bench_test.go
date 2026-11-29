package pathing_test

import (
	"fmt"
	"testing"

	"github.com/quasilyte/pathing"
)

func BenchmarkFlowFieldBuild(b *testing.B) {
	// Build a 96x96 grid with some walls and varied movement costs.
	const size = 96
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  size * 32,
		WorldHeight: size * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	for y := 0; y < size; y += 8 {
		for x := 0; x < size; x++ {
			g.SetCellTile(pathing.GridCoord{X: x, Y: y}, 1)
		}
	}
	for y := 0; y < size; y++ {
		for x := 0; x < size; x += 5 {
			g.SetCellTile(pathing.GridCoord{X: x, Y: y}, uint8((x/5)%3+1))
		}
	}

	target := pathing.GridCoord{X: size / 2, Y: size / 2}
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: size, NumRows: size})

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		ff.Build(g, target, l)
	}
}

func BenchmarkFlowFieldQuery(b *testing.B) {
	// Build the field once, then measure the per-start query cost.
	const size = 96
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  size * 32,
		WorldHeight: size * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	target := pathing.GridCoord{X: size / 2, Y: size / 2}
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: size, NumRows: size})
	if !ff.Build(g, target, l) {
		b.Fatal("Build failed")
	}

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		c := pathing.GridCoord{X: (i * 7) % size, Y: (i * 13) % size}
		_, _ = ff.Cost(c)
		_, _ = ff.Next(c)
	}
}

func BenchmarkFlowFieldVsAStarManyStarts(b *testing.B) {
	// Compare resolving many starts for the same target:
	// one flow field build versus one A* run per start.
	const size = 96
	const numStarts = 256

	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  size * 32,
		WorldHeight: size * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	target := pathing.GridCoord{X: size / 2, Y: size / 2}

	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: size, NumRows: size})
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: size, NumRows: size})

	b.Run("flow_field", func(b *testing.B) {
		for i := 0; i < b.N; i++ {
			ff.Build(g, target, l)
			for j := 0; j < numStarts; j++ {
				c := pathing.GridCoord{X: (j * 7) % size, Y: (j * 13) % size}
				_, _ = ff.Cost(c)
				_, _ = ff.Next(c)
			}
		}
	})

	b.Run("astar_per_start", func(b *testing.B) {
		for i := 0; i < b.N; i++ {
			for j := 0; j < numStarts; j++ {
				c := pathing.GridCoord{X: (j * 7) % size, Y: (j * 13) % size}
				r := astar.BuildPath(g, c, target, l)
				_ = r.Cost
			}
		}
	})
}

func ExampleFlowField() {
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  4 * 32,
		WorldHeight: 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1})

	target := pathing.GridCoord{X: 3, Y: 0}
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	if ff.Build(g, target, l) {
		for x := 0; x < 4; x++ {
			c := pathing.GridCoord{X: x, Y: 0}
			cost, _ := ff.Cost(c)
			dir, ok := ff.Next(c)
			fmt.Println(c, cost, dir, ok)
		}
	}
	// Output:
	// {0 0} 3 Right true
	// {1 0} 2 Right true
	// {2 0} 1 Right true
	// {3 0} 0 None false
}
