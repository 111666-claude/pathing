package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

func BenchmarkPathgridGetCellCost(b *testing.B) {
	p := pathing.NewGrid(pathing.GridConfig{WorldWidth: 1856, WorldHeight: 1856})
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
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

func BenchmarkPeriodicAStar(b *testing.B) {
	benchTests := []struct {
		name  string
		grid  []string
		doors map[pathing.GridCoord]pathing.Door
	}{
		{
			name: "corridor_door",
			grid: []string{
				"A  B",
				"x..x",
			},
			doors: map[pathing.GridCoord]pathing.Door{
				{X: 2, Y: 0}: {Period: 4, OpenPhase: 1},
			},
		},
		{
			name: "no_doors",
			grid: []string{
				"A  B",
				"x..x",
			},
		},
		{
			name: "two_doors",
			grid: []string{
				"A   B",
				"x...x",
			},
			doors: map[pathing.GridCoord]pathing.Door{
				{X: 1, Y: 0}: {Period: 3, OpenPhase: 0},
				{X: 3, Y: 0}: {Period: 5, OpenPhase: 2},
			},
		},
	}
	for _, test := range benchTests {
		b.Run(test.name, func(b *testing.B) {
			parseResult := testParseGrid(b, test.grid)
			pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{
				NumCols: uint(parseResult.numCols),
				NumRows: uint(parseResult.numRows),
			})
			g := parseResult.grid
			l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				pathfinder.BuildPath(g, parseResult.start, parseResult.dest, l, 0, test.doors)
			}
		})
	}
}
