package pathing

import "testing"

//go:noinline
func simplifyOpenPath(g *Grid, start GridCoord, p GridPath, l GridLayer) []Waypoint {
	return SimplifyPath(g, start, p, l)
}

func BenchmarkSimplifyPathOpen(b *testing.B) {
	const size = 12
	g := NewGrid(GridConfig{WorldWidth: 32 * size, WorldHeight: 32 * size})
	l := MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})

	var dirs []Direction
	for i := 0; i < 28; i++ {
		if i%2 == 0 {
			dirs = append(dirs, DirRight)
		} else {
			dirs = append(dirs, DirDown)
		}
	}
	p := MakeGridPath(dirs...)
	start := GridCoord{X: 1, Y: 1}

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		_ = simplifyOpenPath(g, start, p, l)
	}
}

func BenchmarkSimplifyPathMaze(b *testing.B) {
	const size = 12
	g := NewGrid(GridConfig{WorldWidth: 32 * size, WorldHeight: 32 * size})
	l := MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})

	// Scatter walls so almost no straight folding succeeds and the
	// worst-case per-segment DDA work is exercised.
	for y := 0; y < size; y++ {
		for x := 0; x < size; x++ {
			if (x+y)%3 == 1 {
				g.SetCellTile(GridCoord{X: x, Y: y}, 1)
			}
		}
	}

	var dirs []Direction
	cur := GridCoord{X: 0, Y: 0}
	tryDir := func(d Direction) {
		next := cur.Move(d)
		if next.X < 0 || next.Y < 0 || next.X >= size || next.Y >= size ||
			g.GetCellCost(next, l) == 0 {
			return
		}
		dirs = append(dirs, d)
		cur = next
	}
	for i := 0; i < gridPathMaxLen; i++ {
		tryDir(Direction(i % 4))
	}
	p := MakeGridPath(dirs...)

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		_ = simplifyOpenPath(g, GridCoord{X: 0, Y: 0}, p, l)
	}
}
