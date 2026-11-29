package pathing_test

import (
	"strings"
	"testing"

	"github.com/quasilyte/pathing"
)

// testVisibilityGrid builds a grid from a text map.
// 'x' marks a wall (opaque) cell, everything else is free.
func testVisibilityGrid(tb testing.TB, m []string) *pathing.Grid {
	tb.Helper()

	numCols := len(m[0])
	numRows := len(m)
	grid := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})
	for y := 0; y < numRows; y++ {
		for x := 0; x < numCols; x++ {
			if m[y][x] == 'x' {
				grid.SetCellTile(pathing.GridCoord{X: x, Y: y}, 1)
			}
		}
	}
	return grid
}

func testVisibleSet(cells []pathing.GridCoord) map[pathing.GridCoord]bool {
	set := make(map[pathing.GridCoord]bool, len(cells))
	for _, c := range cells {
		set[c] = true
	}
	return set
}

func TestVisibleCellsWallInFront(t *testing.T) {
	// A fixed 5x5 sample: the observer A is at {1,2}, there is a single
	// wall cell x right in front of it at {2,2}.
	//
	//   . . . . .
	//   . . . . .
	//   . A x . .   A is the observer, x is the wall
	//   . . . . .
	//   . . . . .
	m := []string{
		".....",
		".....",
		".Ax..",
		".....",
		".....",
	}
	grid := testVisibilityGrid(t, m)
	opaque := func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 }

	origin := pathing.GridCoord{X: 1, Y: 2}
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 4,
		Opaque: opaque,
	})
	visible := testVisibleSet(cells)

	// The origin cell is always visible.
	if !visible[origin] {
		t.Fatalf("%v origin is not reported as visible", origin)
	}

	// The wall cell itself is visible.
	wall := pathing.GridCoord{X: 2, Y: 2}
	if !visible[wall] {
		t.Fatalf("%v wall is not reported as visible", wall)
	}

	// The cells that are straight behind the wall are hidden.
	for _, c := range []pathing.GridCoord{
		{X: 3, Y: 2},
		{X: 4, Y: 2},
	} {
		if visible[c] {
			t.Fatalf("%v is reported as visible behind the wall", c)
		}
	}

	// The cells that are not behind the wall are still visible.
	for _, c := range []pathing.GridCoord{
		{X: 1, Y: 0}, {X: 1, Y: 1}, {X: 1, Y: 3}, {X: 1, Y: 4},
		{X: 0, Y: 0}, {X: 0, Y: 1}, {X: 0, Y: 2}, {X: 0, Y: 3}, {X: 0, Y: 4},
		{X: 2, Y: 1}, {X: 2, Y: 3},
		{X: 3, Y: 0}, {X: 3, Y: 4},
	} {
		if !visible[c] {
			t.Fatalf("%v is not visible, but it is not behind the wall", c)
		}
	}

	// The result must be sorted in a row-major order.
	for i := 1; i < len(cells); i++ {
		prev := cells[i-1]
		cur := cells[i]
		if prev.Y > cur.Y || (prev.Y == cur.Y && prev.X >= cur.X) {
			t.Fatalf("result is not sorted: %v goes before %v", prev, cur)
		}
	}
}

func TestVisibleCellsRadiusZero(t *testing.T) {
	grid := testVisibilityGrid(t, []string{
		"....",
		".x..",
		"....",
	})

	origin := pathing.GridCoord{X: 1, Y: 1}
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 0,
		Opaque: func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 },
	})
	if len(cells) != 1 || cells[0] != origin {
		t.Fatalf("radius 0: have %v, want [%v]", cells, origin)
	}

	// Negative radius is treated as 0.
	cells = grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: -5,
		Opaque: func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 },
	})
	if len(cells) != 1 || cells[0] != origin {
		t.Fatalf("negative radius: have %v, want [%v]", cells, origin)
	}
}

func TestVisibleCellsEdges(t *testing.T) {
	// The observer is in the top-left corner; all directions are clipped
	// by the map borders.
	grid := testVisibilityGrid(t, []string{
		"...",
		"...",
		"...",
	})
	origin := pathing.GridCoord{X: 0, Y: 0}
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 10,
		Opaque: func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 },
	})
	visible := testVisibleSet(cells)
	if len(visible) != 9 {
		t.Fatalf("expected the whole 3x3 grid to be visible, got %v", cells)
	}
	for y := 0; y < 3; y++ {
		for x := 0; x < 3; x++ {
			c := pathing.GridCoord{X: x, Y: y}
			if !visible[c] {
				t.Fatalf("%v is not visible from the corner", c)
			}
		}
	}
	// No out-of-bounds cells must be reported.
	for _, c := range cells {
		if c.X < 0 || c.X > 2 || c.Y < 0 || c.Y > 2 {
			t.Fatalf("%v is out of bounds", c)
		}
	}
}

func TestVisibleCellsCorner(t *testing.T) {
	// Two walls that form a sealed corner hide the cell that is located
	// behind that corner, even though the diagonal cell itself is free.
	sealed := testVisibilityGrid(t, []string{
		"..x",
		".x.",
		"x..",
	})
	origin := pathing.GridCoord{X: 0, Y: 0}
	opaqueFromTile := func(g *pathing.Grid) pathing.OpaqueFunc {
		return func(c pathing.GridCoord) bool { return g.GetCellTile(c) == 1 }
	}
	cells := sealed.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 3,
		Opaque: opaqueFromTile(sealed),
	})
	if testVisibleSet(cells)[pathing.GridCoord{X: 2, Y: 2}] {
		t.Fatalf("corner cell {2,2} is visible through a sealed corner")
	}

	// Only one of the two corner walls. The diagonal gap is not sealed,
	// so the cell behind the corner is visible.
	open := testVisibilityGrid(t, []string{
		"..x",
		"...",
		"...",
	})
	cells = open.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 3,
		Opaque: opaqueFromTile(open),
	})
	if !testVisibleSet(cells)[pathing.GridCoord{X: 2, Y: 2}] {
		t.Fatalf("corner cell {2,2} is hidden by a single wall")
	}

	// A wall that is located right on the diagonal hides the cell behind it.
	// It's the same "a wall hides what is behind it" rule as for the straight lines.
	direct := testVisibilityGrid(t, []string{
		"...",
		".x.",
		"...",
	})
	cells = direct.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 3,
		Opaque: opaqueFromTile(direct),
	})
	if testVisibleSet(cells)[pathing.GridCoord{X: 2, Y: 2}] {
		t.Fatalf("corner cell {2,2} is visible behind the {1,1} wall")
	}
	// The diagonal wall itself is visible.
	if !testVisibleSet(cells)[pathing.GridCoord{X: 1, Y: 1}] {
		t.Fatalf("diagonal wall {1,1} is not visible")
	}
}

func TestVisibleCellsSymmetry(t *testing.T) {
	m := []string{
		".....",
		".x.x.",
		"..x..",
		".x.x.",
		".....",
	}
	grid := testVisibilityGrid(t, m)
	opaque := func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 }
	config := pathing.VisibleCellsConfig{Radius: 4, Opaque: opaque}

	for y := 0; y < len(m); y++ {
		for x := 0; x < len(m[0]); x++ {
			a := pathing.GridCoord{X: x, Y: y}
			config.Origin = a
			aSees := testVisibleSet(grid.VisibleCells(config))
			for other := range aSees {
				config.Origin = other
				bSees := testVisibleSet(grid.VisibleCells(config))
				if !bSees[a] {
					t.Fatalf("asymmetry: %v sees %v, but not the other way around", a, other)
				}
			}
		}
	}
}

func TestVisibleCellsWallHugging(t *testing.T) {
	// The observer walks directly below a wall segment.
	// The corridor cells that run parallel to the wall stay visible,
	// while the cell that is straight behind the wall does not.
	m := []string{
		"........",
		"........",
		"...xxxx.",
		"........",
		"........",
	}
	grid := testVisibilityGrid(t, m)
	opaque := func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 }
	origin := pathing.GridCoord{X: 3, Y: 3} // Directly below the {3,2} wall cell.
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 4,
		Opaque: opaque,
	})
	visible := testVisibleSet(cells)

	// The wall cell right in front is visible.
	if !visible[pathing.GridCoord{X: 3, Y: 2}] {
		t.Fatalf("wall cell {3,2} is not visible")
	}
	// The cell straight behind the wall is hidden.
	if visible[pathing.GridCoord{X: 3, Y: 1}] {
		t.Fatalf("cell {3,1} is visible behind the wall")
	}
	// The cells that run parallel to the wall are visible.
	for _, c := range []pathing.GridCoord{
		{X: 0, Y: 3},
		{X: 1, Y: 3},
		{X: 2, Y: 3},
		{X: 4, Y: 3},
		{X: 5, Y: 3},
		{X: 6, Y: 3},
	} {
		if !visible[c] {
			t.Fatalf("corridor cell %v is not visible", c)
		}
	}
	// The wall cells that are not hidden behind another wall cell are visible.
	for _, c := range []pathing.GridCoord{
		{X: 3, Y: 2},
		{X: 4, Y: 2},
	} {
		if !visible[c] {
			t.Fatalf("wall cell %v is not visible", c)
		}
	}
}

func TestVisibleCellsOpaqueFromLayer(t *testing.T) {
	// A wall is a passability property here, not a blocked bit.
	m := []string{
		".....",
		"..x..",
		".....",
	}
	grid := testVisibilityGrid(t, m)
	// Tile 1 (walls) costs 0, everything else costs 1.
	l := pathing.MakeGridLayer([8]uint8{0: 1, 1: 0})
	opaque := pathing.OpaqueFromLayer(grid, l)

	origin := pathing.GridCoord{X: 0, Y: 1}
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 4,
		Opaque: opaque,
	})
	visible := testVisibleSet(cells)
	if !visible[pathing.GridCoord{X: 2, Y: 1}] {
		t.Fatalf("the layer-defined wall is not visible")
	}
	if visible[pathing.GridCoord{X: 3, Y: 1}] {
		t.Fatalf("the cell behind the layer-defined wall is visible")
	}
}

func TestVisibleCellsDoesNotModifyGrid(t *testing.T) {
	m := []string{
		".....",
		".x.x.",
		"A..x.",
		".x.x.",
		".....",
	}
	grid := testVisibilityGrid(t, m)

	snapshot := make([]uint8, 0, len(m)*len(m[0]))
	for y := 0; y < len(m); y++ {
		for x := 0; x < len(m[0]); x++ {
			tag, blocked := grid.GetCellTile2(pathing.GridCoord{X: x, Y: y})
			snapshot = append(snapshot, tag|boolBit(blocked))
		}
	}

	origin := pathing.GridCoord{X: 0, Y: 2}
	opaque := func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 }
	grid.VisibleCells(pathing.VisibleCellsConfig{Origin: origin, Radius: 10, Opaque: opaque})

	i := 0
	for y := 0; y < len(m); y++ {
		for x := 0; x < len(m[0]); x++ {
			tag, blocked := grid.GetCellTile2(pathing.GridCoord{X: x, Y: y})
			if have := tag | boolBit(blocked); have != snapshot[i] {
				t.Fatalf("grid cell %v was modified by the query", pathing.GridCoord{X: x, Y: y})
			}
			i++
		}
	}

	// The pathfinding result must stay the same as well.
	l := pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})
	bfs := pathing.NewGreedyBFS(pathing.GreedyBFSConfig{NumCols: uint(grid.NumCols()), NumRows: uint(grid.NumRows())})
	from := pathing.GridCoord{X: 0, Y: 2}
	to := pathing.GridCoord{X: 4, Y: 2}
	want := bfs.BuildPath(grid, from, to, l).Steps.String()
	grid.VisibleCells(pathing.VisibleCellsConfig{Origin: from, Radius: 10, Opaque: opaque})
	have := bfs.BuildPath(grid, from, to, l).Steps.String()
	if have != want {
		t.Fatalf("pathfinding changed after the query: have %s, want %s", have, want)
	}
}

func TestVisibleCellsAppend(t *testing.T) {
	grid := testVisibilityGrid(t, []string{
		"...",
		"...",
		"...",
	})
	opaque := func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 }
	dst := []pathing.GridCoord{{X: -100, Y: -100}}
	result := grid.AppendVisibleCells(dst, pathing.VisibleCellsConfig{
		Origin: pathing.GridCoord{X: 1, Y: 1},
		Radius: 1,
		Opaque: opaque,
	})
	if len(result) != len(dst)+9 {
		t.Fatalf("append: have %d cells, want %d", len(result), len(dst)+9)
	}
	if result[0] != dst[0] {
		t.Fatalf("append modified the prefix: have %v, want %v", result[0], dst[0])
	}
}

func TestVisibleCellsOutOfBoundsOrigin(t *testing.T) {
	grid := testVisibilityGrid(t, []string{
		"...",
		"...",
		"...",
	})
	origin := pathing.GridCoord{X: -1, Y: -1}
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 3,
		Opaque: func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 },
	})
	if len(cells) != 1 || cells[0] != origin {
		t.Fatalf("out-of-bounds origin: have %v, want [%v]", cells, origin)
	}
}

func TestVisibleCellsMapRender(t *testing.T) {
	// A visual sanity check for a narrow corridor.
	// The observer is at the left side; the corridor walls hide
	// the bottom-right part of the map.
	m := []string{
		"........",
		"..xx....",
		"..xx....",
		"....xx..",
		"....xx..",
	}
	grid := testVisibilityGrid(t, m)
	opaque := func(c pathing.GridCoord) bool { return grid.GetCellTile(c) == 1 }
	origin := pathing.GridCoord{X: 0, Y: 2}
	cells := grid.VisibleCells(pathing.VisibleCellsConfig{
		Origin: origin,
		Radius: 7,
		Opaque: opaque,
	})
	visible := testVisibleSet(cells)

	rows := make([]string, len(m))
	for y := range m {
		var sb strings.Builder
		for x := range m[y] {
			switch {
			case m[y][x] == 'x':
				sb.WriteByte('x')
			case visible[pathing.GridCoord{X: x, Y: y}]:
				sb.WriteByte('.')
			default:
				sb.WriteByte(' ')
			}
		}
		rows[y] = sb.String()
	}
	t.Logf("visibility map:\n%s", strings.Join(rows, "\n"))
}

func boolBit(v bool) uint8 {
	if v {
		return 8
	}
	return 0
}
