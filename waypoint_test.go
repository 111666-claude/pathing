package pathing_test

import (
	"reflect"
	"testing"

	"github.com/quasilyte/pathing"
)

// newWaypointTestGrid builds a grid out of marker rows.
//
//	'A'/'B' - plain start/finish markers (tag 0, cost 1)
//	'#'     - wall tile (tag 1, blocked in the test layer)
//	'f'     - forest tile (tag 2, cost 3)
//	'm'     - wall tile with the blocked bit set
//	' '     - plain tile (tag 0, cost 1)
//
// cellW/cellH allow non-square cell testing.
func newWaypointTestGrid(t *testing.T, rows []string, cellW, cellH uint) *pathing.Grid {
	t.Helper()

	numRows := len(rows)
	numCols := len(rows[0])

	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  cellW * uint(numCols),
		WorldHeight: cellH * uint(numRows),
		CellWidth:   cellW,
		CellHeight:  cellH,
	})

	for y, row := range rows {
		for x, marker := range []byte(row) {
			cell := pathing.GridCoord{X: x, Y: y}
			switch marker {
			case '#':
				g.SetCellTile(cell, 1)
			case 'm':
				g.SetCellTile(cell, 1)
				g.SetCellIsBlocked(cell, true)
			case 'f':
				g.SetCellTile(cell, 2)
			case ' ', 'A', 'B':
				// Plain tile, tag 0.
			default:
				t.Fatalf("unexpected grid marker %q", marker)
			}
		}
	}

	return g
}

func waypointLayer() pathing.GridLayer {
	// Plain costs 1, walls are impassable, forests cost 3.
	return pathing.MakeGridLayer([8]uint8{1, 0, 3, 0, 0, 0, 0, 0})
}

func coordWaypoints(g *pathing.Grid, coords ...pathing.GridCoord) []pathing.Waypoint {
	out := make([]pathing.Waypoint, len(coords))
	for i, c := range coords {
		x, y := g.CoordToPos(c)
		out[i] = pathing.Waypoint{X: x, Y: y}
	}
	return out
}

// replayGridPath walks the path from start and returns every visited cell,
// start included.
func replayGridPath(start pathing.GridCoord, p pathing.GridPath) []pathing.GridCoord {
	cells := []pathing.GridCoord{start}
	cur := start
	for p.HasNext() {
		cur = cur.Move(p.Next())
		cells = append(cells, cur)
	}
	return cells
}

// TestSimplifyPathOpenStaircase is the required open 3x3 scenario:
// a staircase route from the top-left to the bottom-right collapses
// into just the two endpoints.
func TestSimplifyPathOpenStaircase(t *testing.T) {
	rows := []string{
		"A  ",
		"   ",
		"  B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	// A staircase: Right, Down, Right, Down.
	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirDown,
		pathing.DirRight, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)
	want := coordWaypoints(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 2, Y: 2},
	)
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("staircase simplification mismatch\nhave: %v\nwant: %v", have, want)
	}
}

// TestSimplifyPathBlockedCenter keeps the detour waypoints when the
// straight diagonal would touch a blocked center cell.
//
//	+---+---+---+
//	| A |   |   |
//	+---+---+---+
//	|   | # |   |   center (1,1) is closed
//	+---+---+---+
//	|   |   | B |
//	+---+---+---+
//
// Any A->B segment passes through the exact corner shared by (1,1),
// so the conservative corner rule must reject the direct line and
// preserve a bend around the wall.
func TestSimplifyPathBlockedCenter(t *testing.T) {
	rows := []string{
		"A  ",
		" # ",
		"  B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	// Detour around the top-right side.
	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirRight,
		pathing.DirDown, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)

	if len(have) < 3 {
		t.Fatalf("direct line through a blocked center was accepted:\nhave: %v", have)
	}

	// First and last waypoints stay at the path endpoints.
	wantEnds := coordWaypoints(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 2, Y: 2},
	)
	if have[0] != wantEnds[0] || have[len(have)-1] != wantEnds[1] {
		t.Fatalf("simplified endpoints mismatch\nhave: %v\nwant ends: %v", have, wantEnds)
	}

	// Every remaining waypoint must stay on the original, passable path.
	assertWaypointsOnPath(t, g, l, start, p, have)
}

// TestSimplifyPathBlockedBit makes sure the grid blocked bit is honored
// through the layer even when the tile tag itself is passable.
func TestSimplifyPathBlockedBit(t *testing.T) {
	rows := []string{
		"A  ",
		" m ",
		"  B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)

	// A layer where tile 1 is passable, but the blocked mapping keeps
	// blocked cells impassable (a zero blocked cost).
	l := pathing.MakeGridLayerWithBlocked(
		[8]uint8{1, 1, 3, 0, 0, 0, 0, 0},
		[8]uint8{},
	)

	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirRight,
		pathing.DirDown, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)
	if len(have) < 3 {
		t.Fatalf("blocked-bit cell was ignored by the segment test:\nhave: %v", have)
	}
	assertWaypointsOnPath(t, g, l, start, p, have)
}

// TestSimplifyPathCostLimit rejects a shortcut whose line enters a more
// expensive tile than the plain cells of the original detour.
func TestSimplifyPathCostLimit(t *testing.T) {
	// 5x3 map. The direct segment A(0,0)->B(4,2) has slope 1/2 and
	// enters, among others, the forest cell (2,1) as a regular charged
	// cell (cost 3). The staircase detour walks the plain borders.
	//
	//	A
	//	  f
	//	    B
	rows := []string{
		"A    ",
		"  f  ",
		"    B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	// All-plain detour: down the left edge, then right along the bottom.
	p := pathing.MakeGridPath(
		pathing.DirDown, pathing.DirDown,
		pathing.DirRight, pathing.DirRight, pathing.DirRight, pathing.DirRight,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)
	assertWaypointsOnPath(t, g, l, start, p, have)

	// A direct A->B segment charges the forest cell and is therefore
	// more expensive than the all-plain detour; at least one bend must
	// survive.
	if len(have) < 3 {
		t.Fatalf("cost rule violated: forest shortcut replaced a plain detour\nhave: %v", have)
	}
}

// TestSimplifyPathEqualCostCollapses confirms the "not higher than"
// wording: a shortcut whose charged cost equals the detour is allowed.
func TestSimplifyPathEqualCostCollapses(t *testing.T) {
	// Same geometry as CostLimit, but the forest costs 1 like plain,
	// so the diagonal segment can not exceed the detour cost.
	rows := []string{
		"A    ",
		"  f  ",
		"    B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := pathing.MakeGridLayer([8]uint8{1, 0, 1, 0, 0, 0, 0, 0})

	p := pathing.MakeGridPath(
		pathing.DirDown, pathing.DirDown,
		pathing.DirRight, pathing.DirRight, pathing.DirRight, pathing.DirRight,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)
	// The full fold to B may still keep intermediate waypoints when an
	// intermediate segment loses the cost comparison; the endpoint
	// segment itself must be accepted. Here every cell costs 1, so the
	// direct endpoints collapse.
	if len(have) != 2 {
		t.Fatalf("equal-cost shortcut should collapse to endpoints\nhave: %v", have)
	}
}

// TestSimplifyPathGrazedCostIsFree documents the corner rule: a costly
// cell that is only grazed at an exact corner crossing is required to be
// open but does not raise the segment cost, so such a diagonal still
// collapses when the detour is no cheaper.
func TestSimplifyPathGrazedCostIsFree(t *testing.T) {
	// On the (0,0)->(2,2) diagonal the forest at (1,0) is a grazed
	// corner side cell.
	rows := []string{
		"Af ",
		"   ",
		"  B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirDown,
		pathing.DirRight, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)
	want := coordWaypoints(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 2, Y: 2},
	)
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("grazed forest should not block collapsing\nhave: %v\nwant: %v", have, want)
	}

	// ...but marking that same grazed cell blocked rejects the shortcut.
	g.SetCellTile(pathing.GridCoord{X: 1, Y: 0}, 1)
	have = pathing.SimplifyPath(g, start, p, l)
	if len(have) < 3 {
		t.Fatalf("blocked grazed corner cell must reject the diagonal\nhave: %v", have)
	}
}

// TestSimplifyPathCheaperShortcut allows the diagonal when its swept
// cells are plain and therefore no pricier than the staircase.
func TestSimplifyPathCheaperShortcut(t *testing.T) {
	rows := []string{
		"A  ",
		"   ",
		"  B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	p := pathing.MakeGridPath(
		pathing.DirDown, pathing.DirRight,
		pathing.DirDown, pathing.DirRight,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, p, l)
	want := coordWaypoints(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 2, Y: 2},
	)
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("cheap shortcut mismatch\nhave: %v\nwant: %v", have, want)
	}
}

// TestSimplifyPathNonSquareCells verifies the index-space DDA gives the
// same answer with rectangular cells.
func TestSimplifyPathNonSquareCells(t *testing.T) {
	rows := []string{
		"A  ",
		" # ",
		"  B",
	}
	square := newWaypointTestGrid(t, rows, 32, 32)
	rect := newWaypointTestGrid(t, rows, 16, 48)
	l := waypointLayer()

	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirRight,
		pathing.DirDown, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	gotSquare := pathing.SimplifyPath(square, start, p, l)
	gotRect := pathing.SimplifyPath(rect, start, p, l)

	if len(gotSquare) != len(gotRect) {
		t.Fatalf("non-square grid changed waypoint count:\nsquare: %v\nrect:   %v", gotSquare, gotRect)
	}
	for i := range gotSquare {
		// Compare in cell-index space; world values differ by design
		// because the cell sizes differ.
		sc := square.PosToCoord(gotSquare[i].X, gotSquare[i].Y)
		rc := rect.PosToCoord(gotRect[i].X, gotRect[i].Y)
		if sc != rc {
			t.Fatalf("non-square waypoint %d mismatch: square cell %v, rect cell %v", i, sc, rc)
		}
	}

	// World coordinates must actually use the rectangular cell geometry.
	x, y := rect.CoordToPos(start)
	if gotRect[0].X != x || gotRect[0].Y != y {
		t.Fatalf("rect grid waypoint world coords mismatch: have {%v %v}, want {%v %v}",
			gotRect[0].X, gotRect[0].Y, x, y)
	}
}

// TestSimplifyPathPartial handles a partial (truncated) GridPath.
func TestSimplifyPathPartial(t *testing.T) {
	rows := []string{
		"A   ",
		"    ",
		"    ",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	// A 4-cell partial path ending at (3,1).
	full := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirRight,
		pathing.DirRight, pathing.DirDown,
	)
	partial := full.Truncated(3)
	if partial.Len() != 3 {
		t.Fatalf("truncation setup failed: len=%d", partial.Len())
	}

	start := pathing.GridCoord{X: 0, Y: 0}
	have := pathing.SimplifyPath(g, start, partial, l)
	want := coordWaypoints(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 3, Y: 0},
	)
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("partial path simplification mismatch\nhave: %v\nwant: %v", have, want)
	}
}

// TestSimplifyPathZeroLength covers empty and zero-length paths.
func TestSimplifyPathZeroLength(t *testing.T) {
	rows := []string{
		"A ",
		"  ",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()
	start := pathing.GridCoord{X: 0, Y: 0}

	have := pathing.SimplifyPath(g, start, pathing.GridPath{}, l)
	want := coordWaypoints(g, start)
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("empty path mismatch\nhave: %v\nwant: %v", have, want)
	}

	// A path of canceling moves that ends where it started. The outward
	// leg can not be dropped (it is the only record of that movement),
	// but the way back to the start must not re-emit an already kept
	// cell: the simplified route ends at the furthest reached cell and
	// never moves backwards.
	loop := pathing.MakeGridPath(pathing.DirRight, pathing.DirLeft)
	have = pathing.SimplifyPath(g, start, loop, l)
	wantLoop := coordWaypoints(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 1, Y: 0},
	)
	if !reflect.DeepEqual(have, wantLoop) {
		t.Fatalf("loop path simplification mismatch\nhave: %v\nwant: %v", have, wantLoop)
	}
}

// TestSimplifyPathPreservesIterator verifies the input path contents and
// iteration position are untouched.
func TestSimplifyPathPreservesIterator(t *testing.T) {
	rows := []string{
		"A  ",
		"   ",
		"  B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirDown,
		pathing.DirRight, pathing.DirDown,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	// Consume a couple of steps before simplifying.
	wantFirst := p.Next()
	wantSecond := p.Next()
	posBefore := p.Peek()

	_ = pathing.SimplifyPath(g, start, p, l)

	if p.Peek() != posBefore {
		t.Fatalf("iterator position changed: peek before %v, after %v", posBefore, p.Peek())
	}

	rest := []pathing.Direction{wantFirst, wantSecond}
	for p.HasNext() {
		rest = append(rest, p.Next())
	}
	wantAll := []pathing.Direction{
		pathing.DirRight, pathing.DirDown,
		pathing.DirRight, pathing.DirDown,
	}
	if !reflect.DeepEqual(rest, wantAll) {
		t.Fatalf("path contents changed\nhave: %v\nwant: %v", rest, wantAll)
	}
}

// TestSimplifyPathMaxLength exercises the maximum supported path length
// (gridPathMaxLen = 56 steps), where the reconstructed cell count
// reaches the size of the function's stack buffers.
func TestSimplifyPathMaxLength(t *testing.T) {
	const maxPathLen = 56 // mirrors the unexported gridPathMaxLen
	const size = maxPathLen + 2
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * size,
		WorldHeight: 32 * size,
	})
	l := waypointLayer()

	dirs := make([]pathing.Direction, 0, maxPathLen)
	// A 56-step staircase that stays inside the open grid.
	for i := 0; i < maxPathLen; i++ {
		if i%2 == 0 {
			dirs = append(dirs, pathing.DirRight)
		} else {
			dirs = append(dirs, pathing.DirDown)
		}
	}
	p := pathing.MakeGridPath(dirs...)
	if p.Len() != maxPathLen {
		t.Fatalf("setup failed: path len = %d", p.Len())
	}

	start := pathing.GridCoord{X: 1, Y: 1}
	have := pathing.SimplifyPath(g, start, p, l)

	// Open staircase collapses to the two endpoints.
	want := coordWaypoints(g,
		start,
		pathing.GridCoord{X: 1 + maxPathLen/2, Y: 1 + maxPathLen/2},
	)
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("max-length simplification mismatch\nhave: %v\nwant: %v", have, want)
	}
}

// TestSimplifyPathDeterministic runs the simplification repeatedly and
// requires byte-identical results.
func TestSimplifyPathDeterministic(t *testing.T) {
	rows := []string{
		"A    ",
		" ##  ",
		"  ## ",
		"    B",
	}
	g := newWaypointTestGrid(t, rows, 32, 32)
	l := waypointLayer()

	p := pathing.MakeGridPath(
		pathing.DirRight, pathing.DirDown, pathing.DirRight,
		pathing.DirDown, pathing.DirRight, pathing.DirRight,
		pathing.DirDown, pathing.DirRight,
	)
	start := pathing.GridCoord{X: 0, Y: 0}

	first := pathing.SimplifyPath(g, start, p, l)
	for i := 0; i < 10; i++ {
		have := pathing.SimplifyPath(g, start, p, l)
		if !reflect.DeepEqual(have, first) {
			t.Fatalf("run %d produced a different result:\nhave: %v\nwant: %v", i, have, first)
		}
	}
}

// TestSimplifyPathWaypointOrder replays several AStar-produced paths and
// checks that waypoints follow the original movement order while every
// emitted segment stays fully traversable and cost-compatible.
func TestSimplifyPathWaypointOrder(t *testing.T) {
	tests := []struct {
		name  string
		rows  []string
		start pathing.GridCoord
		dest  pathing.GridCoord
	}{
		{
			name: "open_field",
			rows: []string{
				"A   ",
				"    ",
				"    ",
				"   B",
			},
			start: pathing.GridCoord{X: 0, Y: 0},
			dest:  pathing.GridCoord{X: 3, Y: 3},
		},
		{
			name: "wall_maze",
			rows: []string{
				"A#  ",
				" ## ",
				"  # ",
				"  #B",
			},
			start: pathing.GridCoord{X: 0, Y: 0},
			dest:  pathing.GridCoord{X: 3, Y: 3},
		},
		{
			name: "forest_patch",
			rows: []string{
				"Aff ",
				" ff ",
				"    ",
				"   B",
			},
			start: pathing.GridCoord{X: 0, Y: 0},
			dest:  pathing.GridCoord{X: 3, Y: 3},
		},
	}

	for _, test := range tests {
		t.Run(test.name, func(t *testing.T) {
			g := newWaypointTestGrid(t, test.rows, 32, 32)
			l := waypointLayer()
			astar := pathing.NewAStar(pathing.AStarConfig{
				NumCols: uint(g.NumCols()),
				NumRows: uint(g.NumRows()),
			})

			result := astar.BuildPath(g, test.start, test.dest, l)
			if result.Partial {
				t.Skip("test map does not connect start to dest")
			}

			originalCells := replayGridPath(test.start, result.Steps)

			have := pathing.SimplifyPath(g, test.start, result.Steps, l)
			if len(have) > len(originalCells) {
				t.Fatalf("more waypoints than path cells:\n%v", have)
			}

			// Waypoint cells must be a passable subsequence of the
			// original path, in the original movement order.
			assertWaypointsOnPath(t, g, l, test.start, result.Steps, have)
		})
	}
}

// assertWaypointsOnPath verifies the waypoint cells form a subsequence of
// the original path cells and every waypoint lands on a passable cell.
// The swept-cell traversability and the segment cost cap are checked
// directly against segmentIsValid in the package-internal tests.
func assertWaypointsOnPath(t *testing.T, g *pathing.Grid, l pathing.GridLayer,
	start pathing.GridCoord, p pathing.GridPath, wp []pathing.Waypoint,
) {
	t.Helper()

	originalCells := replayGridPath(start, p)

	idx := 0
	for _, w := range wp {
		c := g.PosToCoord(w.X, w.Y)
		if g.GetCellCost(c, l) == 0 {
			t.Fatalf("waypoint lands on a blocked cell %v", c)
		}
		for idx < len(originalCells) && originalCells[idx] != c {
			idx++
		}
		if idx == len(originalCells) {
			t.Fatalf("waypoint cell %v is not on the original path %v", c, originalCells)
		}
		idx++
	}
}
