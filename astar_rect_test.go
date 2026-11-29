package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

// newRectTestGrid builds a grid out of marker rows.
//
//	'#' - wall tile (tag 1, cost 0 in the default layers)
//	'f' - forest tile (tag 2)
//	' ' - plain tile (tag 0)
//
// The default tile tag is 0, so plain cells need no writes.
func newRectTestGrid(t *testing.T, rows []string) *pathing.Grid {
	t.Helper()

	numRows := len(rows)
	numCols := len(rows[0])

	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})

	for y, row := range rows {
		for x, marker := range []byte(row) {
			cell := pathing.GridCoord{X: x, Y: y}
			switch marker {
			case '#':
				g.SetCellTile(cell, 1)
			case 'f':
				g.SetCellTile(cell, 2)
			case ' ':
				// Plain tile, tag 0.
			default:
				t.Fatalf("unexpected grid marker %q", marker)
			}
		}
	}

	return g
}

func rectLayer(plain, forest uint8) pathing.GridLayer {
	return pathing.MakeGridLayer([8]uint8{plain, 0, forest, 0, 0, 0, 0, 0})
}

// assertFootprintPath replays the path while moving a w*h footprint and
// fails if any intermediate placement leaves the grid or covers a blocked cell.
func assertFootprintPath(t *testing.T, g *pathing.Grid, from pathing.GridCoord, w, h uint, l pathing.GridLayer, r pathing.BuildPathResult) {
	t.Helper()

	pos := from
	steps := 0
	for r.Steps.HasNext() {
		pos = pos.Move(r.Steps.Next())
		steps++

		for dy := uint(0); dy < h; dy++ {
			for dx := uint(0); dx < w; dx++ {
				cell := pathing.GridCoord{X: pos.X + int(dx), Y: pos.Y + int(dy)}
				if g.GetCellCost(cell, l) == 0 {
					t.Fatalf("step %d places the %dx%d footprint on a blocked cell %v", steps, w, h, cell)
				}
			}
		}
	}

	if pos != r.Finish {
		t.Fatalf("replayed path ends at %v, but result.Finish is %v", pos, r.Finish)
	}
}

// TestAStarRectCorridor covers the required 5x3 map where only the middle
// row is open: a 1x1 actor crosses it while a 2x2 actor can not enter.
func TestAStarRectCorridor(t *testing.T) {
	rows := []string{
		"#####",
		"     ",
		"#####",
	}
	g := newRectTestGrid(t, rows)
	l := rectLayer(1, 2)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})

	from := pathing.GridCoord{X: 0, Y: 1}
	to := pathing.GridCoord{X: 4, Y: 1}

	// A 1x1 actor walks the single open row straight to the goal.
	r := astar.BuildPathRect(g, from, to, 1, 1, l)
	if r.Partial {
		t.Fatalf("1x1 actor: expected a complete path, got partial (finish=%v)", r.Finish)
	}
	if r.Finish != to {
		t.Fatalf("1x1 actor: expected finish %v, got %v", to, r.Finish)
	}
	if r.Steps.Len() != 4 {
		t.Fatalf("1x1 actor: expected 4 steps, got %d (%s)", r.Steps.Len(), r.Steps.String())
	}
	if r.Cost != 4 {
		t.Fatalf("1x1 actor: expected cost 4, got %d", r.Cost)
	}
	assertFootprintPath(t, g, from, 1, 1, l, r)

	// A 2x2 actor can not be placed anywhere in the one-cell-high corridor:
	// an anchor on the open row still covers the wall row below it.
	for _, start := range []pathing.GridCoord{
		{X: 0, Y: 0}, // covers the top wall row
		{X: 0, Y: 1}, // covers the bottom wall row
	} {
		r := astar.BuildPathRect(g, start, to, 2, 2, l)
		if !r.Partial {
			t.Fatalf("2x2 actor at %v: expected a partial result", start)
		}
		if r.Finish != pathing.UnsetCoord {
			t.Fatalf("2x2 actor at %v: expected UnsetCoord finish, got %v", start, r.Finish)
		}
		if r.Steps.Len() != 0 {
			t.Fatalf("2x2 actor at %v: expected no steps, got %s", start, r.Steps.String())
		}
	}
}

// TestAStarRectCosts checks the step cost rule (max cell cost of the new
// footprint) under two different terrain cost layers, with hand-computed totals.
func TestAStarRectCosts(t *testing.T) {
	// A single-row corridor forces the horizontal 2x1 actor to take the
	// straight route: it has no second row to detour into.
	// Terrain per column: plain, plain, forest, forest, plain.
	rows := []string{
		"  ff ",
	}
	g := newRectTestGrid(t, rows)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 3, Y: 0}

	// A 2x1 actor occupies two adjacent cells. Each step is charged with
	// the highest cost among the two cells of its new placement.
	cases := []struct {
		layer    pathing.GridLayer
		wantCost int
	}{
		// plain=1, forest=5: anchors 1,2,3 each cover a forest -> 5+5+5.
		{layer: rectLayer(1, 5), wantCost: 15},
		// plain=2, forest=17: 17+17+17.
		{layer: rectLayer(2, 17), wantCost: 51},
	}

	for _, tc := range cases {
		r := astar.BuildPathRect(g, from, to, 2, 1, tc.layer)
		if r.Partial {
			t.Fatalf("expected complete path, got partial (finish=%v)", r.Finish)
		}
		if r.Steps.Len() != 3 {
			t.Fatalf("expected 3 steps, got %d (%s)", r.Steps.Len(), r.Steps.String())
		}
		if r.Cost != tc.wantCost {
			t.Fatalf("expected cost %d, got %d", tc.wantCost, r.Cost)
		}
		assertFootprintPath(t, g, from, 2, 1, tc.layer, r)
	}

	// Same map, a 1x1 actor: full per-cell sums, and the rect result
	// must match the single-cell BuildPath exactly.
	oneCellCases := []struct {
		layer    pathing.GridLayer
		wantCost int
	}{
		{layer: rectLayer(1, 5), wantCost: 12},  // 1+5+5+1
		{layer: rectLayer(2, 17), wantCost: 38}, // 2+17+17+2
	}

	oneTo := pathing.GridCoord{X: 4, Y: 0}
	for _, tc := range oneCellCases {
		rect := astar.BuildPathRect(g, from, oneTo, 1, 1, tc.layer)
		plain := astar.BuildPath(g, from, oneTo, tc.layer)

		if rect.Cost != tc.wantCost {
			t.Fatalf("1x1 rect: expected cost %d, got %d", tc.wantCost, rect.Cost)
		}
		if rect.Cost != plain.Cost || rect.Finish != plain.Finish || rect.Partial != plain.Partial {
			t.Fatalf("1x1 rect result %+v does not match BuildPath result %+v", rect, plain)
		}
		if rect.Steps.Len() != plain.Steps.Len() {
			t.Fatalf("1x1 rect path len %d does not match BuildPath len %d", rect.Steps.Len(), plain.Steps.Len())
		}
		for i := 0; i < plain.Steps.Len(); i++ {
			if rect.Steps.Get(i) != plain.Steps.Get(i) {
				t.Fatalf("1x1 rect step %d = %v, want %v", i, rect.Steps.Get(i), plain.Steps.Get(i))
			}
		}
	}
}

// TestAStarRectInvalidArgs covers zero-sized actors and footprints that do
// not fit the grid or cover non-traversable cells at the endpoints.
func TestAStarRectInvalidArgs(t *testing.T) {
	rows := []string{
		"     ",
		"     ",
		"     ",
	}
	g := newRectTestGrid(t, rows)
	l := rectLayer(1, 2)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 2}

	for _, size := range []struct{ w, h uint }{
		{0, 1},
		{1, 0},
		{0, 0},
	} {
		r := astar.BuildPathRect(g, from, to, size.w, size.h, l)
		if !r.Partial || r.Finish != pathing.UnsetCoord || r.Steps.Len() != 0 {
			t.Fatalf("size %dx%d: expected partial/UnsetCoord/empty, got %+v", size.w, size.h, r)
		}
	}

	// 2x2 anchor at the right/bottom edges crosses the grid border.
	for _, goal := range []pathing.GridCoord{
		{X: 4, Y: 0}, // crosses the right edge
		{X: 0, Y: 2}, // crosses the bottom edge
		{X: 4, Y: 2}, // crosses both
	} {
		r := astar.BuildPathRect(g, from, goal, 2, 2, l)
		if !r.Partial || r.Finish != pathing.UnsetCoord || r.Steps.Len() != 0 {
			t.Fatalf("goal %v: expected partial/UnsetCoord/empty, got %+v", goal, r)
		}
	}

	// An invalid start is reported the same way even when the goal is fine.
	badStart := pathing.GridCoord{X: 4, Y: 2}
	r := astar.BuildPathRect(g, badStart, from, 2, 2, l)
	if !r.Partial || r.Finish != pathing.UnsetCoord || r.Steps.Len() != 0 {
		t.Fatalf("bad start: expected partial/UnsetCoord/empty, got %+v", r)
	}

	// A valid from == to is an empty, complete path.
	r = astar.BuildPathRect(g, from, from, 2, 2, l)
	if r.Partial || r.Finish != from || r.Steps.Len() != 0 || r.Cost != 0 {
		t.Fatalf("from==to: expected empty complete path, got %+v", r)
	}
}

// TestAStarRectBlocked verifies dynamic blocked bits and layer-specific
// blocked-tile costs without any search-state rebuilding.
func TestAStarRectBlocked(t *testing.T) {
	l := rectLayer(1, 2)
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 5, NumRows: 3})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 0}

	// On an open 5x3 grid, blocking the middle cell of the direct route
	// forces the 1x1 actor to detour one row down.
	open := newRectTestGrid(t, []string{
		"     ",
		"     ",
		"     ",
	})
	open.SetCellIsBlocked(pathing.GridCoord{X: 2, Y: 0}, true)

	r := astar.BuildPathRect(open, from, to, 1, 1, l)
	if r.Partial {
		t.Fatalf("expected detour path, got partial (finish=%v)", r.Finish)
	}
	if r.Steps.Len() != 6 {
		t.Fatalf("expected 6 detour steps, got %d (%s)", r.Steps.Len(), r.Steps.String())
	}
	if r.Cost != 6 {
		t.Fatalf("expected detour cost 6, got %d", r.Cost)
	}
	assertFootprintPath(t, open, from, 1, 1, l, r)

	// A vertical 1x2 actor can not cross a column blocked in both of its
	// rows: the result is a partial path stopping at the last reachable anchor.
	open.SetCellIsBlocked(pathing.GridCoord{X: 2, Y: 1}, true)

	verticalFrom := pathing.GridCoord{X: 0, Y: 0}
	verticalTo := pathing.GridCoord{X: 4, Y: 0}
	r = astar.BuildPathRect(open, verticalFrom, verticalTo, 1, 2, l)
	if !r.Partial {
		t.Fatalf("cut column: expected partial path, got complete")
	}
	if r.Finish != (pathing.GridCoord{X: 1, Y: 0}) {
		t.Fatalf("cut column: expected stop at {1 0}, got %v", r.Finish)
	}
	assertFootprintPath(t, open, verticalFrom, 1, 2, l, r)

	// In a single-row corridor there is nowhere to detour, so a layer that
	// assigns a cost to blocked tiles is the only way through. The search
	// reads the grid live: no per-step graph rebuilding is needed.
	corridor := newRectTestGrid(t, []string{
		"#####",
		"     ",
		"#####",
	})
	corridor.SetCellIsBlocked(pathing.GridCoord{X: 2, Y: 1}, true)

	blockedLayer := pathing.MakeGridLayerWithBlocked(
		[8]uint8{1, 0, 0, 0, 0, 0, 0, 0},
		[8]uint8{10, 0, 0, 0, 0, 0, 0, 0},
	)

	// On the normal layer the blocked bit means impassable: no way through.
	r = astar.BuildPathRect(corridor, pathing.GridCoord{X: 0, Y: 1}, pathing.GridCoord{X: 4, Y: 1}, 1, 1, l)
	if !r.Partial {
		t.Fatalf("corridor with blocked cell: expected partial path, got complete")
	}

	// On the blocked-cost layer the same cell costs 10 and the path goes straight.
	r = astar.BuildPathRect(corridor, pathing.GridCoord{X: 0, Y: 1}, pathing.GridCoord{X: 4, Y: 1}, 1, 1, blockedLayer)
	if r.Partial {
		t.Fatalf("blocked-cost layer: expected complete path, got partial")
	}
	if r.Steps.Len() != 4 {
		t.Fatalf("blocked-cost layer: expected straight 4 steps, got %d (%s)", r.Steps.Len(), r.Steps.String())
	}
	// Steps into x1(1), x2(10), x3(1), x4(1).
	if r.Cost != 13 {
		t.Fatalf("blocked-cost layer: expected cost 13, got %d", r.Cost)
	}

	// Clearing the blocked bit restores the straight route on the normal layer.
	corridor.SetCellIsBlocked(pathing.GridCoord{X: 2, Y: 1}, false)
	r = astar.BuildPathRect(corridor, pathing.GridCoord{X: 0, Y: 1}, pathing.GridCoord{X: 4, Y: 1}, 1, 1, l)
	if r.Partial || r.Steps.Len() != 4 || r.Cost != 4 {
		t.Fatalf("after unblock: expected straight cost-4 path, got %+v", r)
	}
}

// TestAStarRectLayerDifference verifies that the same grid yields different
// reachability under different GridLayer values.
func TestAStarRectLayerDifference(t *testing.T) {
	// A vertical wall of tag-1 tiles splits the map in the middle.
	rows := []string{
		"  #  ",
		"  #  ",
		"  #  ",
	}
	g := newRectTestGrid(t, rows)

	normalLayer := rectLayer(1, 2) // tag 1 has cost 0: wall
	flyingLayer := pathing.MakeGridLayer([8]uint8{1, 3, 2, 0, 0, 0, 0, 0})

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 3, Y: 0}

	// A 2x1 actor can not squeeze past the wall on the normal layer,
	// and can not stand on it either.
	r := astar.BuildPathRect(g, from, to, 2, 1, normalLayer)
	if !r.Partial {
		t.Fatalf("normal layer: expected partial path, got complete")
	}
	assertFootprintPath(t, g, from, 2, 1, normalLayer, r)

	// On the flying layer tag 1 has cost 3, so the same actor crosses.
	r = astar.BuildPathRect(g, from, to, 2, 1, flyingLayer)
	if r.Partial {
		t.Fatalf("flying layer: expected complete path, got partial")
	}
	if r.Steps.Len() != 3 {
		t.Fatalf("flying layer: expected 3 steps, got %d (%s)", r.Steps.Len(), r.Steps.String())
	}
	// Anchor placements: x1 covers plain(1)+wall(3)=3, x2 covers wall(3)+plain(1)=3,
	// x3 covers plain(1)+plain(1)=1 -> total 7.
	if r.Cost != 7 {
		t.Fatalf("flying layer: expected cost 7, got %d", r.Cost)
	}
	assertFootprintPath(t, g, from, 2, 1, flyingLayer, r)
}

// TestAStarRectDeterministic runs the same sized search repeatedly on one
// reused AStar instance and requires identical, valid results every time.
func TestAStarRectDeterministic(t *testing.T) {
	// A single wall cell in the top row blocks the straight route.
	// A 2x2 actor has to step down, pass below the wall, then climb back.
	rows := []string{
		"  #   ",
		"      ",
		"      ",
	}
	g := newRectTestGrid(t, rows)
	l := rectLayer(1, 5)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 0}

	var first pathing.BuildPathResult
	for i := 0; i < 10; i++ {
		r := astar.BuildPathRect(g, from, to, 2, 2, l)
		if r.Partial {
			t.Fatalf("iteration %d: expected complete path, got partial", i)
		}
		if i == 0 {
			first = r
			continue
		}
		if r.Cost != first.Cost || r.Finish != first.Finish || r.Steps.Len() != first.Steps.Len() {
			t.Fatalf("iteration %d result %+v differs from first %+v", i, r, first)
		}
		for s := 0; s < first.Steps.Len(); s++ {
			if r.Steps.Get(s) != first.Steps.Get(s) {
				t.Fatalf("iteration %d step %d differs", i, s)
			}
		}
		assertFootprintPath(t, g, from, 2, 2, l, r)
	}
}

// TestAStarRectBlockedDestination documents how a blocked destination is
// reported: BuildPath falls back to the tile next to the goal, whereas
// BuildPathRect rejects the endpoint footprint outright.
func TestAStarRectBlockedDestination(t *testing.T) {
	g := newRectTestGrid(t, []string{
		"     ",
		"     ",
		"     ",
	})
	l := rectLayer(1, 2)
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 5, NumRows: 3})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 0}
	g.SetCellIsBlocked(to, true)

	// Single-cell BuildPath: partial path that stops right before the goal.
	plain := astar.BuildPath(g, from, to, l)
	if !plain.Partial {
		t.Fatalf("BuildPath: expected partial result, got complete")
	}
	if plain.Finish != (pathing.GridCoord{X: 3, Y: 0}) {
		t.Fatalf("BuildPath: expected neighbor fallback {3 0}, got %v", plain.Finish)
	}

	// Rect API: the endpoint footprint is invalid, so no path is produced.
	rect := astar.BuildPathRect(g, from, to, 1, 1, l)
	if !rect.Partial || rect.Finish != pathing.UnsetCoord || rect.Steps.Len() != 0 {
		t.Fatalf("BuildPathRect: expected partial/UnsetCoord/empty, got %+v", rect)
	}

	// A 2x2 goal whose top-left anchor is free but whose body covers the
	// blocked cell is rejected for the same reason.
	g.SetCellIsBlocked(to, false)
	g.SetCellIsBlocked(pathing.GridCoord{X: 4, Y: 1}, true)

	goal2x2 := pathing.GridCoord{X: 3, Y: 0} // covers (3,0) (4,0) (3,1) (4,1)
	rect = astar.BuildPathRect(g, from, goal2x2, 2, 2, l)
	if !rect.Partial || rect.Finish != pathing.UnsetCoord || rect.Steps.Len() != 0 {
		t.Fatalf("2x2 blocked goal: expected partial/UnsetCoord/empty, got %+v", rect)
	}
}
