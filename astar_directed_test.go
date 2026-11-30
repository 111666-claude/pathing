package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

var directedTestLayer = pathing.MakeGridLayer([8]uint8{1, 0, 1, 1, 0, 0, 0, 0})

func makeTestGrid(cols, rows int) *pathing.Grid {
	return pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  uint(cols) * 32,
		WorldHeight: uint(rows) * 32,
	})
}

// TestBuildPathDirectedRoundTrip checks the fixed 3x2 sample:
//
//	  0 1 2
//	0 A . $
//	1 . . .
//
// The cell east of the start can not be left (A forbids DirRight) and the
// bottom row is a one-way corridor to the right (left/up exits are refused).
// The forward path therefore has to go around the bottom, while the reverse
// path can take the direct top row. The existing (undirected) BuildPath
// would have reported both directions as the same two-step route.
func TestBuildPathDirectedRoundTrip(t *testing.T) {
	g := makeTestGrid(3, 2)

	start := pathing.GridCoord{X: 0, Y: 0}
	dest := pathing.GridCoord{X: 2, Y: 0}

	// The start cell may not be left to the east.
	g.SetCellMoveMask(start, pathing.MoveAll.Without(pathing.DirRight))
	// The bottom corridor only moves to the right.
	g.SetCellMoveMask(pathing.GridCoord{X: 0, Y: 1}, pathing.MoveRight)
	g.SetCellMoveMask(pathing.GridCoord{X: 1, Y: 1}, pathing.MoveRight)

	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 3, NumRows: 2})

	// Forward: A must go around the bottom.
	forward := astar.BuildPathDirected(g, start, dest, directedTestLayer)
	if forward.Partial {
		t.Fatal("forward path is unexpectedly partial")
	}
	if forward.Finish != dest {
		t.Fatalf("forward finish: have %v, want %v", forward.Finish, dest)
	}
	const forwardSteps = "{Down,Right,Right,Up}"
	if have := forward.Steps.String(); have != forwardSteps {
		t.Fatalf("forward path: have %s, want %s", have, forwardSteps)
	}
	if forward.Cost != 4 {
		t.Fatalf("forward cost: have %d, want 4", forward.Cost)
	}

	// Reverse: the bottom corridor refuses to go back up/left, so the
	// direct top row is the only route.
	reverse := astar.BuildPathDirected(g, dest, start, directedTestLayer)
	if reverse.Partial {
		t.Fatal("reverse path is unexpectedly partial")
	}
	if reverse.Finish != start {
		t.Fatalf("reverse finish: have %v, want %v", reverse.Finish, start)
	}
	const reverseSteps = "{Left,Left}"
	if have := reverse.Steps.String(); have != reverseSteps {
		t.Fatalf("reverse path: have %s, want %s", have, reverseSteps)
	}
	if reverse.Cost != 2 {
		t.Fatalf("reverse cost: have %d, want 2", reverse.Cost)
	}

	if forward.Steps.String() == reverse.Steps.String() {
		t.Fatal("forward and reverse paths should not be identical")
	}

	const totalCost = 4 + 2
	if have := forward.Cost + reverse.Cost; have != totalCost {
		t.Fatalf("total round trip cost: have %d, want %d", have, totalCost)
	}
}

// TestBuildPathDirectedIgnoresBuildPath checks that the original BuildPath
// keeps treating every cell as four-directional, even when masks are declared.
func TestBuildPathDirectedIgnoresBuildPath(t *testing.T) {
	g := makeTestGrid(3, 2)

	start := pathing.GridCoord{X: 0, Y: 0}
	dest := pathing.GridCoord{X: 2, Y: 0}

	g.SetCellMoveMask(start, pathing.MoveDown) // Would forbid going east.

	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 3, NumRows: 2})

	// The undirected BuildPath must not be affected by the mask.
	plain := astar.BuildPath(g, start, dest, directedTestLayer)
	if plain.Partial {
		t.Fatal("plain path is unexpectedly partial")
	}
	const plainSteps = "{Right,Right}"
	if have := plain.Steps.String(); have != plainSteps {
		t.Fatalf("plain path: have %s, want %s", have, plainSteps)
	}
	if plain.Cost != 2 {
		t.Fatalf("plain cost: have %d, want 2", plain.Cost)
	}

	// The directed query must respect it.
	directed := astar.BuildPathDirected(g, start, dest, directedTestLayer)
	if directed.Partial {
		t.Fatal("directed path is unexpectedly partial")
	}
	const directedSteps = "{Down,Right,Right,Up}"
	if have := directed.Steps.String(); have != directedSteps {
		t.Fatalf("directed path: have %s, want %s", have, directedSteps)
	}
}

// TestBuildPathDirectedDefaults checks that an unmasked grid produces exactly
// the same paths and costs as the regular BuildPath.
func TestBuildPathDirectedDefaults(t *testing.T) {
	// A map with a wall and several equal-cost detours.
	rows := []string{
		"A...",
		".x..",
		"..x.",
		"...$",
	}
	parsed := testParseGrid(t, rows)

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parsed.numCols),
		NumRows: uint(parsed.numRows),
	})

	plain := astar.BuildPath(parsed.grid, parsed.start, parsed.dest, directedTestLayer)
	directed := astar.BuildPathDirected(parsed.grid, parsed.start, parsed.dest, directedTestLayer)

	if directed.Partial != plain.Partial {
		t.Fatalf("partial mismatch: directed=%v, plain=%v", directed.Partial, plain.Partial)
	}
	if directed.Cost != plain.Cost {
		t.Fatalf("cost mismatch: directed=%d, plain=%d", directed.Cost, plain.Cost)
	}
	if directed.Finish != plain.Finish {
		t.Fatalf("finish mismatch: directed=%v, plain=%v", directed.Finish, plain.Finish)
	}
	if directed.Steps.String() != plain.Steps.String() {
		t.Fatalf("path mismatch: directed=%s, plain=%s", directed.Steps.String(), plain.Steps.String())
	}
}

// TestBuildPathDirectedTieOrder checks that declaring an unrelated mask does
// not change which of the equal-cost paths is selected.
func TestBuildPathDirectedTieOrder(t *testing.T) {
	rows := []string{
		"A...",
		"....",
		"....",
		"...$",
	}
	parsed := testParseGrid(t, rows)

	g := parsed.grid
	// A cell that is not on any shortest path: declaring a mask there must
	// not perturb the tie-breaking of the search.
	g.SetCellMoveMask(pathing.GridCoord{X: 0, Y: 2}, pathing.MoveUp)

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parsed.numCols),
		NumRows: uint(parsed.numRows),
	})

	plain := astar.BuildPath(g, parsed.start, parsed.dest, directedTestLayer)
	directed := astar.BuildPathDirected(g, parsed.start, parsed.dest, directedTestLayer)

	if directed.Cost != plain.Cost {
		t.Fatalf("cost mismatch: directed=%d, plain=%d", directed.Cost, plain.Cost)
	}
	if directed.Steps.String() != plain.Steps.String() {
		t.Fatalf("equal-cost paths should be chosen in the same order: directed=%s, plain=%s",
			directed.Steps.String(), plain.Steps.String())
	}
}

// TestBuildPathDirectedEdges checks that a mask can not push a path out of
// the grid bounds.
func TestBuildPathDirectedEdges(t *testing.T) {
	g := makeTestGrid(3, 2)
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 3, NumRows: 2})

	corner := pathing.GridCoord{X: 2, Y: 0}
	dest := pathing.GridCoord{X: 0, Y: 0}

	// The only allowed exit points out of the map.
	g.SetCellMoveMask(corner, pathing.MoveRight)

	result := astar.BuildPathDirected(g, corner, dest, directedTestLayer)
	if !result.Partial {
		t.Fatalf("expected a partial path, got %s", result.Steps.String())
	}
	if result.Finish != corner {
		t.Fatalf("a path left the grid: finish %v", result.Finish)
	}
	if result.Steps.Len() != 0 {
		t.Fatalf("expected no steps, got %s", result.Steps.String())
	}
}

// TestBuildPathDirectedObstacle checks that an allowed direction is still
// rejected when it leads into an obstacle.
func TestBuildPathDirectedObstacle(t *testing.T) {
	rows := []string{
		"Ax.$",
		"....",
	}
	parsed := testParseGrid(t, rows)
	g := parsed.grid

	// Allow the start to move right (into a wall) and down (open).
	g.SetCellMoveMask(parsed.start, pathing.MoveRight|pathing.MoveDown)

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parsed.numCols),
		NumRows: uint(parsed.numRows),
	})

	result := astar.BuildPathDirected(g, parsed.start, parsed.dest, directedTestLayer)
	if result.Partial {
		t.Fatal("path is unexpectedly partial")
	}
	const want = "{Down,Right,Right,Right,Up}"
	if have := result.Steps.String(); have != want {
		t.Fatalf("path: have %s, want %s", have, want)
	}
	if result.Cost != 5 {
		t.Fatalf("cost: have %d, want 5", result.Cost)
	}
}

// TestBuildPathDirectedMutation checks that changing the arrows between the
// queries is reflected immediately.
func TestBuildPathDirectedMutation(t *testing.T) {
	g := makeTestGrid(2, 2)
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 2, NumRows: 2})

	start := pathing.GridCoord{X: 0, Y: 0}
	dest := pathing.GridCoord{X: 1, Y: 0}

	// Right first: a direct move is allowed.
	g.SetCellMoveMask(start, pathing.MoveRight)
	result := astar.BuildPathDirected(g, start, dest, directedTestLayer)
	if result.Partial || result.Steps.String() != "{Right}" {
		t.Fatalf("direct move: partial=%v path=%s", result.Partial, result.Steps.String())
	}

	// Now forbid the direct move: the path has to go around the bottom.
	g.SetCellMoveMask(start, pathing.MoveDown)
	result = astar.BuildPathDirected(g, start, dest, directedTestLayer)
	if result.Partial {
		t.Fatal("detour path is unexpectedly partial")
	}
	const want = "{Down,Right,Up}"
	if have := result.Steps.String(); have != want {
		t.Fatalf("detour path: have %s, want %s", have, want)
	}

	// Restoring the default four-directional movement via ClearCellMoveMask.
	g.ClearCellMoveMask(start)
	result = astar.BuildPathDirected(g, start, dest, directedTestLayer)
	if result.Steps.String() != "{Right}" {
		t.Fatalf("cleared mask path: have %s, want {Right}", result.Steps.String())
	}
}

// TestBuildPathDirectedNoReverseEdge checks that allowing an exit does not
// make the reverse edge legal.
func TestBuildPathDirectedNoReverseEdge(t *testing.T) {
	g := makeTestGrid(2, 1)
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 2, NumRows: 1})

	left := pathing.GridCoord{X: 0, Y: 0}
	right := pathing.GridCoord{X: 1, Y: 0}

	// The left cell may move right; the right cell may not move back left.
	g.SetCellMoveMask(left, pathing.MoveRight)
	g.SetCellMoveMask(right, pathing.MoveNone)

	forward := astar.BuildPathDirected(g, left, right, directedTestLayer)
	if forward.Partial || forward.Steps.String() != "{Right}" {
		t.Fatalf("forward: partial=%v path=%s", forward.Partial, forward.Steps.String())
	}

	reverse := astar.BuildPathDirected(g, right, left, directedTestLayer)
	if reverse.Steps.Len() != 0 {
		t.Fatalf("reverse edge should be illegal, got %s", reverse.Steps.String())
	}
	if !reverse.Partial {
		t.Fatal("reverse path is unexpectedly complete")
	}
}

// TestBuildPathDirectedCost checks that the cheapest route is found using the
// GridLayer entry costs, not just the shortest step count.
func TestBuildPathDirectedCost(t *testing.T) {
	// The top route is short but crosses expensive tiles; the bottom route
	// is longer but cheap. The directed masks force the bottom row at first.
	rows := []string{
		"AOOO$",
		".....",
	}
	parsed := testParseGrid(t, rows)
	g := parsed.grid

	layer := pathing.MakeGridLayer([8]uint8{1, 0, 10, 1, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parsed.numCols),
		NumRows: uint(parsed.numRows),
	})

	// Forbid the direct top route from the start.
	g.SetCellMoveMask(parsed.start, pathing.MoveDown)

	result := astar.BuildPathDirected(g, parsed.start, parsed.dest, layer)
	if result.Partial {
		t.Fatal("path is unexpectedly partial")
	}
	// Down (1) + Right*4 over plain (4) + Up into '$' (1) = 6.
	const wantCost = 6
	if result.Cost != wantCost {
		t.Fatalf("cost: have %d, want %d (path %s)", result.Cost, wantCost, result.Steps.String())
	}
}
