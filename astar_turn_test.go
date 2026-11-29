package pathing_test

import (
	"fmt"
	"testing"

	"github.com/quasilyte/pathing"
)

func newTurnTestAStar(cols, rows int) *pathing.AStar {
	return pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(cols),
		NumRows: uint(rows),
	})
}

func plainLayer() pathing.GridLayer {
	// Tag 0 (default) costs 1, everything else is blocked.
	return pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})
}

func pathDirections(p pathing.GridPath) []pathing.Direction {
	p.Rewind()
	var dirs []pathing.Direction
	for p.HasNext() {
		dirs = append(dirs, p.Next())
	}
	return dirs
}

func pathTurnCount(dirs []pathing.Direction, initial pathing.Direction) int {
	turns := 0
	prev := initial
	for _, d := range dirs {
		if d != prev {
			turns++
		}
		prev = d
	}
	return turns
}

// TestAStarTurnCostHandCalculated covers the hand-calculated scenario:
// an empty 3x3 grid, from (0,0) facing east to (2,2), step cost 1,
// turn cost 2. The east-east-south-south route must cost 6, while any
// route that alternates directions pays for every extra turn.
func TestAStarTurnCostHandCalculated(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 3 * 32, WorldHeight: 3 * 32})
	layer := plainLayer()
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 2, Y: 2}
	a := newTurnTestAStar(3, 3)

	result := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirRight,
		TurnCost:         2,
	})

	if result.Cost != 6 {
		t.Fatalf("expected total cost 6, got %d (path %s)", result.Cost, result.Steps.String())
	}
	if result.Partial {
		t.Fatal("expected a complete path, got a partial one")
	}

	dirs := pathDirections(result.Steps)
	wantDirs := []pathing.Direction{
		pathing.DirRight, pathing.DirRight,
		pathing.DirDown, pathing.DirDown,
	}
	if fmt.Sprint(dirs) != fmt.Sprint(wantDirs) {
		t.Fatalf("expected route Right,Right,Down,Down, got %s", result.Steps.String())
	}

	// An alternating route has 3 turns: 4 step costs + 3*2 = 10,
	// so it must never be selected over the 6-cost single-turn route.
	altCost := 4 + pathTurnCount([]pathing.Direction{
		pathing.DirRight, pathing.DirDown,
		pathing.DirRight, pathing.DirDown,
	}, pathing.DirRight)*2
	if altCost <= result.Cost {
		t.Fatalf("alternating route cost %d should exceed %d", altCost, result.Cost)
	}

	// Verify the reported cost by replaying the path independently.
	pos := from
	prev := pathing.DirRight
	replayedCost := 0
	for _, d := range dirs {
		pos = pos.Move(d)
		replayedCost++ // every entered cell costs 1 on this layer
		if d != prev {
			replayedCost += 2
		}
		prev = d
	}
	if pos != to {
		t.Fatalf("replayed path ends at %v, want %v", pos, to)
	}
	if replayedCost != result.Cost {
		t.Fatalf("replayed cost %d != reported cost %d", replayedCost, result.Cost)
	}
}

// TestAStarTurnCostZeroMatchesClassic proves the zero turn cost mode
// keeps producing the exact same results as the original BuildPath.
func TestAStarTurnCostZeroMatchesClassic(t *testing.T) {
	for i := range astarTests {
		tc := astarTests[i]
		t.Run(tc.name, func(t *testing.T) {
			for _, initial := range []pathing.Direction{
				pathing.DirRight, pathing.DirDown, pathing.DirLeft, pathing.DirUp,
			} {
				parseResult := testParseGrid(t, tc.path)
				a := newTurnTestAStar(parseResult.numCols, parseResult.numRows)

				layer := tc.layer
				if layer == ([2]uint64{}) {
					layer = pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
				}

				want := a.BuildPath(parseResult.grid, parseResult.start, parseResult.dest, layer)
				have := a.BuildPathWithTurnCost(parseResult.grid, parseResult.start, parseResult.dest, layer, pathing.TurnCostConfig{
					InitialDirection: initial,
					TurnCost:         0,
				})

				if have.Cost != want.Cost ||
					have.Finish != want.Finish ||
					have.Partial != want.Partial ||
					have.Steps.String() != want.Steps.String() {
					t.Fatalf("turn-cost-0 result diverges from BuildPath for initial %s:\nwant: %s cost=%d partial=%v finish=%v\nhave: %s cost=%d partial=%v finish=%v",
						initial,
						want.Steps.String(), want.Cost, want.Partial, want.Finish,
						have.Steps.String(), have.Cost, have.Partial, have.Finish)
				}
			}
		})
	}
}

// TestAStarTurnCostPenalties checks that turns are actually counted
// and that the initial facing direction influences the first turn.
func TestAStarTurnCostPenalties(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 3 * 32, WorldHeight: 3 * 32})
	layer := plainLayer()
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 2, Y: 2}
	a := newTurnTestAStar(3, 3)

	// Facing east: going east first needs no initial turn.
	eastFirst := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirRight,
		TurnCost:         2,
	})
	if eastFirst.Cost != 6 {
		t.Fatalf("east-facing cost: got %d, want 6", eastFirst.Cost)
	}
	if d := eastFirst.Steps.Get(0); d != pathing.DirRight {
		t.Fatalf("east-facing first step: got %s, want Right", d)
	}

	// Facing south: going south first needs no initial turn either,
	// the symmetric route costs the same 6.
	southFirst := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirDown,
		TurnCost:         2,
	})
	if southFirst.Cost != 6 {
		t.Fatalf("south-facing cost: got %d, want 6", southFirst.Cost)
	}
	if d := southFirst.Steps.Get(0); d != pathing.DirDown {
		t.Fatalf("south-facing first step: got %s, want Down", d)
	}

	// Facing west: both possible first steps (east or south) differ
	// from the initial heading, so the optimal route pays for one
	// unavoidable turn: 4 steps + 1 turn = 8.
	westFacing := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirLeft,
		TurnCost:         2,
	})
	if westFacing.Cost != 8 {
		t.Fatalf("west-facing cost: got %d, want 8", westFacing.Cost)
	}
	// The route still groups same-direction steps together instead
	// of alternating, so it only turns once along the way.
	dirs := pathDirections(westFacing.Steps)
	turnsAlongPath := 0
	for i := 1; i < len(dirs); i++ {
		if dirs[i] != dirs[i-1] {
			turnsAlongPath++
		}
	}
	if turnsAlongPath != 1 {
		t.Fatalf("west-facing route %s should turn exactly once along the way, got %d",
			westFacing.Steps.String(), turnsAlongPath)
	}

	// A higher turn cost keeps the single-turn route optimal but
	// raises its price: 4 + 10 = 14.
	expensive := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirRight,
		TurnCost:         10,
	})
	if expensive.Cost != 14 {
		t.Fatalf("expensive turn cost: got %d, want 14", expensive.Cost)
	}
}

// TestAStarTurnCostForcesStraightLines builds a map where two routes
// of equal cell cost exist, and only the turn penalty distinguishes them:
// the route with fewer turns has to win.
func TestAStarTurnCostForcesStraightLines(t *testing.T) {
	// 5x1 corridor-like open grid, travel from (0,0) to (4,0).
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 5 * 32, WorldHeight: 3 * 32})
	layer := plainLayer()
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 0}
	a := newTurnTestAStar(5, 3)

	result := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirRight,
		TurnCost:         3,
	})
	dirs := pathDirections(result.Steps)
	for i, d := range dirs {
		if d != pathing.DirRight {
			t.Fatalf("step %d is %s, want a straight Right line: %s", i, d, result.Steps.String())
		}
	}
	if result.Cost != 4 {
		t.Fatalf("straight line cost: got %d, want 4", result.Cost)
	}
}

// TestAStarTurnCostSameCoord covers the from == to shortcut.
func TestAStarTurnCostSameCoord(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 2 * 32, WorldHeight: 2 * 32})
	a := newTurnTestAStar(2, 2)
	pos := pathing.GridCoord{X: 1, Y: 1}

	result := a.BuildPathWithTurnCost(g, pos, pos, plainLayer(), pathing.TurnCostConfig{
		InitialDirection: pathing.DirUp,
		TurnCost:         7,
	})
	if result.Steps.Len() != 0 || result.Cost != 0 || result.Partial || result.Finish != pos {
		t.Fatalf("unexpected same-coord result: %+v", result)
	}
}

// TestAStarTurnCostInvalidArgs makes sure invalid configuration is rejected.
func TestAStarTurnCostInvalidArgs(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 2 * 32, WorldHeight: 2 * 32})
	a := newTurnTestAStar(2, 2)
	from := pathing.GridCoord{}
	to := pathing.GridCoord{X: 1, Y: 0}

	t.Run("dir_none", func(t *testing.T) {
		defer expectPanic(t, "DirNone")
		a.BuildPathWithTurnCost(g, from, to, plainLayer(), pathing.TurnCostConfig{
			InitialDirection: pathing.DirNone,
			TurnCost:         1,
		})
	})
	t.Run("dir_negative", func(t *testing.T) {
		defer expectPanic(t, "negative direction")
		a.BuildPathWithTurnCost(g, from, to, plainLayer(), pathing.TurnCostConfig{
			InitialDirection: pathing.Direction(-1),
			TurnCost:         1,
		})
	})
	t.Run("dir_too_big", func(t *testing.T) {
		defer expectPanic(t, "out of range direction")
		a.BuildPathWithTurnCost(g, from, to, plainLayer(), pathing.TurnCostConfig{
			InitialDirection: pathing.Direction(5),
			TurnCost:         1,
		})
	})
	t.Run("negative_turn_cost", func(t *testing.T) {
		defer expectPanic(t, "negative turn cost")
		a.BuildPathWithTurnCost(g, from, to, plainLayer(), pathing.TurnCostConfig{
			InitialDirection: pathing.DirRight,
			TurnCost:         -1,
		})
	})
}

func expectPanic(t *testing.T, what string) {
	t.Helper()
	if r := recover(); r == nil {
		t.Fatalf("expected a panic for %s", what)
	}
}

// TestAStarTurnCostBlocked makes sure blocked cells (both the tile
// cost 0 and the explicit blocked bit) are respected by the turn-aware
// search, and that partial results are produced when no route exists.
func TestAStarTurnCostBlocked(t *testing.T) {
	// 3x3 grid with a vertical wall in the middle column.
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 3 * 32, WorldHeight: 3 * 32})
	layer := plainLayer()
	for y := 0; y < 3; y++ {
		g.SetCellIsBlocked(pathing.GridCoord{X: 1, Y: y}, true)
	}
	a := newTurnTestAStar(3, 3)

	result := a.BuildPathWithTurnCost(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 2, Y: 0},
		layer,
		pathing.TurnCostConfig{InitialDirection: pathing.DirRight, TurnCost: 2},
	)
	if !result.Partial {
		t.Fatalf("expected a partial path behind a wall, got %s (finish %v)", result.Steps.String(), result.Finish)
	}
	if result.Finish.X != 0 {
		t.Fatalf("partial path should stay on the reachable side, finished at %v", result.Finish)
	}

	// A layer that assigns a non-zero cost to blocked tiles opens the wall.
	openLayer := pathing.MakeGridLayerWithBlocked(
		[8]uint8{1, 0, 0, 0, 0, 0, 0, 0},
		[8]uint8{1, 0, 0, 0, 0, 0, 0, 0},
	)
	opened := a.BuildPathWithTurnCost(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 2, Y: 0},
		openLayer,
		pathing.TurnCostConfig{InitialDirection: pathing.DirRight, TurnCost: 2},
	)
	if opened.Partial || opened.Finish.X != 2 {
		t.Fatalf("expected the blocked-bit layer to open a route, got %+v", opened)
	}
}

// TestAStarTurnCostTerrain makes sure GridLayer cell costs are combined
// with the turn penalties instead of replacing them.
func TestAStarTurnCostTerrain(t *testing.T) {
	// A row where the direct route crosses a cost-3 tile tag.
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 4 * 32, WorldHeight: 2 * 32})
	g.SetCellTile(pathing.GridCoord{X: 2, Y: 0}, 2)
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 3, 0, 0, 0, 0, 0})
	a := newTurnTestAStar(4, 2)

	// Straight route facing east: cells cost 1 + 3 + 1 = 5, no turns.
	direct := a.BuildPathWithTurnCost(g,
		pathing.GridCoord{X: 0, Y: 0},
		pathing.GridCoord{X: 3, Y: 0},
		layer,
		pathing.TurnCostConfig{InitialDirection: pathing.DirRight, TurnCost: 2},
	)
	if direct.Cost != 5 {
		t.Fatalf("direct terrain route cost: got %d, want 5 (%s)", direct.Cost, direct.Steps.String())
	}

	// Detour one row down: 5 entered cells of cost 1 each plus two
	// turns (down, then right, then up) = 5 + 4 = 9, so the direct
	// terrain route still wins.
	if direct.Steps.Len() != 3 {
		t.Fatalf("expected the 3-step direct route, got %s", direct.Steps.String())
	}
}

// TestAStarTurnCostStable checks that repeated searches return the very
// same path (equal-cost ties must be resolved deterministically).
func TestAStarTurnCostStable(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 5 * 32, WorldHeight: 5 * 32})
	layer := plainLayer()
	a := newTurnTestAStar(5, 5)
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 4}

	var first string
	for i := 0; i < 50; i++ {
		result := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
			InitialDirection: pathing.DirRight,
			TurnCost:         1,
		})
		if i == 0 {
			first = result.Steps.String()
			if result.Cost != 9 { // 8 steps + 1 turn
				t.Fatalf("unexpected optimal cost %d for %s", result.Cost, first)
			}
			continue
		}
		if result.Steps.String() != first {
			t.Fatalf("iter %d returned %s, first result was %s", i, result.Steps.String(), first)
		}
	}
}

// TestAStarTurnCostStepLimit verifies the 56-step cap still applies and
// surfaces as a partial result.
func TestAStarTurnCostStepLimit(t *testing.T) {
	// A single long row: the grid itself is longer than gridPathMaxLen.
	const cols = 80
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: cols * 32, WorldHeight: 1 * 32})
	layer := plainLayer()
	a := pathing.NewAStar(pathing.AStarConfig{})
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: cols - 1, Y: 0}

	result := a.BuildPathWithTurnCost(g, from, to, layer, pathing.TurnCostConfig{
		InitialDirection: pathing.DirRight,
		TurnCost:         1,
	})
	if !result.Partial {
		t.Fatal("expected a partial result for an out-of-range destination")
	}
	if result.Steps.Len() > 56 {
		t.Fatalf("partial path exceeds the 56 step cap: %d", result.Steps.Len())
	}
}

func BenchmarkAStarBuildPathWithTurnCost(b *testing.B) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 10 * 32, WorldHeight: 10 * 32})
	layer := plainLayer()
	a := pathing.NewAStar(pathing.AStarConfig{NumCols: 10, NumRows: 10})
	from := pathing.GridCoord{X: 1, Y: 1}
	to := pathing.GridCoord{X: 8, Y: 8}
	config := pathing.TurnCostConfig{
		InitialDirection: pathing.DirRight,
		TurnCost:         2,
	}
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		_ = a.BuildPathWithTurnCost(g, from, to, layer, config)
	}
}
