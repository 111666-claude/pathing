package pathing_test

import (
	"reflect"
	"testing"

	"github.com/quasilyte/pathing"
)

// slideTestGrid is a parsed map for the slide pathfinding tests.
type slideTestGrid struct {
	grid  *pathing.Grid
	start pathing.GridCoord
	dest  pathing.GridCoord
}

// testParseSlideGrid parses a map where:
//
//   - '.' is a normal plain tile
//   - '~' is a slide tile
//   - '#' is a wall
//   - 'A' is the start
//   - 'B' is the destination
func testParseSlideGrid(t *testing.T, rows []string) slideTestGrid {
	t.Helper()

	numCols := len(rows[0])
	numRows := len(rows)

	grid := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})

	var result slideTestGrid
	for y := 0; y < numRows; y++ {
		if len(rows[y]) != numCols {
			t.Fatalf("row %d has a different width", y)
		}
		for x := 0; x < numCols; x++ {
			c := pathing.GridCoord{X: x, Y: y}
			switch rows[y][x] {
			case '.':
				grid.SetCellTile(c, 0)
			case '~':
				grid.SetCellTile(c, 1)
			case '#':
				grid.SetCellTile(c, 2)
			case 'A':
				grid.SetCellTile(c, 0)
				result.start = c
			case 'B':
				grid.SetCellTile(c, 0)
				result.dest = c
			default:
				t.Fatalf("unexpected map marker %q", rows[y][x])
			}
		}
	}
	result.grid = grid
	return result
}

// testSlideLayer is the default layer for the slide tests.
// Slide tiles (tag 1) have the same cost as the plain tiles (tag 0).
func testSlideLayer() pathing.GridLayer {
	return pathing.MakeGridLayer([4]uint8{1, 1, 0, 1})
}

func testSlideTiles() pathing.SlideTiles {
	return pathing.MakeSlideTiles(1)
}

func newTestSlidePathfinder(t *testing.T, g *pathing.Grid) *pathing.SlidePathfinder {
	t.Helper()
	return pathing.NewSlidePathfinder(pathing.SlidePathfinderConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
}

// checkSlideResult validates the invariants of a successful slide route:
//
//   - Stops can be replayed as executable moves (normal steps or slides);
//   - every stopped-at slide cell stopped because of a wall or the map border;
//   - Visited is exactly the sequence of cells entered by those moves;
//   - Cost is the sum of the costs of all the visited cells.
func checkSlideResult(t *testing.T, m slideTestGrid, from pathing.GridCoord, layer pathing.GridLayer, slides pathing.SlideTiles, result pathing.SlidePathResult) {
	t.Helper()

	if !result.Found {
		t.Fatalf("expected to find a route from %v to %v", from, m.dest)
	}
	if len(result.Stops) == 0 {
		t.Fatalf("expected a non-empty stops list")
	}
	if last := result.Stops[len(result.Stops)-1]; last != m.dest {
		t.Fatalf("last stop is %v; want the destination %v", last, m.dest)
	}

	cur := from
	var visited []pathing.GridCoord
	for _, stop := range result.Stops {
		dir := testMoveDirection(t, cur, stop)
		// Replay the move, mirroring the slide rules.
		next := cur.Move(dir)
		if m.grid.GetCellCost(next, layer) == 0 {
			t.Fatalf("stop %v is not reachable from %v", stop, cur)
		}
		visited = append(visited, next)
		if slides.Contains(m.grid.GetCellTile(next)) {
			cur = next
			for {
				candidate := cur.Move(dir)
				if m.grid.GetCellCost(candidate, layer) == 0 {
					break // Stopped by a wall or the border.
				}
				visited = append(visited, candidate)
				cur = candidate
				if !slides.Contains(m.grid.GetCellTile(candidate)) {
					break // Stopped by a normal cell.
				}
			}
		} else {
			cur = next
		}
		if cur != stop {
			t.Fatalf("the move towards %v ends at %v, not at the reported stop", stop, cur)
		}
		// A stop on a slide cell is only legal when the slide can't continue.
		if slides.Contains(m.grid.GetCellTile(stop)) {
			if m.grid.GetCellCost(stop.Move(dir), layer) != 0 {
				t.Fatalf("a mid-slide turn is reported at %v: the slide could continue", stop)
			}
		}
	}

	if !reflect.DeepEqual(result.Visited, visited) {
		t.Fatalf("visited cells mismatch:\nhave: %v\nwant: %v", result.Visited, visited)
	}

	wantCost := 0
	for _, c := range visited {
		wantCost += int(m.grid.GetCellCost(c, layer))
	}
	if result.Cost != wantCost {
		t.Fatalf("cost mismatch: have %d, want %d", result.Cost, wantCost)
	}
}

func testMoveDirection(t *testing.T, from, to pathing.GridCoord) pathing.Direction {
	t.Helper()
	switch {
	case from.Y == to.Y && to.X > from.X:
		return pathing.DirRight
	case from.Y == to.Y && to.X < from.X:
		return pathing.DirLeft
	case from.X == to.X && to.Y > from.Y:
		return pathing.DirDown
	case from.X == to.X && to.Y < from.Y:
		return pathing.DirUp
	default:
		t.Fatalf("stop %v is not aligned with %v", to, from)
		return pathing.DirNone
	}
}

// TestSlidePathFixedMap is the required fixed check:
// a single row with the start, three slide cells and the destination.
func TestSlidePathFixedMap(t *testing.T) {
	m := testParseSlideGrid(t, []string{
		"A~~~B",
	})
	layer := testSlideLayer()
	slides := testSlideTiles()
	p := newTestSlidePathfinder(t, m.grid)

	result := p.BuildPath(m.grid, m.start, m.dest, layer, slides)
	checkSlideResult(t, m, m.start, layer, slides, result)

	// The character enters the ice and can only stop on the destination,
	// so there is exactly one stop: there is no mid-ice turn.
	wantStops := []pathing.GridCoord{{X: 4, Y: 0}}
	if !reflect.DeepEqual(result.Stops, wantStops) {
		t.Fatalf("stops mismatch:\nhave: %v\nwant: %v", result.Stops, wantStops)
	}

	wantVisited := []pathing.GridCoord{
		{X: 1, Y: 0},
		{X: 2, Y: 0},
		{X: 3, Y: 0},
		{X: 4, Y: 0},
	}
	if !reflect.DeepEqual(result.Visited, wantVisited) {
		t.Fatalf("visited mismatch:\nhave: %v\nwant: %v", result.Visited, wantVisited)
	}

	if result.Cost != 4 {
		t.Fatalf("cost mismatch: have %d, want 4", result.Cost)
	}
}

// TestSlidePathNoMidIceTurn compares against a plain A* that happily turns
// in the middle of an ice strip and so produces a route that can't be executed.
func TestSlidePathNoMidIceTurn(t *testing.T) {
	m := testParseSlideGrid(t, []string{
		"A~~~~...",
		"......B.",
	})
	layer := testSlideLayer()
	slides := testSlideTiles()

	// The plain A* may change its direction while standing on the ice.
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(m.grid.NumCols()),
		NumRows: uint(m.grid.NumRows()),
	})
	astarResult := astar.BuildPath(m.grid, m.start, m.dest, layer)
	midIceTurn := false
	pos := m.start
	prevDir := pathing.DirNone
	for astarResult.Steps.HasNext() {
		dir := astarResult.Steps.Next()
		if prevDir != pathing.DirNone && dir != prevDir && slides.Contains(m.grid.GetCellTile(pos)) {
			midIceTurn = true
		}
		prevDir = dir
		pos = pos.Move(dir)
	}
	if !midIceTurn {
		t.Fatalf("expected the plain A* path to turn on an ice cell: %s", astarResult.Steps.String())
	}

	// The slide-aware route must slide over the whole ice strip and can only
	// turn after it stopped on a normal cell.
	p := newTestSlidePathfinder(t, m.grid)
	result := p.BuildPath(m.grid, m.start, m.dest, layer, slides)
	checkSlideResult(t, m, m.start, layer, slides, result)

	wantStops := []pathing.GridCoord{
		{X: 5, Y: 0},
		{X: 5, Y: 1},
		{X: 6, Y: 1},
	}
	if !reflect.DeepEqual(result.Stops, wantStops) {
		t.Fatalf("stops mismatch:\nhave: %v\nwant: %v", result.Stops, wantStops)
	}

	wantVisited := []pathing.GridCoord{
		{X: 1, Y: 0},
		{X: 2, Y: 0},
		{X: 3, Y: 0},
		{X: 4, Y: 0},
		{X: 5, Y: 0},
		{X: 5, Y: 1},
		{X: 6, Y: 1},
	}
	if !reflect.DeepEqual(result.Visited, wantVisited) {
		t.Fatalf("visited mismatch:\nhave: %v\nwant: %v", result.Visited, wantVisited)
	}

	if result.Cost != 7 {
		t.Fatalf("cost mismatch: have %d, want 7", result.Cost)
	}
}

// TestSlidePathStopRules checks that a slide stops on the last ice cell
// when it hits a wall or the map border.
func TestSlidePathStopRules(t *testing.T) {
	t.Run("wall", func(t *testing.T) {
		m := testParseSlideGrid(t, []string{
			"A~~#",
		})
		m.dest = pathing.GridCoord{X: 2, Y: 0}
		layer := testSlideLayer()
		slides := testSlideTiles()
		p := newTestSlidePathfinder(t, m.grid)

		result := p.BuildPath(m.grid, m.start, pathing.GridCoord{X: 2, Y: 0}, layer, slides)
		checkSlideResult(t, m, m.start, layer, slides, result)
		wantStops := []pathing.GridCoord{{X: 2, Y: 0}}
		if !reflect.DeepEqual(result.Stops, wantStops) {
			t.Fatalf("stops mismatch:\nhave: %v\nwant: %v", result.Stops, wantStops)
		}
		wantVisited := []pathing.GridCoord{{X: 1, Y: 0}, {X: 2, Y: 0}}
		if !reflect.DeepEqual(result.Visited, wantVisited) {
			t.Fatalf("visited mismatch:\nhave: %v\nwant: %v", result.Visited, wantVisited)
		}
		if result.Cost != 2 {
			t.Fatalf("cost mismatch: have %d, want 2", result.Cost)
		}
	})

	t.Run("border", func(t *testing.T) {
		m := testParseSlideGrid(t, []string{
			"A~~",
		})
		m.dest = pathing.GridCoord{X: 2, Y: 0}
		layer := testSlideLayer()
		slides := testSlideTiles()
		p := newTestSlidePathfinder(t, m.grid)

		result := p.BuildPath(m.grid, m.start, pathing.GridCoord{X: 2, Y: 0}, layer, slides)
		checkSlideResult(t, m, m.start, layer, slides, result)
		wantStops := []pathing.GridCoord{{X: 2, Y: 0}}
		if !reflect.DeepEqual(result.Stops, wantStops) {
			t.Fatalf("stops mismatch:\nhave: %v\nwant: %v", result.Stops, wantStops)
		}
		wantVisited := []pathing.GridCoord{{X: 1, Y: 0}, {X: 2, Y: 0}}
		if !reflect.DeepEqual(result.Visited, wantVisited) {
			t.Fatalf("visited mismatch:\nhave: %v\nwant: %v", result.Visited, wantVisited)
		}
		if result.Cost != 2 {
			t.Fatalf("cost mismatch: have %d, want 2", result.Cost)
		}
	})
}

// TestSlidePathNoSolution checks the no-solution cases.
func TestSlidePathNoSolution(t *testing.T) {
	layer := testSlideLayer()
	slides := testSlideTiles()

	t.Run("ice_can_not_be_stopped_on", func(t *testing.T) {
		// The character slides over {2,0} and can't stop on it.
		m := testParseSlideGrid(t, []string{
			"A~~~.",
		})
		p := newTestSlidePathfinder(t, m.grid)
		result := p.BuildPath(m.grid, m.start, pathing.GridCoord{X: 2, Y: 0}, layer, slides)
		if result.Found {
			t.Fatalf("expected no solution, got stops %v", result.Stops)
		}
		if len(result.Stops) != 0 || len(result.Visited) != 0 || result.Cost != 0 {
			t.Fatalf("no-solution result should be empty: %+v", result)
		}
	})

	t.Run("blocked_destination", func(t *testing.T) {
		m := testParseSlideGrid(t, []string{
			"A.#",
			"..#",
		})
		p := newTestSlidePathfinder(t, m.grid)
		result := p.BuildPath(m.grid, m.start, pathing.GridCoord{X: 2, Y: 0}, layer, slides)
		if result.Found {
			t.Fatalf("expected no solution, got stops %v", result.Stops)
		}
	})

	t.Run("unreachable_island", func(t *testing.T) {
		m := testParseSlideGrid(t, []string{
			"A#~B",
		})
		p := newTestSlidePathfinder(t, m.grid)
		result := p.BuildPath(m.grid, m.start, m.dest, layer, slides)
		if result.Found {
			t.Fatalf("expected no solution, got stops %v", result.Stops)
		}
	})
}

// TestSlidePathCosts checks that every slid-through cell contributes to the cost.
func TestSlidePathCosts(t *testing.T) {
	m := testParseSlideGrid(t, []string{
		"A~~~B",
	})
	// Slide tiles cost 3, plain tiles cost 1.
	layer := pathing.MakeGridLayer([4]uint8{1, 3, 0, 1})
	slides := testSlideTiles()
	p := newTestSlidePathfinder(t, m.grid)

	result := p.BuildPath(m.grid, m.start, m.dest, layer, slides)
	checkSlideResult(t, m, m.start, layer, slides, result)
	if result.Cost != 10 {
		t.Fatalf("cost mismatch: have %d, want 10 (3+3+3+1)", result.Cost)
	}
}

// TestSlidePathTrivial checks the from == to case.
func TestSlidePathTrivial(t *testing.T) {
	m := testParseSlideGrid(t, []string{
		"A~B",
	})
	layer := testSlideLayer()
	slides := testSlideTiles()
	p := newTestSlidePathfinder(t, m.grid)

	result := p.BuildPath(m.grid, m.start, m.start, layer, slides)
	if !result.Found {
		t.Fatalf("expected a trivial route to be found")
	}
	if len(result.Stops) != 0 || len(result.Visited) != 0 || result.Cost != 0 {
		t.Fatalf("unexpected trivial result: %+v", result)
	}
}

// TestSlidePathReuse checks that the pathfinder can be reused for several queries.
func TestSlidePathReuse(t *testing.T) {
	m := testParseSlideGrid(t, []string{
		"A~~~~..",
		"..B....",
	})
	layer := testSlideLayer()
	slides := testSlideTiles()
	p := newTestSlidePathfinder(t, m.grid)

	first := p.BuildPath(m.grid, m.start, m.dest, layer, slides)
	for i := 0; i < 5; i++ {
		result := p.BuildPath(m.grid, m.start, m.dest, layer, slides)
		if result.Found != first.Found || result.Cost != first.Cost {
			t.Fatalf("unstable result on iteration %d: %+v vs %+v", i, result, first)
		}
		if !reflect.DeepEqual(result.Stops, first.Stops) {
			t.Fatalf("unstable stops on iteration %d: %v vs %v", i, result.Stops, first.Stops)
		}
	}
}
