package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

var coopLayer = pathing.MakeGridLayer([8]uint8{1, 0})

// newCoopTestGrid parses an ASCII map:
// '#' is a blocked cell, any other character is a passable cell,
// and non-space characters are remembered as named coordinates.
func newCoopTestGrid(t *testing.T, rows []string) (*pathing.Grid, map[byte]pathing.GridCoord) {
	t.Helper()

	numCols := len(rows[0])
	numRows := len(rows)
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})
	marks := make(map[byte]pathing.GridCoord)

	for y, row := range rows {
		for x, ch := range []byte(row) {
			cell := pathing.GridCoord{X: x, Y: y}
			switch ch {
			case '#':
				g.SetCellTile(cell, 1)
			case ' ', '.':
				// Plain passable floor; '.' is used to draw alcoves.
			default:
				marks[ch] = cell
			}
		}
	}

	return g, marks
}

// validateCoopPlan simulates every planned unit step by step and fails
// the test on any vertex conflict, edge swap, illegal move or missed goal.
func validateCoopPlan(t *testing.T, g *pathing.Grid, l pathing.GridLayer, units []pathing.CoopUnit, results []pathing.CoopPlanResult) {
	t.Helper()

	maxLen := 0
	for i, r := range results {
		if r.Status != pathing.CoopOK {
			t.Fatalf("unit %d: status=%s, want ok", i, r.Status)
		}
		p := r.Path
		if p.Start() != units[i].From {
			t.Fatalf("unit %d: path start %v, want %v", i, p.Start(), units[i].From)
		}
		if p.Goal() != units[i].To {
			t.Fatalf("unit %d: path goal %v, want %v", i, p.Goal(), units[i].To)
		}
		if p.Len() > maxLen {
			maxLen = p.Len()
		}
		for step := 0; step < p.Len(); step++ {
			a := p.CellAt(step)
			b := p.CellAt(step + 1)
			if dist := a.Dist(b); dist != 0 && dist != 1 {
				t.Fatalf("unit %d: illegal transition %v -> %v at t=%d", i, a, b, step)
			}
			if g.GetCellCost(b, l) == 0 {
				t.Fatalf("unit %d: enters blocked cell %v at t=%d", i, b, step+1)
			}
			if got := p.StepAt(step); got != a.DirTo(b) {
				t.Fatalf("unit %d: StepAt(%d)=%s, want %s", i, step, got, a.DirTo(b))
			}
		}
	}

	// Vertex conflicts: no two units on the same cell at the same timestep.
	for tick := 0; tick <= maxLen; tick++ {
		occupied := make(map[uint32]int)
		for i := range units {
			cell := results[i].Path.CellAt(tick)
			key := pathing.PackCoord(cell)
			if other, ok := occupied[key]; ok {
				t.Fatalf("vertex conflict at t=%d: units %d and %d both at %v", tick, i, other, cell)
			}
			occupied[key] = i
		}
	}

	// Edge conflicts: no two units may swap adjacent cells in one transition.
	for tick := 0; tick < maxLen; tick++ {
		for i := 0; i < len(units); i++ {
			for j := i + 1; j < len(units); j++ {
				iFrom := results[i].Path.CellAt(tick)
				iTo := results[i].Path.CellAt(tick + 1)
				jFrom := results[j].Path.CellAt(tick)
				jTo := results[j].Path.CellAt(tick + 1)
				if iFrom == jTo && iTo == jFrom && iFrom != iTo {
					t.Fatalf("swap conflict at transition t=%d between units %d and %d", tick, i, j)
				}
			}
		}
	}
}

func TestCoopHeadOnCorridorWithAlcove(t *testing.T) {
	// The headline scenario: two robots in a one-cell-wide corridor.
	// A single-cell alcove branches off a mid-corridor cell, letting the
	// lower-priority robot sidestep for one tick and let the other pass.
	rows := []string{
		"########",
		"#A    B#",
		"####.###",
		"########",
	}
	g, marks := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: marks['A'], To: marks['B']},
		{From: marks['B'], To: marks['A']},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	results := planner.BuildPlan(g, units, coopLayer)

	validateCoopPlan(t, g, coopLayer, units, results)

	// The lower-priority robot must yield rather than walking straight.
	// Yielding means either an in-place wait (DirNone) or a detour into
	// the alcove, both of which make its route longer than the straight
	// Manhattan distance between its endpoints.
	p := results[1].Path
	yielded := false
	for step := 0; step < p.Len(); step++ {
		if p.StepAt(step) == pathing.DirNone {
			yielded = true
		}
	}
	if p.Len() > marks['B'].Dist(marks['A']) {
		yielded = true
	}
	if !yielded {
		t.Fatalf("lower-priority unit was expected to yield (wait or detour)")
	}
	if results[0].Attempts != 1 || results[1].Attempts != 1 {
		t.Fatalf("default horizon should solve it on first attempt, got %d and %d",
			results[0].Attempts, results[1].Attempts)
	}
}

func TestCoopHeadOnSealedCorridorNoSolution(t *testing.T) {
	// A sealed corridor without any passing spot: the two robots
	// can never pass each other, so the second unit is unschedulable.
	rows := []string{
		"#####",
		"#A B#",
		"#####",
	}
	g, marks := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: marks['A'], To: marks['B']},
		{From: marks['B'], To: marks['A']},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 16,
	})
	results := planner.BuildPlan(g, units, coopLayer)

	if results[0].Status != pathing.CoopOK {
		t.Fatalf("high-priority unit status=%s, want ok", results[0].Status)
	}
	if results[1].Status != pathing.CoopHorizonExceeded {
		t.Fatalf("sealed corridor status=%s, want horizon exceeded", results[1].Status)
	}
}

func TestCoopIntersection(t *testing.T) {
	// Four units crossing at a shared intersection.
	rows := []string{
		"        ",
		"        ",
		"        ",
		"        ",
		"        ",
		"        ",
		"        ",
		"        ",
	}
	g, _ := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: pathing.GridCoord{X: 1, Y: 4}, To: pathing.GridCoord{X: 6, Y: 4}},
		{From: pathing.GridCoord{X: 6, Y: 4}, To: pathing.GridCoord{X: 1, Y: 4}},
		{From: pathing.GridCoord{X: 4, Y: 1}, To: pathing.GridCoord{X: 4, Y: 6}},
		{From: pathing.GridCoord{X: 4, Y: 6}, To: pathing.GridCoord{X: 4, Y: 1}},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 32,
	})
	results := planner.BuildPlan(g, units, coopLayer)
	validateCoopPlan(t, g, coopLayer, units, results)
}

func TestCoopFixedObstacleMaze(t *testing.T) {
	// All four markers sit in the interior; the walls carve the open
	// cells into a winding, fully connected space.
	rows := []string{
		"##########",
		"#A  #    #",
		"# # # ## #",
		"# #   # B#",
		"# ### ####",
		"#   #    #",
		"## # ##  #",
		"#     #  #",
		"#C  #   D#",
		"##########",
	}
	g, marks := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: marks['A'], To: marks['B']},
		{From: marks['C'], To: marks['D']},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 64,
	})
	results := planner.BuildPlan(g, units, coopLayer)
	validateCoopPlan(t, g, coopLayer, units, results)
}

func TestCoopStartConflict(t *testing.T) {
	rows := []string{
		"     ",
		"  A  ",
		"     ",
	}
	g, marks := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: marks['A'], To: pathing.GridCoord{X: 4, Y: 2}},
		{From: marks['A'], To: pathing.GridCoord{X: 0, Y: 0}},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	results := planner.BuildPlan(g, units, coopLayer)

	if results[0].Status != pathing.CoopOK {
		t.Fatalf("first unit status=%s, want ok", results[0].Status)
	}
	if results[1].Status != pathing.CoopStartConflict {
		t.Fatalf("duplicate start status=%s, want start conflict", results[1].Status)
	}
	if results[1].Attempts != 0 {
		t.Fatalf("start conflict must not spend search attempts, got %d", results[1].Attempts)
	}
}

func TestCoopGoalOccupied(t *testing.T) {
	rows := []string{
		"      ",
		" A  B ",
		"      ",
	}
	g, marks := newCoopTestGrid(t, rows)
	goal := pathing.GridCoord{X: 4, Y: 1}

	units := []pathing.CoopUnit{
		{From: marks['A'], To: goal},
		{From: marks['B'], To: goal},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	results := planner.BuildPlan(g, units, coopLayer)

	if results[0].Status != pathing.CoopOK {
		t.Fatalf("first unit status=%s, want ok", results[0].Status)
	}
	if results[1].Status != pathing.CoopGoalOccupied {
		t.Fatalf("long-term goal occupancy status=%s, want goal occupied", results[1].Status)
	}
}

func TestCoopNoPath(t *testing.T) {
	t.Run("blocked_goal", func(t *testing.T) {
		rows := []string{
			"#####",
			"#A  #",
			"#####",
		}
		g, marks := newCoopTestGrid(t, rows)

		units := []pathing.CoopUnit{{
			From: marks['A'],
			To:   pathing.GridCoord{X: 0, Y: 1}, // A wall cell.
		}}
		planner := pathing.NewCoopPlanner(pathing.CoopConfig{
			NumCols: uint(g.NumCols()),
			NumRows: uint(g.NumRows()),
		})
		results := planner.BuildPlan(g, units, coopLayer)
		if results[0].Status != pathing.CoopNoPath {
			t.Fatalf("blocked goal status=%s, want no path", results[0].Status)
		}
	})

	t.Run("disconnected", func(t *testing.T) {
		rows := []string{
			"#####",
			"#A#B#",
			"#####",
		}
		g, marks := newCoopTestGrid(t, rows)

		units := []pathing.CoopUnit{{
			From: marks['A'],
			To:   marks['B'],
		}}
		planner := pathing.NewCoopPlanner(pathing.CoopConfig{
			NumCols:  uint(g.NumCols()),
			NumRows:  uint(g.NumRows()),
			MaxSteps: 24,
		})
		results := planner.BuildPlan(g, units, coopLayer)
		if results[0].Status != pathing.CoopNoPath {
			t.Fatalf("disconnected goal status=%s, want no path", results[0].Status)
		}
	})
}

func TestCoopRetryExtendHorizon(t *testing.T) {
	// A corridor with a single mid-corridor alcove. A takes the straight
	// 5-step route; B must sidestep into the alcove and yield, needing 7
	// steps. Short horizons fail, so both units consume several attempts
	// before the progressively extended horizon admits their schedule.
	rows := []string{
		"########",
		"#A    B#",
		"####.###",
		"########",
	}
	g, marks := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: marks['A'], To: marks['B']},
		{From: marks['B'], To: marks['A']},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:       uint(g.NumCols()),
		NumRows:       uint(g.NumRows()),
		MaxSteps:      8,
		MaxRetries:    2,
		RetryStrategy: pathing.CoopRetryExtendHorizon,
	})
	results := planner.BuildPlan(g, units, coopLayer)

	validateCoopPlan(t, g, coopLayer, units, results)

	// Horizons: 8/3 ~= 2, 16/3 ~= 5, 24/3 = 8.
	// A's route is 5 steps -> fits only from the second attempt.
	// B's route is 7 steps -> fits only from the final attempt.
	if results[0].Attempts != 2 {
		t.Fatalf("unit A attempts=%d, want 2", results[0].Attempts)
	}
	if results[1].Attempts != 3 {
		t.Fatalf("unit B attempts=%d, want 3", results[1].Attempts)
	}
}

func TestCoopRetryNoneFailsFast(t *testing.T) {
	// A reachable goal that is farther than the single allowed horizon:
	// with no retries each unit gets exactly one attempt and reports
	// CoopHorizonExceeded (never CoopNoPath, since the goal is reachable).
	rows := []string{
		"#############",
		"#A          B",
		"#############",
	}
	g, marks := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: marks['A'], To: marks['B']},
		{From: marks['B'], To: marks['A']},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:       uint(g.NumCols()),
		NumRows:       uint(g.NumRows()),
		MaxSteps:      4,
		MaxRetries:    3,
		RetryStrategy: pathing.CoopRetryNone,
	})
	results := planner.BuildPlan(g, units, coopLayer)

	// Unit A's goal is beyond the single short horizon -> horizon exceeded.
	if results[0].Status != pathing.CoopHorizonExceeded || results[0].Attempts != 1 {
		t.Fatalf("unit A: status=%s attempts=%d", results[0].Status, results[0].Attempts)
	}
	// Unit A failed and stays stuck on its start, which is exactly B's
	// goal, so B is rejected up front as goal-occupied without searching.
	if results[1].Status != pathing.CoopGoalOccupied || results[1].Attempts != 0 {
		t.Fatalf("unit B: status=%s attempts=%d", results[1].Status, results[1].Attempts)
	}
}

func TestCoopSearchLimit(t *testing.T) {
	// A large open grid: a deliberately tiny expansion cap aborts the
	// search long before the far-away goal can be reached. A single unit
	// is enough, since the limit is about per-attempt search work.
	rows := make([]string, 20)
	open := make([]byte, 20)
	for i := range open {
		open[i] = ' '
	}
	for y := range rows {
		rows[y] = string(open)
	}
	g, _ := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: pathing.GridCoord{X: 1, Y: 10}, To: pathing.GridCoord{X: 18, Y: 10}},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:     uint(g.NumCols()),
		NumRows:     uint(g.NumRows()),
		MaxSteps:    40,
		MaxExpanded: 3,
	})
	results := planner.BuildPlan(g, units, coopLayer)

	if results[0].Status != pathing.CoopSearchLimit {
		t.Fatalf("status=%s, want search limit reached", results[0].Status)
	}
}

func TestCoopDeterministic(t *testing.T) {
	rows := []string{
		"        ",
		"        ",
		"        ",
		"        ",
		"        ",
		"        ",
	}
	g, _ := newCoopTestGrid(t, rows)

	units := []pathing.CoopUnit{
		{From: pathing.GridCoord{X: 0, Y: 0}, To: pathing.GridCoord{X: 7, Y: 5}},
		{From: pathing.GridCoord{X: 7, Y: 0}, To: pathing.GridCoord{X: 0, Y: 5}},
		{From: pathing.GridCoord{X: 0, Y: 5}, To: pathing.GridCoord{X: 7, Y: 0}},
		{From: pathing.GridCoord{X: 3, Y: 2}, To: pathing.GridCoord{X: 4, Y: 3}},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 32,
	})

	first := planner.BuildPlan(g, units, coopLayer)
	second := planner.BuildPlan(g, units, coopLayer)

	for i := range units {
		if first[i].Status != pathing.CoopOK || second[i].Status != pathing.CoopOK {
			t.Fatalf("unit %d not schedulable: %s / %s", i, first[i].Status, second[i].Status)
		}
		p1, p2 := first[i].Path, second[i].Path
		if p1.Len() != p2.Len() {
			t.Fatalf("unit %d: non-deterministic path length", i)
		}
		for tick := 0; tick <= p1.Len(); tick++ {
			if p1.CellAt(tick) != p2.CellAt(tick) {
				t.Fatalf("unit %d: non-deterministic cell at t=%d", i, tick)
			}
		}
	}
	validateCoopPlan(t, g, coopLayer, units, first)
}

func TestCoopManyUnits(t *testing.T) {
	const side = 10
	rows := make([]string, side)
	for y := range rows {
		row := make([]byte, side)
		for x := range row {
			row[x] = ' '
		}
		rows[y] = string(row)
	}
	g, _ := newCoopTestGrid(t, rows)

	// Six crossing pairs spread over the open grid.
	units := []pathing.CoopUnit{
		{From: pathing.GridCoord{X: 0, Y: 1}, To: pathing.GridCoord{X: 9, Y: 1}},
		{From: pathing.GridCoord{X: 9, Y: 2}, To: pathing.GridCoord{X: 0, Y: 2}},
		{From: pathing.GridCoord{X: 0, Y: 3}, To: pathing.GridCoord{X: 9, Y: 3}},
		{From: pathing.GridCoord{X: 9, Y: 4}, To: pathing.GridCoord{X: 0, Y: 4}},
		{From: pathing.GridCoord{X: 1, Y: 0}, To: pathing.GridCoord{X: 1, Y: 9}},
		{From: pathing.GridCoord{X: 3, Y: 9}, To: pathing.GridCoord{X: 3, Y: 0}},
		{From: pathing.GridCoord{X: 5, Y: 0}, To: pathing.GridCoord{X: 5, Y: 9}},
		{From: pathing.GridCoord{X: 7, Y: 9}, To: pathing.GridCoord{X: 7, Y: 0}},
		{From: pathing.GridCoord{X: 2, Y: 6}, To: pathing.GridCoord{X: 8, Y: 7}},
		{From: pathing.GridCoord{X: 8, Y: 8}, To: pathing.GridCoord{X: 2, Y: 5}},
		{From: pathing.GridCoord{X: 4, Y: 7}, To: pathing.GridCoord{X: 6, Y: 5}},
		{From: pathing.GridCoord{X: 6, Y: 6}, To: pathing.GridCoord{X: 4, Y: 8}},
	}
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 40,
	})
	results := planner.BuildPlan(g, units, coopLayer)
	validateCoopPlan(t, g, coopLayer, units, results)
}

func TestCoopSingleUnitMatchesSingleAgent(t *testing.T) {
	rows := []string{
		"..........",
		".A..##....",
		"....##....",
		"..##......",
		"..##....B.",
		"..........",
	}
	g, marks := newCoopTestGrid(t, rows)

	bfs := pathing.NewGreedyBFS(pathing.GreedyBFSConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	single := bfs.BuildPath(g, marks['A'], marks['B'], coopLayer)
	if single.Partial {
		t.Fatalf("precondition: single-agent path must exist")
	}

	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 40,
	})
	results := planner.BuildPlan(g, []pathing.CoopUnit{
		{From: marks['A'], To: marks['B']},
	}, coopLayer)

	if results[0].Status != pathing.CoopOK {
		t.Fatalf("status=%s, want ok", results[0].Status)
	}
	if got, want := results[0].Path.Len(), single.Steps.Len(); got != want {
		t.Fatalf("cooperative length=%d, single-agent length=%d", got, want)
	}

	// Zero-length path: already standing on the goal.
	zero := planner.BuildPlan(g, []pathing.CoopUnit{
		{From: marks['A'], To: marks['A']},
	}, coopLayer)
	if zero[0].Status != pathing.CoopOK || zero[0].Path.Len() != 0 {
		t.Fatalf("zero-length path: status=%s len=%d", zero[0].Status, zero[0].Path.Len())
	}
	p := zero[0].Path
	if p.Start() != marks['A'] || p.Goal() != marks['A'] {
		t.Fatalf("zero-length path endpoints mismatch")
	}
	if p.CellAt(0) != marks['A'] || p.CellAt(99) != marks['A'] {
		t.Fatalf("CellAt must report the goal cell at and after arrival")
	}
	if p.StepAt(0) != pathing.DirNone {
		t.Fatalf("StepAt past the path end must be DirNone")
	}
}

func TestTimedPathAccessors(t *testing.T) {
	rows := []string{
		"       ",
		" A     ",
		"       ",
	}
	g, marks := newCoopTestGrid(t, rows)

	planner := pathing.NewCoopPlanner(pathing.CoopConfig{
		NumCols:  uint(g.NumCols()),
		NumRows:  uint(g.NumRows()),
		MaxSteps: 16,
	})
	results := planner.BuildPlan(g, []pathing.CoopUnit{
		{From: marks['A'], To: pathing.GridCoord{X: 5, Y: 1}},
	}, coopLayer)
	if results[0].Status != pathing.CoopOK {
		t.Fatalf("status=%s", results[0].Status)
	}
	p := results[0].Path
	if p.Len() != 4 {
		t.Fatalf("len=%d, want 4", p.Len())
	}
	for tick := 0; tick <= p.Len(); tick++ {
		want := pathing.GridCoord{X: marks['A'].X + tick, Y: marks['A'].Y}
		if tick == p.Len() {
			want = pathing.GridCoord{X: 5, Y: 1}
		}
		if got := p.CellAt(tick); got != want {
			t.Fatalf("CellAt(%d)=%v, want %v", tick, got, want)
		}
	}
	if got := p.CellAt(-1); got != p.Goal() {
		t.Fatalf("CellAt(-1)=%v, want goal %v", got, p.Goal())
	}
	for tick := 0; tick < p.Len(); tick++ {
		if p.StepAt(tick) != pathing.DirRight {
			t.Fatalf("StepAt(%d)=%s, want Right", tick, p.StepAt(tick))
		}
	}
	if p.StepAt(p.Len()) != pathing.DirNone {
		t.Fatalf("StepAt at the end must be DirNone")
	}
}

func TestCoopPlannerReusableAcrossMaps(t *testing.T) {
	// The same planner instance must produce correct results on
	// completely different grids, i.e. reservations don't leak.
	firstRows := []string{
		"#####",
		"#A B#",
		"#####",
	}
	firstGrid, firstMarks := newCoopTestGrid(t, firstRows)

	secondRows := []string{
		"         ",
		" C     D ",
		"         ",
	}
	secondGrid, secondMarks := newCoopTestGrid(t, secondRows)

	planner := pathing.NewCoopPlanner(pathing.CoopConfig{MaxSteps: 20})

	firstUnits := []pathing.CoopUnit{
		{From: firstMarks['A'], To: firstMarks['B']},
	}
	firstResults := planner.BuildPlan(firstGrid, firstUnits, coopLayer)
	if firstResults[0].Status != pathing.CoopOK {
		t.Fatalf("first plan status=%s", firstResults[0].Status)
	}

	secondUnits := []pathing.CoopUnit{
		{From: secondMarks['C'], To: secondMarks['D']},
	}
	secondResults := planner.BuildPlan(secondGrid, secondUnits, coopLayer)
	if secondResults[0].Status != pathing.CoopOK {
		t.Fatalf("second plan status=%s", secondResults[0].Status)
	}
	validateCoopPlan(t, secondGrid, coopLayer, secondUnits, secondResults)
}

func TestCoopStatusString(t *testing.T) {
	statuses := []pathing.CoopStatus{
		pathing.CoopOK,
		pathing.CoopStartConflict,
		pathing.CoopGoalOccupied,
		pathing.CoopNoPath,
		pathing.CoopHorizonExceeded,
		pathing.CoopSearchLimit,
		pathing.CoopStatus(127),
	}
	for _, s := range statuses {
		if s.String() == "" {
			t.Fatalf("status %d has empty string", s)
		}
	}
}
