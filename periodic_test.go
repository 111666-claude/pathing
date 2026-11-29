package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

func makePeriodicGrid(t *testing.T, layout []string) (*pathing.Grid, pathing.GridLayer) {
	t.Helper()
	parseResult := testParseGrid(t, layout)
	return parseResult.grid, pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
}

func checkTimedPath(t *testing.T, result pathing.TimedBuildPathResult, start pathing.GridCoord, startTime int) {
	t.Helper()
	pos := start
	time := startTime
	for i, step := range result.Steps {
		if step.Time != time+1 {
			t.Fatalf("step%d time: have %d, want %d", i, step.Time, time+1)
		}
		if step.Direction == pathing.DirNone {
			if step.Coord != pos {
				t.Fatalf("step%d: wait changed coord from %v to %v", i, pos, step.Coord)
			}
		} else if want := pos.Move(step.Direction); step.Coord != want {
			t.Fatalf("step%d: direction %v from %v gives %v, want %v",
				i, step.Direction, pos, want, step.Coord)
		}
		pos = step.Coord
		time = step.Time
	}
	if result.Cost != len(result.Steps) {
		t.Fatalf("cost: have %d, want %d", result.Cost, len(result.Steps))
	}
	if result.ArrivalTime != time {
		t.Fatalf("arrival time: have %d, want %d", result.ArrivalTime, time)
	}
	if result.Finish != pos {
		t.Fatalf("finish: have %v, want %v", result.Finish, pos)
	}
}

// The required sample: a three-cell straight corridor with a door in the
// middle cell that is open only at step 2.
func TestPeriodicAStarCorridorDoor(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A B"})

	// The middle cell {1,0} is a door.
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 1, Y: 0}: {Period: 9, OpenPhase: 2},
	}
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: 2, Y: 0}

	// Starting at step 0: move into the door at step 1? No, it's closed
	// then. Wait one step, enter at step 2, finish at step 3.
	result := pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	checkTimedPath(t, result, start, 0)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	wantSteps := []pathing.TimedStep{
		{Coord: pathing.GridCoord{X: 0, Y: 0}, Direction: pathing.DirNone, Time: 1},
		{Coord: pathing.GridCoord{X: 1, Y: 0}, Direction: pathing.DirRight, Time: 2},
		{Coord: pathing.GridCoord{X: 2, Y: 0}, Direction: pathing.DirRight, Time: 3},
	}
	if len(result.Steps) != len(wantSteps) {
		t.Fatalf("steps: have %+v, want %+v", result.Steps, wantSteps)
	}
	for i := range wantSteps {
		if result.Steps[i] != wantSteps[i] {
			t.Fatalf("steps[%d]: have %+v, want %+v", i, result.Steps[i], wantSteps[i])
		}
	}
	if result.ArrivalTime != 3 {
		t.Fatalf("arrival time: have %d, want 3", result.ArrivalTime)
	}

	// Starting at step 1: the same door opens at step 2, so no wait is
	// needed: enter at step 2, finish at step 3.
	result = pathfinder.BuildPath(grid, start, goal, layer, 1, doors)
	checkTimedPath(t, result, start, 1)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	if result.ArrivalTime != 3 {
		t.Fatalf("arrival time: have %d, want 3", result.ArrivalTime)
	}
	if len(result.Steps) != 2 {
		t.Fatalf("steps count: have %d, want 2", len(result.Steps))
	}
}

func TestPeriodicAStarWaitsForNextOpening(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A B"})
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 1, Y: 0}: {Period: 9, OpenPhase: 2},
	}
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{})
	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: 2, Y: 0}

	// Starting at step 2: the door was just opened, the next opening is
	// at step 11. The earliest route waits until then.
	result := pathfinder.BuildPath(grid, start, goal, layer, 2, doors)
	checkTimedPath(t, result, start, 2)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	if result.ArrivalTime != 12 {
		t.Fatalf("arrival time: have %d, want 12", result.ArrivalTime)
	}
	// 8 waits + door entry + finish.
	if len(result.Steps) != 10 {
		t.Fatalf("steps count: have %d, want 10", len(result.Steps))
	}
	for i := 0; i < 8; i++ {
		if result.Steps[i].Direction != pathing.DirNone {
			t.Fatalf("step%d: have %v, want a wait", i, result.Steps[i].Direction)
		}
	}
	if result.Steps[8].Direction != pathing.DirRight || result.Steps[8].Time != 11 {
		t.Fatalf("step8: have %+v, want a Right move at 11", result.Steps[8])
	}
	if result.Steps[9].Direction != pathing.DirRight || result.Steps[9].Time != 12 {
		t.Fatalf("step9: have %+v, want a Right move at 12", result.Steps[9])
	}
}

func TestPeriodicAStarDifferentDoorPeriods(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A .. B"})
	// Door at {2,0} opens every 4 steps; door at {4,0} opens every 6 steps.
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 2, Y: 0}: {Period: 4, OpenPhase: 0},
		{X: 4, Y: 0}: {Period: 6, OpenPhase: 0},
	}
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{})
	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: 5, Y: 0}

	result := pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	checkTimedPath(t, result, start, 0)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	// Earliest door entries: {2,0} at 4, {3,0} at 5, {4,0} at 6, goal at 7.
	if result.ArrivalTime != 7 {
		t.Fatalf("arrival time: have %d, want 7", result.ArrivalTime)
	}

	// The same cell may be visited at different door phases; the search
	// must not merge them. With a friendly phase both doors are passable.
	doors = map[pathing.GridCoord]pathing.Door{
		{X: 2, Y: 0}: {Period: 2, OpenPhase: 0},
		{X: 4, Y: 0}: {Period: 3, OpenPhase: 0},
	}
	result = pathfinder.BuildPath(grid, start, goal, layer, 1, doors)
	checkTimedPath(t, result, start, 1)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	// Enter {2,0} when 2%2 == 0 at time 4, then {3,0} at 5.
	// The door at {4,0} needs 6%3 == 0, so the character waits at {3,0}
	// one step and enters it at 6. The goal is reached at 7.
	if result.ArrivalTime != 7 {
		t.Fatalf("arrival time: have %d, want 7", result.ArrivalTime)
	}
}

func TestPeriodicAStarNoSolution(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A B"})
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{})
	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: 2, Y: 0}

	// A door with a non-positive period never opens.
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 1, Y: 0}: {Period: 0},
	}
	result := pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	checkTimedPath(t, result, start, 0)
	if !result.Partial {
		t.Fatalf("expected a partial result")
	}
	if result.Finish != start {
		t.Fatalf("finish: have %v, want %v", result.Finish, start)
	}
	if result.ArrivalTime != 0 {
		t.Fatalf("arrival time: have %d, want 0", result.ArrivalTime)
	}

	// A closed door cannot be bypassed in a one-cell-wide corridor.
	doors = map[pathing.GridCoord]pathing.Door{
		{X: 1, Y: 0}: {Period: 1000000, OpenPhase: 500000},
	}
	result = pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	if !result.Partial || result.Finish != start {
		t.Fatalf("expected a partial result at the start, got %+v", result)
	}
}

func TestPeriodicAStarStaticWalls(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{
		"..x..",
		"..B..",
		"..x..",
		"A.x..",
	})
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{})
	start := pathing.GridCoord{X: 0, Y: 3}
	goal := pathing.GridCoord{X: 2, Y: 1}

	// Static blocking must work exactly like it does for the static API.
	result := pathfinder.BuildPath(grid, start, goal, layer, 0, nil)
	checkTimedPath(t, result, start, 0)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	if result.ArrivalTime != start.Dist(goal) {
		t.Fatalf("arrival time: have %d, want %d", result.ArrivalTime, start.Dist(goal))
	}

	// Same result when doors are supplied, but none of them is on the route.
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 10, Y: 10}: {Period: 2, OpenPhase: 0},
	}
	withDoors := pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	if withDoors.ArrivalTime != result.ArrivalTime {
		t.Fatalf("arrival time with unused doors: have %d, want %d",
			withDoors.ArrivalTime, result.ArrivalTime)
	}
}

func TestPeriodicAStarBudget(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A B"})
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{MaxStates: 4})
	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: 2, Y: 0}

	// The door opens far in the future; the search must stop at the budget
	// instead of expanding wait states forever.
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 1, Y: 0}: {Period: 70000, OpenPhase: 40000},
	}
	result := pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	if !result.Partial {
		t.Fatalf("expected a partial result because of the search budget")
	}
	if result.Finish != start {
		t.Fatalf("finish: have %v, want %v", result.Finish, start)
	}
	if len(result.Steps) != 0 {
		t.Fatalf("steps: have %d, want 0", len(result.Steps))
	}
}

func TestPeriodicAStarHugeCycle(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A . B"})
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{})
	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: 3, Y: 0}

	// The combined cycle of these periods exceeds the tracking limit,
	// so the search uses absolute time states. It still finds the route.
	doors := map[pathing.GridCoord]pathing.Door{
		{X: 1, Y: 0}: {Period: 1048573, OpenPhase: 1},
		{X: 2, Y: 0}: {Period: 999983, OpenPhase: 2},
	}
	result := pathfinder.BuildPath(grid, start, goal, layer, 0, doors)
	checkTimedPath(t, result, start, 0)
	if result.Partial {
		t.Fatalf("unexpected partial result")
	}
	if result.ArrivalTime != 3 {
		t.Fatalf("arrival time: have %d, want 3", result.ArrivalTime)
	}
}

func TestPeriodicAStarTrivial(t *testing.T) {
	grid, layer := makePeriodicGrid(t, []string{"A B"})
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{})
	start := pathing.GridCoord{X: 0, Y: 0}

	result := pathfinder.BuildPath(grid, start, start, layer, 5, nil)
	if result.Partial || len(result.Steps) != 0 {
		t.Fatalf("unexpected result: %+v", result)
	}
	if result.Finish != start || result.ArrivalTime != 5 || result.Cost != 0 {
		t.Fatalf("unexpected result: %+v", result)
	}
}

func TestDoorOpenAt(t *testing.T) {
	tests := []struct {
		door pathing.Door
		open []int
		shut []int
	}{
		{
			door: pathing.Door{Period: 5, OpenPhase: 2},
			open: []int{2, 7, 12, -3},
			shut: []int{0, 1, 3, 4, 5, 6, 8},
		},
		{
			door: pathing.Door{Period: 4, OpenPhase: 6},
			open: []int{2, 6, 10, -2},
			shut: []int{0, 1, 3, 4, 5},
		},
		{
			door: pathing.Door{Period: 0, OpenPhase: 0},
			shut: []int{0, 1, 2, 3},
		},
		{
			door: pathing.Door{Period: -3, OpenPhase: 1},
			shut: []int{0, 1, 2, 3},
		},
	}
	for _, test := range tests {
		for _, tm := range test.open {
			if !test.door.OpenAt(tm) {
				t.Fatalf("%+v should be open at %d", test.door, tm)
			}
		}
		for _, tm := range test.shut {
			if test.door.OpenAt(tm) {
				t.Fatalf("%+v should be shut at %d", test.door, tm)
			}
		}
	}
}

// bruteForceArrival computes the earliest arrival time by a plain BFS over
// absolute time states. It's only feasible for small maps and small cycles,
// so it's used as a reference implementation in random tests.
func bruteForceArrival(grid *pathing.Grid, from, to pathing.GridCoord, layer pathing.GridLayer, startTime int, doors map[pathing.GridCoord]pathing.Door, horizon int) (int, bool) {
	if from == to {
		return startTime, true
	}
	type state struct {
		coord pathing.GridCoord
		time  int
	}
	seen := map[state]struct{}{{coord: from, time: startTime}: {}}
	queue := []state{{coord: from, time: startTime}}
	offsets := [4]pathing.GridCoord{{X: 1}, {Y: 1}, {X: -1}, {Y: -1}}
	for len(queue) != 0 {
		cur := queue[0]
		queue = queue[1:]
		nextTime := cur.time + 1
		if nextTime > startTime+horizon {
			continue
		}
		for _, offset := range offsets {
			next := cur.coord.Add(offset)
			if next.X < 0 || next.Y < 0 || next.X >= grid.NumCols() || next.Y >= grid.NumRows() {
				continue
			}
			if grid.GetCellCost(next, layer) == 0 {
				continue
			}
			if door, ok := doors[next]; ok && !door.OpenAt(nextTime) {
				continue
			}
			if next == to {
				return nextTime, true
			}
			ns := state{coord: next, time: nextTime}
			if _, ok := seen[ns]; ok {
				continue
			}
			seen[ns] = struct{}{}
			queue = append(queue, ns)
		}
		ws := state{coord: cur.coord, time: nextTime}
		if _, ok := seen[ws]; !ok {
			seen[ws] = struct{}{}
			queue = append(queue, ws)
		}
	}
	return 0, false
}

func TestPeriodicAStarRandomAgainstBruteForce(t *testing.T) {
	rnd := rand.New(rand.NewSource(1))
	pathfinder := pathing.NewPeriodicAStar(pathing.PeriodicAStarConfig{MaxStates: 1 << 16})
	layer := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})

	const width = 5
	const height = 4
	const horizon = 40

	for iter := 0; iter < 300; iter++ {
		grid := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * width,
			WorldHeight: 32 * height,
		})
		doors := map[pathing.GridCoord]pathing.Door{}
		for y := 0; y < height; y++ {
			for x := 0; x < width; x++ {
				c := pathing.GridCoord{X: x, Y: y}
				switch rnd.Intn(10) {
				case 0:
					grid.SetCellTile(c, 1) // a wall
				case 1, 2:
					doors[c] = pathing.Door{
						Period:    rnd.Intn(4) + 1,
						OpenPhase: rnd.Intn(5),
					}
				}
			}
		}
		from := pathing.GridCoord{X: rnd.Intn(width), Y: rnd.Intn(height)}
		to := pathing.GridCoord{X: rnd.Intn(width), Y: rnd.Intn(height)}
		if grid.GetCellCost(from, layer) == 0 || grid.GetCellCost(to, layer) == 0 {
			continue
		}
		startTime := rnd.Intn(6)

		wantTime, wantFound := bruteForceArrival(grid, from, to, layer, startTime, doors, horizon)
		result := pathfinder.BuildPath(grid, from, to, layer, startTime, doors)

		if wantFound {
			if result.Partial {
				t.Fatalf("iter%d: partial result, but a route exists (arrival %d)\nfrom=%v to=%v time=%d doors=%v",
					iter, wantTime, from, to, startTime, doors)
			}
			if result.ArrivalTime != wantTime {
				t.Fatalf("iter%d: arrival time: have %d, want %d\nfrom=%v to=%v time=%d doors=%v",
					iter, result.ArrivalTime, wantTime, from, to, startTime, doors)
			}
			checkTimedPath(t, result, from, startTime)
			checkTimedRouteLegal(t, result, from, startTime, grid, layer, doors)
		} else if !result.Partial {
			// A route within the horizon may still exist beyond it;
			// if the solver found one, validate it and its path.
			checkTimedPath(t, result, from, startTime)
			checkTimedRouteLegal(t, result, from, startTime, grid, layer, doors)
			if result.ArrivalTime <= startTime {
				t.Fatalf("iter%d: impossible arrival time %d", iter, result.ArrivalTime)
			}
		}
	}
}

// checkTimedRouteLegal verifies every step against the grid and doors.
func checkTimedRouteLegal(t *testing.T, result pathing.TimedBuildPathResult, start pathing.GridCoord, startTime int, grid *pathing.Grid, layer pathing.GridLayer, doors map[pathing.GridCoord]pathing.Door) {
	t.Helper()
	pos := start
	time := startTime
	for i, step := range result.Steps {
		if step.Direction == pathing.DirNone {
			if step.Coord != pos {
				t.Fatalf("step%d: illegal wait position", i)
			}
		} else {
			if step.Coord != pos.Move(step.Direction) {
				t.Fatalf("step%d: illegal move", i)
			}
			if grid.GetCellCost(step.Coord, layer) == 0 {
				t.Fatalf("step%d: moved into a blocked cell %v", i, step.Coord)
			}
			if door, ok := doors[step.Coord]; ok && !door.OpenAt(step.Time) {
				t.Fatalf("step%d: entered a closed door %v at time %d", i, step.Coord, step.Time)
			}
		}
		pos = step.Coord
		time = step.Time
	}
	if time != result.ArrivalTime || pos != result.Finish {
		t.Fatalf("result tail mismatch: %+v", result)
	}
}
