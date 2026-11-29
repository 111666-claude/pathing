package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

// newTourTestGrid parses a simple ASCII map:
// 'x' is a blocked cell, '2' is a cost-2 cell, '3' is a cost-3 cell,
// and ' ', '.', '1' are cost-1 cells. Remaining characters are named marks.
func newTourTestGrid(tb testing.TB, rows []string) (*pathing.Grid, map[byte]pathing.GridCoord) {
	tb.Helper()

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
			case 'x':
				g.SetCellTile(cell, 1)
			case '2':
				g.SetCellTile(cell, 2)
			case '3':
				g.SetCellTile(cell, 3)
			case ' ', '.', '1':
				// Default passable tile.
			default:
				marks[ch] = cell
			}
		}
	}

	return g, marks
}

func uniqueTourCoords(coords []pathing.GridCoord) []pathing.GridCoord {
	var result []pathing.GridCoord
	for _, c := range coords {
		dup := false
		for _, other := range result {
			if other == c {
				dup = true
				break
			}
		}
		if !dup {
			result = append(result, c)
		}
	}
	return result
}

// checkTourValidates simulates the tour and checks the basic invariants:
// the route starts and ends at the camp, consists of adjacent cells,
// avoids blocked cells, visits every checkpoint, and its reported cost
// matches the sum of the entered cell costs.
func checkTourValidates(t *testing.T, g *pathing.Grid, l pathing.GridLayer, camp pathing.GridCoord, checkpoints []pathing.GridCoord, result pathing.TourResult) {
	t.Helper()

	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	path := result.Path
	if len(path) == 0 {
		t.Fatalf("empty path for a non-empty checkpoint set")
	}
	if path[0] != camp {
		t.Fatalf("path starts at %v, want camp %v", path[0], camp)
	}
	if path[len(path)-1] != camp {
		t.Fatalf("path ends at %v, want camp %v", path[len(path)-1], camp)
	}

	computedCost := 0
	for i := 1; i < len(path); i++ {
		prev := path[i-1]
		cur := path[i]
		if dist := prev.Dist(cur); dist != 1 {
			t.Fatalf("illegal transition %v -> %v at index %d", prev, cur, i)
		}
		cost := g.GetCellCost(cur, l)
		if cost == 0 {
			t.Fatalf("enters blocked cell %v at index %d", cur, i)
		}
		computedCost += int(cost)
	}
	if computedCost != result.Cost {
		t.Fatalf("cost=%d, want %d (recomputed from the path)", result.Cost, computedCost)
	}

	visited := make(map[pathing.GridCoord]bool)
	for _, c := range path {
		for _, checkpoint := range checkpoints {
			if c == checkpoint {
				visited[c] = true
			}
		}
	}
	for _, checkpoint := range checkpoints {
		if !visited[checkpoint] {
			t.Fatalf("checkpoint %v was not visited", checkpoint)
		}
	}

	unique := uniqueTourCoords(checkpoints)
	if len(result.Order) != len(unique) {
		t.Fatalf("order=%v, want %d unique checkpoints", result.Order, len(unique))
	}
	if len(result.Visited) != len(unique) {
		t.Fatalf("visited=%v, want %d unique checkpoints", result.Visited, len(unique))
	}
}

func TestTourFourCellLine(t *testing.T) {
	// A four-cell straight line. The camp is at one end,
	// the checkpoints are in the middle and at the other end.
	//
	//   C * . c
	//
	// The shortest tour goes all the way to the end and back:
	// camp{0,0} -> {1,0} -> {2,0} -> {3,0} -> {2,0} -> {1,0} -> {0,0}.
	rows := []string{
		"C*.c",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{marks['*'], marks['c']}
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != 6 {
		t.Fatalf("cost=%d, want 6", result.Cost)
	}

	wantPath := []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: 1, Y: 0},
		{X: 2, Y: 0},
		{X: 3, Y: 0},
		{X: 2, Y: 0},
		{X: 1, Y: 0},
		{X: 0, Y: 0},
	}
	if len(result.Path) != len(wantPath) {
		t.Fatalf("path=%v, want %v", result.Path, wantPath)
	}
	for i := range wantPath {
		if result.Path[i] != wantPath[i] {
			t.Fatalf("path=%v, want %v", result.Path, wantPath)
		}
	}

	// The middle checkpoint is on the way to the end; the formal order
	// reflects that.
	wantOrder := []pathing.GridCoord{{X: 1, Y: 0}, {X: 3, Y: 0}}
	if len(result.Order) != 2 || result.Order[0] != wantOrder[0] || result.Order[1] != wantOrder[1] {
		t.Fatalf("order=%v, want %v", result.Order, wantOrder)
	}
	checkTourValidates(t, g, l, marks['C'], checkpoints, result)
}

func TestTourFourCellLineDoesNotAffectAStar(t *testing.T) {
	rows := []string{
		"C*.c",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})
	_ = planner.BuildTour(g, marks['C'], []pathing.GridCoord{marks['*'], marks['c']}, l)

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	r := astar.BuildPath(g, marks['C'], marks['c'], l)
	if r.Partial {
		t.Fatalf("single AStar path is unexpectedly partial")
	}
	if r.Cost != 3 || r.Steps.Len() != 3 {
		t.Fatalf("single AStar cost=%d len=%d, want cost=3 len=3", r.Cost, r.Steps.Len())
	}
	if r.Finish != marks['c'] {
		t.Fatalf("single AStar finishes at %v, want %v", r.Finish, marks['c'])
	}
}

func TestTourNoCheckpoints(t *testing.T) {
	rows := []string{
		"C..",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	for _, checkpoints := range [][]pathing.GridCoord{nil, {}} {
		result := planner.BuildTour(g, marks['C'], checkpoints, l)
		if result.Status != pathing.TourOK {
			t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
		}
		if result.Cost != 0 || len(result.Path) != 0 || len(result.Order) != 0 || len(result.Visited) != 0 {
			t.Fatalf("cost=%d path=%v order=%v visited=%v, want all empty",
				result.Cost, result.Path, result.Order, result.Visited)
		}
	}
}

func TestTourDuplicateCheckpoints(t *testing.T) {
	rows := []string{
		"C*.c",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{
		marks['*'],
		marks['c'],
		marks['*'], // duplicate
		marks['c'], // duplicate
	}
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != 6 {
		t.Fatalf("cost=%d, want 6", result.Cost)
	}
	if len(result.Order) != 2 {
		t.Fatalf("order=%v, want 2 unique checkpoints", result.Order)
	}
	checkTourValidates(t, g, l, marks['C'], checkpoints, result)
}

func TestTourCampIsACheckpoint(t *testing.T) {
	rows := []string{
		"C*.c",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{marks['C'], marks['*'], marks['c']}
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != 6 {
		t.Fatalf("cost=%d, want 6 (the camp checkpoint is free)", result.Cost)
	}
	checkTourValidates(t, g, l, marks['C'], checkpoints, result)
}

func TestTourChoosesOptimalOrder(t *testing.T) {
	// A 3x3 open room. The camp is at one corner, the checkpoints
	// are P={2,0}, Q={0,2}, R={2,2}.
	//
	// If the requested order [P, Q, R] was followed segment by segment,
	// the cost would be 2 + 4 + 2 + 4 = 12.
	// The optimal tour is 8: camp -> P -> R -> Q -> camp.
	rows := []string{
		"C.P",
		"...",
		"Q.R",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{marks['P'], marks['Q'], marks['R']}
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != 8 {
		t.Fatalf("cost=%d, want 8 (optimal order, not the 12 of the naive order)", result.Cost)
	}

	// The lexicographically smallest optimal order (by first occurrence)
	// is P, R, Q.
	wantOrder := []pathing.GridCoord{marks['P'], marks['R'], marks['Q']}
	if len(result.Order) != len(wantOrder) {
		t.Fatalf("order=%v, want %v", result.Order, wantOrder)
	}
	for i := range wantOrder {
		if result.Order[i] != wantOrder[i] {
			t.Fatalf("order=%v, want %v", result.Order, wantOrder)
		}
	}
	checkTourValidates(t, g, l, marks['C'], checkpoints, result)
}

func TestTourPassThroughCheckpoint(t *testing.T) {
	// A straight line: camp at 0, B at 3, A at 5.
	// The two checkpoint orders cost the same (10), so the deterministic
	// tie-break picks the first-occurrence order [A, B].
	// The path to A goes through B, so B is visited first even though
	// it's formally second. It must not be visited (or counted) twice.
	rows := []string{
		"c..B.A",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{marks['A'], marks['B']}
	result := planner.BuildTour(g, marks['c'], checkpoints, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != 10 {
		t.Fatalf("cost=%d, want 10", result.Cost)
	}
	if len(result.Order) != 2 || result.Order[0] != marks['A'] || result.Order[1] != marks['B'] {
		t.Fatalf("order=%v, want [A B]", result.Order)
	}
	if len(result.Visited) != 2 || result.Visited[0] != marks['B'] || result.Visited[1] != marks['A'] {
		t.Fatalf("visited=%v, want [B A] (B is passed through first)", result.Visited)
	}
	checkTourValidates(t, g, l, marks['c'], checkpoints, result)
}

func TestTourDeterministicTie(t *testing.T) {
	// Camp in the middle with two equidistant checkpoints.
	// Both visit orders cost 8; the smaller first-occurrence order wins.
	rows := []string{
		"A.c.B",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)

	for i := 0; i < 20; i++ {
		planner := pathing.NewTourPlanner(pathing.TourConfig{})
		result := planner.BuildTour(g, marks['c'], []pathing.GridCoord{marks['A'], marks['B']}, l)
		if result.Status != pathing.TourOK {
			t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
		}
		if result.Cost != 8 {
			t.Fatalf("cost=%d, want 8", result.Cost)
		}
		if len(result.Order) != 2 || result.Order[0] != marks['A'] || result.Order[1] != marks['B'] {
			t.Fatalf("order=%v, want [A B] (deterministic tie-break)", result.Order)
		}
	}
}

func TestTourWithMovementCosts(t *testing.T) {
	// The route from the camp to A has to cross a cost-2 cell
	// and the route to B crosses a cost-3 cell.
	//
	//   c 2 A 3 B
	//
	// On a line the two visit orders have the same total cost;
	// the point of this test is the cost accounting, not the order.
	// The tour cost is 14:
	//   camp -> {1}(2) -> A(1) -> {3}(3) -> B(1) -> {3}(3) -> {2}(1) -> {1}(2) -> camp(1).
	rows := []string{
		"c2A3B",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	result := planner.BuildTour(g, marks['c'], []pathing.GridCoord{marks['A'], marks['B']}, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != 14 {
		t.Fatalf("cost=%d, want 14", result.Cost)
	}
	checkTourValidates(t, g, l, marks['c'], []pathing.GridCoord{marks['A'], marks['B']}, result)
}

func TestTourMatchesBruteForce(t *testing.T) {
	// Cross-check the dynamic programming result against a brute-force
	// enumeration of all checkpoint permutations on a small costed map.
	rows := []string{
		"C.P.",
		"2.3.",
		".Q.R",
		"....",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	g, marks := newTourTestGrid(t, rows)
	checkpoints := []pathing.GridCoord{marks['C'], marks['P'], marks['Q'], marks['R']}

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	segCost := func(from, to pathing.GridCoord) (int, bool) {
		if from == to {
			return 0, true
		}
		r := astar.BuildPath(g, from, to, l)
		return r.Cost, !r.Partial && r.Finish == to
	}
	routeCost := func(order []pathing.GridCoord) (int, bool) {
		total := 0
		cur := marks['C']
		for _, c := range order {
			cost, ok := segCost(cur, c)
			if !ok {
				return 0, false
			}
			total += cost
			cur = c
		}
		cost, ok := segCost(cur, marks['C'])
		if !ok {
			return 0, false
		}
		return total + cost, true
	}

	best := -1
	perms := [][]int{
		{0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 1, 3}, {0, 2, 3, 1}, {0, 3, 1, 2}, {0, 3, 2, 1},
		{1, 0, 2, 3}, {1, 0, 3, 2}, {1, 2, 0, 3}, {1, 2, 3, 0}, {1, 3, 0, 2}, {1, 3, 2, 0},
		{2, 0, 1, 3}, {2, 0, 3, 1}, {2, 1, 0, 3}, {2, 1, 3, 0}, {2, 3, 0, 1}, {2, 3, 1, 0},
		{3, 0, 1, 2}, {3, 0, 2, 1}, {3, 1, 0, 2}, {3, 1, 2, 0}, {3, 2, 0, 1}, {3, 2, 1, 0},
	}
	for _, perm := range perms {
		var order []pathing.GridCoord
		for _, idx := range perm {
			order = append(order, checkpoints[idx])
		}
		cost, ok := routeCost(order)
		if !ok {
			continue
		}
		if best == -1 || cost < best {
			best = cost
		}
	}

	planner := pathing.NewTourPlanner(pathing.TourConfig{})
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
	}
	if result.Cost != best {
		t.Fatalf("cost=%d, want the brute-force optimum %d", result.Cost, best)
	}
	checkTourValidates(t, g, l, marks['C'], checkpoints, result)
}

func TestTourTooManyCheckpoints(t *testing.T) {
	rows := []string{
		"C....",
		".....",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, _ := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{MaxCheckpoints: 2})

	checkpoints := []pathing.GridCoord{
		{X: 1, Y: 0},
		{X: 2, Y: 0},
		{X: 3, Y: 0},
	}
	result := planner.BuildTour(g, pathing.GridCoord{X: 0, Y: 0}, checkpoints, l)
	if result.Status != pathing.TourTooManyCheckpoints {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourTooManyCheckpoints)
	}

	// Duplicates don't count towards the limit.
	dups := []pathing.GridCoord{
		{X: 1, Y: 0},
		{X: 1, Y: 0},
		{X: 2, Y: 0},
	}
	result = planner.BuildTour(g, pathing.GridCoord{X: 0, Y: 0}, dups, l)
	if result.Status != pathing.TourOK {
		t.Fatalf("status=%s, want %s (duplicates should not count)", result.Status, pathing.TourOK)
	}
	if result.Cost != 4 {
		t.Fatalf("cost=%d, want 4", result.Cost)
	}
}

func TestTourCheckpointLimitClamp(t *testing.T) {
	planner := pathing.NewTourPlanner(pathing.TourConfig{MaxCheckpoints: 100})
	if got := planner.MaxCheckpoints(); got != 12 {
		t.Fatalf("MaxCheckpoints()=%d, want the safe upper bound 12", got)
	}

	planner = pathing.NewTourPlanner(pathing.TourConfig{})
	if got := planner.MaxCheckpoints(); got != 10 {
		t.Fatalf("MaxCheckpoints()=%d, want the default 10", got)
	}

	planner = pathing.NewTourPlanner(pathing.TourConfig{MaxCheckpoints: 1})
	if got := planner.MaxCheckpoints(); got != 1 {
		t.Fatalf("MaxCheckpoints()=%d, want 1", got)
	}
}

func TestTourInvalidStart(t *testing.T) {
	rows := []string{
		"x.C",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, _ := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	result := planner.BuildTour(g, pathing.GridCoord{X: 0, Y: 0}, []pathing.GridCoord{{X: 2, Y: 0}}, l)
	if result.Status != pathing.TourInvalidStart {
		t.Fatalf("blocked camp status=%s, want %s", result.Status, pathing.TourInvalidStart)
	}

	result = planner.BuildTour(g, pathing.GridCoord{X: -1, Y: 0}, []pathing.GridCoord{{X: 2, Y: 0}}, l)
	if result.Status != pathing.TourInvalidStart {
		t.Fatalf("out-of-bounds camp status=%s, want %s", result.Status, pathing.TourInvalidStart)
	}
}

func TestTourUnreachableCheckpoint(t *testing.T) {
	// The camp is sealed inside a room; only one checkpoint is reachable.
	rows := []string{
		"xxxxx",
		"xC..A",
		"xxxxx",
		"..B..",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{marks['A'], marks['B']}
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourUnreachable {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourUnreachable)
	}
	if len(result.Unreachable) != 1 || result.Unreachable[0] != marks['B'] {
		t.Fatalf("unreachable=%v, want [B]", result.Unreachable)
	}
}

func TestTourBlockedCheckpoint(t *testing.T) {
	// A checkpoint on a blocked cell is unreachable.
	rows := []string{
		"C.x.",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, _ := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	result := planner.BuildTour(g, pathing.GridCoord{X: 0, Y: 0}, []pathing.GridCoord{{X: 2, Y: 0}}, l)
	if result.Status != pathing.TourUnreachable {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourUnreachable)
	}
	if len(result.Unreachable) != 1 || result.Unreachable[0] != (pathing.GridCoord{X: 2, Y: 0}) {
		t.Fatalf("unreachable=%v, want [{2 0}]", result.Unreachable)
	}
}

func TestTourReuse(t *testing.T) {
	rows := []string{
		"...",
		"C..",
		".B.",
		"..A",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{marks['A'], marks['B']}
	for i := 0; i < 10; i++ {
		result := planner.BuildTour(g, marks['C'], checkpoints, l)
		checkTourValidates(t, g, l, marks['C'], checkpoints, result)
		if result.Cost != 8 {
			t.Fatalf("iteration %d: cost=%d, want 8", i, result.Cost)
		}
		if len(result.Order) != 2 || result.Order[0] != marks['A'] || result.Order[1] != marks['B'] {
			t.Fatalf("iteration %d: order=%v, want [A B]", i, result.Order)
		}
	}
}

func TestTourSegmentLengthLimit(t *testing.T) {
	// The AStar per-segment path length is limited. Every checkpoint is
	// reachable in principle, but a single segment can't be built, so the
	// tour is reported as unreachable rather than as a partial route.
	const size = 60
	row := make([]byte, size)
	for i := range row {
		row[i] = '.'
	}
	row[0] = 'C'
	row[size-1] = 'A'

	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, []string{string(row)})
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	result := planner.BuildTour(g, marks['C'], []pathing.GridCoord{marks['A']}, l)
	if result.Status != pathing.TourUnreachable {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourUnreachable)
	}
	// The camp and A are 59 cells apart, which exceeds the AStar path
	// length cap. The checkpoint can't be connected to the camp, so it's
	// named in Unreachable and no partial route is returned.
	if len(result.Unreachable) != 1 || result.Unreachable[0] != marks['A'] {
		t.Fatalf("unreachable=%v, want [%v]", result.Unreachable, marks['A'])
	}
	if len(result.Path) != 0 || len(result.Order) != 0 {
		t.Fatalf("path=%v order=%v, want empty on failure", result.Path, result.Order)
	}
}

func BenchmarkTour(b *testing.B) {
	rows := []string{
		"C2.P.3..",
		"x2.1....",
		"..x..2..",
		"2.Q.....",
		"....2.3.",
		"..2..xR.",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	g, marks := newTourTestGrid(b, rows)
	checkpoints := []pathing.GridCoord{marks['P'], marks['Q'], marks['R']}
	planner := pathing.NewTourPlanner(pathing.TourConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		result := planner.BuildTour(g, marks['C'], checkpoints, l)
		if result.Status != pathing.TourOK {
			b.Fatalf("status=%s, want %s", result.Status, pathing.TourOK)
		}
	}
}

func TestTourOutOfBoundsCheckpoint(t *testing.T) {
	rows := []string{
		"C..",
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	g, marks := newTourTestGrid(t, rows)
	planner := pathing.NewTourPlanner(pathing.TourConfig{})

	checkpoints := []pathing.GridCoord{{X: 5, Y: 0}, {X: -1, Y: 0}}
	result := planner.BuildTour(g, marks['C'], checkpoints, l)
	if result.Status != pathing.TourUnreachable {
		t.Fatalf("status=%s, want %s", result.Status, pathing.TourUnreachable)
	}
	if len(result.Unreachable) != 2 {
		t.Fatalf("unreachable=%v, want both out-of-bounds checkpoints", result.Unreachable)
	}
}

func TestTourRandomAgainstBruteForce(t *testing.T) {
	r := rand.New(rand.NewSource(0x5eed))
	tags := [4]uint8{1, 0, 2, 3}

	for iter := 0; iter < 200; iter++ {
		const numCols, numRows = 5, 4
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * numCols,
			WorldHeight: 32 * numRows,
		})
		for y := 0; y < numRows; y++ {
			for x := 0; x < numCols; x++ {
				g.SetCellTile(pathing.GridCoord{X: x, Y: y}, tags[r.Intn(len(tags))])
			}
		}
		l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})

		camp := pathing.GridCoord{X: r.Intn(numCols), Y: r.Intn(numRows)}
		if g.GetCellCost(camp, l) == 0 {
			continue // Skip invalid camps; they have their own test.
		}

		numCheckpoints := r.Intn(4) // 0..3
		checkpoints := make([]pathing.GridCoord, 0, numCheckpoints)
		for i := 0; i < numCheckpoints; i++ {
			checkpoints = append(checkpoints, pathing.GridCoord{
				X: r.Intn(numCols),
				Y: r.Intn(numRows),
			})
		}
		checkpoints = uniqueTourCoords(checkpoints)

		astar := pathing.NewAStar(pathing.AStarConfig{
			NumCols: numCols,
			NumRows: numRows,
		})
		segCost := func(from, to pathing.GridCoord) (int, bool) {
			if from == to {
				return 0, true
			}
			res := astar.BuildPath(g, from, to, l)
			return res.Cost, !res.Partial && res.Finish == to
		}
		// Report a checkpoint as unreachable when the camp can't reach it.
		var bad []pathing.GridCoord
		for _, c := range checkpoints {
			if _, ok := segCost(camp, c); !ok {
				bad = append(bad, c)
			}
		}
		if len(bad) != 0 {
			planner := pathing.NewTourPlanner(pathing.TourConfig{})
			result := planner.BuildTour(g, camp, checkpoints, l)
			if result.Status != pathing.TourUnreachable {
				t.Fatalf("iter %d: status=%s, want %s", iter, result.Status, pathing.TourUnreachable)
			}
			if len(result.Unreachable) != len(bad) {
				t.Fatalf("iter %d: unreachable=%v, want %v", iter, result.Unreachable, bad)
			}
			for _, c := range bad {
				found := false
				for _, got := range result.Unreachable {
					if got == c {
						found = true
						break
					}
				}
				if !found {
					t.Fatalf("iter %d: %v missing from unreachable=%v", iter, c, result.Unreachable)
				}
			}
			continue
		}

		// Every checkpoint is reachable from the camp.
		// Enumerate the unique checkpoint permutations (with the camp at both ends).
		best := -1
		var rec func(order []pathing.GridCoord, remaining []pathing.GridCoord)
		rec = func(order []pathing.GridCoord, remaining []pathing.GridCoord) {
			if len(remaining) == 0 {
				total := 0
				cur := camp
				ok := true
				for _, c := range order {
					var cost int
					if cost, ok = segCost(cur, c); !ok {
						break
					}
					total += cost
					cur = c
				}
				if ok {
					var cost int
					if cost, ok = segCost(cur, camp); ok {
						total += cost
					}
				}
				if ok && (best == -1 || total < best) {
					best = total
				}
				return
			}
			for i, c := range remaining {
				next := append(append([]pathing.GridCoord{}, remaining[:i]...), remaining[i+1:]...)
				rec(append(order, c), next)
			}
		}
		rec(nil, checkpoints)

		planner := pathing.NewTourPlanner(pathing.TourConfig{})
		result := planner.BuildTour(g, camp, checkpoints, l)
		if len(checkpoints) == 0 {
			if result.Status != pathing.TourOK || result.Cost != 0 || len(result.Path) != 0 {
				t.Fatalf("iter %d: empty-tour result: status=%s cost=%d path=%v", iter, result.Status, result.Cost, result.Path)
			}
			continue
		}
		if result.Status != pathing.TourOK {
			// A complete tour might still be impossible due to per-segment
			// length limits; on a 5x4 grid that can't happen.
			t.Fatalf("iter %d: status=%s, want %s", iter, result.Status, pathing.TourOK)
		}
		if result.Cost != best {
			t.Fatalf("iter %d: cost=%d, want brute-force optimum %d (camp=%v checkpoints=%v)",
				iter, result.Cost, best, camp, checkpoints)
		}
		checkTourValidates(t, g, l, camp, checkpoints, result)
	}
}
