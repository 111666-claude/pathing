package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

// replayLongPath walks the route starting at from, validating that every step
// stays inside the grid, goes to a 4-neighbor passable cell, and returns the
// sum of the entered cells' layer costs together with the final coordinate.
func replayLongPath(t *testing.T, g *pathing.Grid, from pathing.GridCoord, p pathing.LongPath, l pathing.GridLayer) (pathing.GridCoord, int) {
	t.Helper()

	pos := from
	steps := 0
	cost := 0
	for p.HasNext() {
		d := p.Next()
		next := pos.Move(d)
		if next.Dist(pos) != 1 {
			t.Fatalf("step %d is not a 4-neighbor move: %v -> %v", steps, pos, next)
		}
		cellCost := g.GetCellCost(next, l)
		if cellCost == 0 {
			t.Fatalf("step %d enters a blocked cell: %v", steps, next)
		}
		cost += int(cellCost)
		pos = next
		steps++
	}
	if steps != p.Len() {
		t.Fatalf("iterated %d steps but Len() is %d", steps, p.Len())
	}
	return pos, cost
}

// dijkstraMinCost is an independent reference implementation used to verify
// that LongAStar returns a globally cost-optimal result. It returns
// (minCost, true) for a reachable goal and (0, false) otherwise.
func dijkstraMinCost(g *pathing.Grid, from, to pathing.GridCoord, l pathing.GridLayer) (int, bool) {
	cols := g.NumCols()
	rows := g.NumRows()
	size := cols * rows

	const inf = 1<<31 - 1
	dist := make([]int, size)
	visited := make([]bool, size)
	for i := range dist {
		dist[i] = inf
	}
	start := from.Y*cols + from.X
	goal := to.Y*cols + to.X
	dist[start] = 0

	for {
		u := -1
		best := inf
		for i := 0; i < size; i++ {
			if !visited[i] && dist[i] < best {
				best = dist[i]
				u = i
			}
		}
		if u == -1 {
			return 0, false
		}
		if u == goal {
			return dist[u], true
		}
		visited[u] = true

		cx := u % cols
		cy := u / cols
		neighbors := [4]pathing.GridCoord{
			{X: cx + 1, Y: cy},
			{X: cx, Y: cy + 1},
			{X: cx - 1, Y: cy},
			{X: cx, Y: cy - 1},
		}
		for _, n := range neighbors {
			if n.X < 0 || n.Y < 0 || n.X >= cols || n.Y >= rows {
				continue
			}
			c := g.GetCellCost(n, l)
			if c == 0 {
				continue
			}
			ni := n.Y*cols + n.X
			if d := dist[u] + int(c); d < dist[ni] {
				dist[ni] = d
			}
		}
	}
}

// buildCorridorGrids builds the fixed verification graphs:
//
//  1. A straight one-row corridor of 70 steps.
//  2. A U-shaped 67x3 map whose cheap route is a 70-step bottom corridor,
//     while the middle row offers a shorter but high-cost shortcut.
//
// Tile tags: 0 = plain (layer cost 1), 1 = wall (layer cost 0),
// 2 = high-cost shortcut.
func buildStraightCorridor() (*pathing.Grid, pathing.GridCoord, pathing.GridCoord) {
	const cells = 71
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * cells,
		WorldHeight: 32,
	})
	return g, pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: cells - 1, Y: 0}
}

func buildUShapedCorridor() (*pathing.Grid, pathing.GridCoord, pathing.GridCoord) {
	const width = 67
	const height = 3
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * width,
		WorldHeight: 32 * height,
	})

	// Top row: only the start and goal columns are passable.
	for x := 1; x < width-1; x++ {
		g.SetCellTile(pathing.GridCoord{X: x, Y: 0}, 1)
	}
	// Middle row: a contiguous high-cost shortcut between the two ends.
	for x := 1; x < width-1; x++ {
		g.SetCellTile(pathing.GridCoord{X: x, Y: 1}, 2)
	}
	// Bottom row stays plain (tag 0), forming the long cheap corridor.

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: width - 1, Y: 0}
	return g, from, to
}

func TestLongAStarStraightCorridor(t *testing.T) {
	g, from, to := buildStraightCorridor()
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})

	finder := pathing.NewLongAStar(pathing.LongAStarConfig{})
	result := finder.BuildLongPath(g, from, to, l)

	if result.Status != pathing.LongPathFound {
		t.Fatalf("status = %s, want found", result.Status)
	}
	if result.Finish != to {
		t.Fatalf("finish = %v, want %v", result.Finish, to)
	}
	// Exactly 70 steps: this route can never fit the compact 56-step GridPath.
	if result.Steps.Len() != 70 {
		t.Fatalf("steps = %d, want 70", result.Steps.Len())
	}
	if result.Cost != 70 {
		t.Fatalf("cost = %d, want 70", result.Cost)
	}

	end, replayedCost := replayLongPath(t, g, from, result.Steps, l)
	if end != to {
		t.Fatalf("route ends at %v, want %v", end, to)
	}
	if replayedCost != 70 || replayedCost != result.Cost {
		t.Fatalf("replayed cost = %d, result cost = %d, want 70", replayedCost, result.Cost)
	}

	// The iterator must be rewindable and yield the same steps again.
	result.Steps.Rewind()
	count := 0
	for result.Steps.HasNext() {
		if d := result.Steps.Next(); d != pathing.DirRight {
			t.Fatalf("step %d = %v, want DirRight", count, d)
		}
		count++
	}
	if count != 70 {
		t.Fatalf("rewound iteration gave %d steps, want 70", count)
	}
}

func TestLongAStarHighCostShortcut(t *testing.T) {
	g, from, to := buildUShapedCorridor()

	// With the shortcut priced at 2, its total (65*2 + 3 = 133) exceeds the
	// 70-step plain corridor, so the globally optimal route takes the long way.
	expensiveLayer := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	finder := pathing.NewLongAStar(pathing.LongAStarConfig{})
	result := finder.BuildLongPath(g, from, to, expensiveLayer)

	if result.Status != pathing.LongPathFound {
		t.Fatalf("status = %s, want found", result.Status)
	}
	if result.Steps.Len() != 70 {
		t.Fatalf("long route steps = %d, want 70", result.Steps.Len())
	}
	if result.Cost != 70 {
		t.Fatalf("long route cost = %d, want 70", result.Cost)
	}
	end, replayedCost := replayLongPath(t, g, from, result.Steps, expensiveLayer)
	if end != to || replayedCost != 70 {
		t.Fatalf("long route replay: end=%v cost=%d", end, replayedCost)
	}

	// With the shortcut priced at 1 it becomes the cheaper 68-step route
	// (65 shortcut cells + 3 plain cells), so the optimal choice flips.
	cheapLayer := pathing.MakeGridLayer([4]uint8{1, 0, 1, 1})
	result = finder.BuildLongPath(g, from, to, cheapLayer)
	if result.Status != pathing.LongPathFound {
		t.Fatalf("status = %s, want found", result.Status)
	}
	if result.Steps.Len() != 68 {
		t.Fatalf("shortcut steps = %d, want 68", result.Steps.Len())
	}
	if result.Cost != 68 {
		t.Fatalf("shortcut cost = %d, want 68", result.Cost)
	}
	end, replayedCost = replayLongPath(t, g, from, result.Steps, cheapLayer)
	if end != to || replayedCost != 68 {
		t.Fatalf("shortcut replay: end=%v cost=%d", end, replayedCost)
	}

	// Whatever the costs are, an independent Dijkstra has to agree on the total.
	for _, hc := range []uint8{1, 2, 3, 5, 8, 200} {
		layer := pathing.MakeGridLayer([4]uint8{1, 0, hc, 1})
		wantCost, reachable := dijkstraMinCost(g, from, to, layer)
		if !reachable {
			t.Fatalf("dijkstra: goal unexpectedly unreachable for hc=%d", hc)
		}
		r := finder.BuildLongPath(g, from, to, layer)
		if r.Status != pathing.LongPathFound || r.Cost != wantCost {
			t.Fatalf("hc=%d: got status=%s cost=%d, want found cost=%d", hc, r.Status, r.Cost, wantCost)
		}
		end, gotCost := replayLongPath(t, g, from, r.Steps, layer)
		if end != to || gotCost != wantCost {
			t.Fatalf("hc=%d replay: end=%v cost=%d want cost=%d", hc, end, gotCost, wantCost)
		}
	}
}

func TestLongAStarUnreachable(t *testing.T) {
	const size = 5
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * size,
		WorldHeight: 32 * size,
	})
	// A solid wall column splits the grid.
	for y := 0; y < size; y++ {
		g.SetCellTile(pathing.GridCoord{X: 2, Y: y}, 1)
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 4}

	finder := pathing.NewLongAStar(pathing.LongAStarConfig{})
	result := finder.BuildLongPath(g, from, to, l)

	if result.Status != pathing.LongPathUnreachable {
		t.Fatalf("status = %s, want unreachable", result.Status)
	}
	if result.Finish == to {
		t.Fatalf("finish should not reach the goal on an unreachable result")
	}
	if _, reachable := dijkstraMinCost(g, from, to, l); reachable {
		t.Fatal("reference dijkstra considers the walled-off goal reachable")
	}

	// The best-effort partial route must still be a real, replayable path.
	end, cost := replayLongPath(t, g, from, result.Steps, l)
	if end != result.Finish {
		t.Fatalf("partial route ends at %v, result finish is %v", end, result.Finish)
	}
	if cost != result.Cost {
		t.Fatalf("partial route replayed cost %d != result cost %d", cost, result.Cost)
	}
	if result.Finish.X >= 2 {
		t.Fatalf("partial route crossed the wall: finish=%v", result.Finish)
	}
}

func TestLongAStarBudgetExhausted(t *testing.T) {
	g, from, to := buildStraightCorridor()
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})

	// A budget of 10 expansions cannot cover the 70-cell corridor, but the
	// goal is certainly reachable: the status must say "budget", not "no path".
	// Expanding the start counts as expansion 1, so 10 expansions explore
	// cells 0..9 and the best partial route ends 9 steps from the start.
	finder := pathing.NewLongAStar(pathing.LongAStarConfig{MaxExpansions: 10})
	result := finder.BuildLongPath(g, from, to, l)

	if result.Status != pathing.LongPathBudgetExceeded {
		t.Fatalf("status = %s, want budget_exceeded", result.Status)
	}
	if result.Finish == to {
		t.Fatal("budget-exhausted search must not claim the goal")
	}
	if result.Steps.Len() != 9 {
		t.Fatalf("partial steps = %d, want 9", result.Steps.Len())
	}
	if result.Cost != 9 {
		t.Fatalf("partial cost = %d, want 9", result.Cost)
	}
	end, cost := replayLongPath(t, g, from, result.Steps, l)
	if end != result.Finish || cost != result.Cost {
		t.Fatalf("budget partial route is inconsistent: end=%v cost=%d", end, cost)
	}

	// The same reachable problem with the budget removed is solved completely.
	unlimited := pathing.NewLongAStar(pathing.LongAStarConfig{MaxExpansions: 0})
	result = unlimited.BuildLongPath(g, from, to, l)
	if result.Status != pathing.LongPathFound || result.Steps.Len() != 70 || result.Cost != 70 {
		t.Fatalf("unlimited search: status=%s len=%d cost=%d", result.Status, result.Steps.Len(), result.Cost)
	}

	// A generous-but-finite budget still finds the goal.
	generous := pathing.NewLongAStar(pathing.LongAStarConfig{MaxExpansions: 1000})
	result = generous.BuildLongPath(g, from, to, l)
	if result.Status != pathing.LongPathFound {
		t.Fatalf("status = %s, want found", result.Status)
	}
}

func TestLongAStarBudgetVsUnreachableAreDistinct(t *testing.T) {
	// Same walled map as the unreachable test: with an unlimited budget the
	// answer is "unreachable", with a tiny budget it is "budget exceeded".
	const size = 5
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * size,
		WorldHeight: 32 * size,
	})
	for y := 0; y < size; y++ {
		g.SetCellTile(pathing.GridCoord{X: 2, Y: y}, 1)
	}
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 4, Y: 4}

	unlimited := pathing.NewLongAStar(pathing.LongAStarConfig{})
	if r := unlimited.BuildLongPath(g, from, to, l); r.Status != pathing.LongPathUnreachable {
		t.Fatalf("unlimited: status = %s, want unreachable", r.Status)
	}

	budgeted := pathing.NewLongAStar(pathing.LongAStarConfig{MaxExpansions: 2})
	r := budgeted.BuildLongPath(g, from, to, l)
	if r.Status != pathing.LongPathBudgetExceeded {
		t.Fatalf("budgeted: status = %s, want budget_exceeded", r.Status)
	}
	if r.Status == pathing.LongPathUnreachable {
		t.Fatal("budget exhaustion must never be reported as unreachable")
	}
}

func TestLongAStarEdgeCases(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * 4, WorldHeight: 32 * 4})
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	finder := pathing.NewLongAStar(pathing.LongAStarConfig{})

	// from == to: an empty, zero-cost found result.
	origin := pathing.GridCoord{X: 1, Y: 1}
	r := finder.BuildLongPath(g, origin, origin, l)
	if r.Status != pathing.LongPathFound || r.Steps.Len() != 0 || r.Cost != 0 || r.Finish != origin {
		t.Fatalf("same-cell result is wrong: %+v", r)
	}

	// A goal placed on a blocked tile can never be entered.
	blocked := pathing.GridCoord{X: 3, Y: 3}
	g.SetCellTile(blocked, 1)
	r = finder.BuildLongPath(g, origin, blocked, l)
	if r.Status != pathing.LongPathUnreachable {
		t.Fatalf("blocked goal: status = %s, want unreachable", r.Status)
	}

	// Out-of-bounds endpoints are reported as unreachable rather than panicking.
	r = finder.BuildLongPath(g, origin, pathing.GridCoord{X: 99, Y: 99}, l)
	if r.Status != pathing.LongPathUnreachable {
		t.Fatalf("oob goal: status = %s, want unreachable", r.Status)
	}
	r = finder.BuildLongPath(g, pathing.GridCoord{X: -1, Y: 0}, origin, l)
	if r.Status != pathing.LongPathUnreachable {
		t.Fatalf("oob start: status = %s, want unreachable", r.Status)
	}
}

func TestLongAStarStorageGrowthAndReuse(t *testing.T) {
	// Construct with a deliberately tiny size hint; the working storage has to
	// grow once a bigger grid is queried, and the finder must stay reusable.
	finder := pathing.NewLongAStar(pathing.LongAStarConfig{NumCols: 3, NumRows: 3})

	small := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * 3, WorldHeight: 32 * 3})
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	if r := finder.BuildLongPath(small, pathing.GridCoord{}, pathing.GridCoord{X: 2, Y: 2}, l); r.Status != pathing.LongPathFound {
		t.Fatalf("small grid query failed: %s", r.Status)
	}

	big, from, to := buildStraightCorridor()
	for i := 0; i < 3; i++ {
		r := finder.BuildLongPath(big, from, to, l)
		if r.Status != pathing.LongPathFound || r.Steps.Len() != 70 || r.Cost != 70 {
			t.Fatalf("reuse #%d: status=%s len=%d cost=%d", i, r.Status, r.Steps.Len(), r.Cost)
		}
	}

	// A zero-value config finder must handle large grids too.
	zeroHint := pathing.NewLongAStar(pathing.LongAStarConfig{})
	if r := zeroHint.BuildLongPath(big, from, to, l); r.Status != pathing.LongPathFound || r.Steps.Len() != 70 {
		t.Fatalf("zero-hint finder: status=%s len=%d", r.Status, r.Steps.Len())
	}
}

func TestLongAStarRandomMatchesDijkstra(t *testing.T) {
	rng := rand.New(rand.NewSource(42))
	layerChoices := []uint8{0, 1, 2, 3, 5, 8}

	for iteration := 0; iteration < 60; iteration++ {
		cols := 6 + rng.Intn(24)
		rows := 6 + rng.Intn(24)
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * uint(cols),
			WorldHeight: 32 * uint(rows),
		})

		// Tag 0 always stays passable so a random start/goal can be traversable.
		layerValues := [4]uint8{1, 0, 0, 0}
		for tag := 1; tag < 4; tag++ {
			layerValues[tag] = layerChoices[rng.Intn(len(layerChoices))]
		}
		l := pathing.MakeGridLayer(layerValues)

		for y := 0; y < rows; y++ {
			for x := 0; x < cols; x++ {
				if rng.Intn(100) < 30 {
					g.SetCellTile(pathing.GridCoord{X: x, Y: y}, uint8(1+rng.Intn(3)))
				}
			}
		}

		from := pathing.GridCoord{X: rng.Intn(cols), Y: rng.Intn(rows)}
		to := pathing.GridCoord{X: rng.Intn(cols), Y: rng.Intn(rows)}
		if from == to {
			to = pathing.GridCoord{X: (from.X + 1) % cols, Y: from.Y}
		}

		wantCost, reachable := dijkstraMinCost(g, from, to, l)

		finder := pathing.NewLongAStar(pathing.LongAStarConfig{})
		r := finder.BuildLongPath(g, from, to, l)

		if reachable {
			if r.Status != pathing.LongPathFound {
				t.Fatalf("iter %d: status=%s, dijkstra says reachable", iteration, r.Status)
			}
			if r.Finish != to {
				t.Fatalf("iter %d: finish=%v, want %v", iteration, r.Finish, to)
			}
			if r.Cost != wantCost {
				t.Fatalf("iter %d: cost=%d, dijkstra=%d", iteration, r.Cost, wantCost)
			}
			end, replayed := replayLongPath(t, g, from, r.Steps, l)
			if end != to || replayed != wantCost {
				t.Fatalf("iter %d: replay end=%v cost=%d, want end=%v cost=%d", iteration, end, replayed, to, wantCost)
			}
		} else {
			if r.Status != pathing.LongPathUnreachable {
				t.Fatalf("iter %d: status=%s, dijkstra says unreachable", iteration, r.Status)
			}
			end, _ := replayLongPath(t, g, from, r.Steps, l)
			if end != r.Finish {
				t.Fatalf("iter %d: partial route end=%v != finish=%v", iteration, end, r.Finish)
			}
		}

		// With a tight budget a reachable goal may remain unexpanded, but that
		// outcome has to be "budget exceeded", never a false "unreachable".
		if reachable {
			budgeted := pathing.NewLongAStar(pathing.LongAStarConfig{MaxExpansions: 1 + rng.Intn(8)})
			br := budgeted.BuildLongPath(g, from, to, l)
			if br.Status == pathing.LongPathUnreachable {
				t.Fatalf("iter %d: tight budget falsely reported unreachable", iteration)
			}
			if br.Status == pathing.LongPathFound {
				end, replayed := replayLongPath(t, g, from, br.Steps, l)
				if end != to || replayed != wantCost {
					t.Fatalf("iter %d: budgeted found route is not optimal", iteration)
				}
			} else {
				end, _ := replayLongPath(t, g, from, br.Steps, l)
				if end != br.Finish {
					t.Fatalf("iter %d: budgeted partial route is inconsistent", iteration)
				}
			}
		}
	}
}

func TestLongPathIteratorAndString(t *testing.T) {
	g, from, to := buildStraightCorridor()
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})
	finder := pathing.NewLongAStar(pathing.LongAStarConfig{})
	r := finder.BuildLongPath(g, from, to, l)

	if r.Steps.Len() <= 56 {
		t.Fatalf("long path length %d does not exceed the compact 56-step limit", r.Steps.Len())
	}

	// A copy keeps its own independent iterator state (value semantics).
	stream := r.Steps
	stream.Next()
	stream.Next()
	if r.Steps.HasNext() != true {
		t.Fatal("mutating a copy must not affect the original LongPath iterator")
	}

	// Peek does not advance, Next does.
	r.Steps.Rewind()
	first := r.Steps.Peek()
	second := r.Steps.Peek()
	if first != second || first != pathing.DirRight {
		t.Fatalf("peek semantics broken: %v %v", first, second)
	}
	if r.Steps.Next() != pathing.DirRight {
		t.Fatal("next should return the peeked direction")
	}

	if s := r.Steps.String(); len(s) < 2 || s[0] != '{' || s[len(s)-1] != '}' {
		t.Fatalf("unexpected string representation: %q", s)
	}

	// An exhausted iterator returns DirNone instead of misbehaving.
	empty := pathing.LongPath{}
	if empty.HasNext() || empty.Next() != pathing.DirNone || empty.Peek() != pathing.DirNone {
		t.Fatal("empty LongPath iterator has wrong sentinel behavior")
	}
	if empty.String() != "{}" || empty.Len() != 0 {
		t.Fatal("empty LongPath should stringify to {} and have length 0")
	}
}

func TestOldBuildPathStillPartialOnLongCorridor(t *testing.T) {
	// The existing compact API must keep its old behavior: the 70-cell corridor
	// exceeds its local window and yields a partial result capped at 56 steps.
	g, from, to := buildStraightCorridor()
	l := pathing.MakeGridLayer([4]uint8{1, 0, 2, 3})

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	r := astar.BuildPath(g, from, to, l)
	if !r.Partial {
		t.Fatal("legacy AStar BuildPath should still return a partial result beyond 56 steps")
	}
	if r.Steps.Len() > 56 {
		t.Fatalf("legacy GridPath exceeded its compact limit: %d steps", r.Steps.Len())
	}
	if r.Finish == to {
		t.Fatal("legacy partial result must not claim the destination")
	}
}
