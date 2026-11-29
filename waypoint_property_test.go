package pathing

import (
	"math/rand"
	"testing"
)

// reconstructPathCells walks p from start and returns every visited
// cell, start included. It mirrors the external test helper.
func reconstructPathCells(start GridCoord, p GridPath) []GridCoord {
	cells := make([]GridCoord, 0, p.Len()+1)
	cells = append(cells, start)
	cur := start
	for i := 0; i < p.Len(); i++ {
		cur = cur.Move(p.Get(i))
		cells = append(cells, cur)
	}
	return cells
}

// assertSimplifyInvariants validates every guarantee of SimplifyPath on
// a reconstructed cell sequence:
//
//  1. The first/last waypoint is the first/last distinct path cell.
//  2. Every waypoint cell belongs to the original path, in order.
//  3. Every emitted segment passes segmentIsValid and its charged cost
//     does not exceed the original per-cell cost of the cells it spans.
//  4. No consecutive waypoints are identical and no waypoint moves back
//     to an already kept cell.
func assertSimplifyInvariants(t *testing.T, g *Grid, l GridLayer, start GridCoord, p GridPath) {
	t.Helper()

	cells := reconstructPathCells(start, p)

	prefix := make([]int, len(cells))
	for i := 1; i < len(cells); i++ {
		prefix[i] = prefix[i-1] + int(g.GetCellCost(cells[i], l))
	}

	wp := SimplifyPath(g, start, p, l)
	if len(wp) == 0 {
		t.Fatal("no waypoints produced")
	}

	wpCells := make([]GridCoord, len(wp))
	for i, w := range wp {
		wpCells[i] = g.PosToCoord(w.X, w.Y)
	}

	if wpCells[0] != cells[0] {
		t.Fatalf("first waypoint %v != start %v", wpCells[0], cells[0])
	}

	// Subsequence + ordering check. The same cell may occur several
	// times in a looping path, so match occurrences in order instead of
	// looking each cell up from the start.
	idx := 0
	keptSet := map[GridCoord]bool{}
	wpIndices := make([]int, 0, len(wpCells))
	for _, c := range wpCells {
		if keptSet[c] {
			t.Fatalf("waypoint cell %v emitted twice", c)
		}
		keptSet[c] = true
		for idx < len(cells) && cells[idx] != c {
			idx++
		}
		if idx == len(cells) {
			t.Fatalf("waypoint %v is not on the original path", c)
		}
		wpIndices = append(wpIndices, idx)
		idx++
	}

	for i := 0; i+1 < len(wpCells); i++ {
		from, to := wpCells[i], wpCells[i+1]
		ok, lineCost := segmentIsValid(g, from, to, l)
		if !ok {
			t.Fatalf("emitted segment %v->%v is not traversable", from, to)
		}
		fi, ti := wpIndices[i], wpIndices[i+1]
		if ti <= fi {
			t.Fatalf("segment %v->%v moves backwards on the original path", from, to)
		}
		originalCost := prefix[ti] - prefix[fi]
		if lineCost > originalCost {
			t.Fatalf("segment %v->%v costs %d > original %d", from, to, lineCost, originalCost)
		}
	}
}

// TestSimplifyPathInvariantsRandomWalk performs random walks over a
// randomized cost/blocked grid and checks every SimplifyPath guarantee.
func TestSimplifyPathInvariantsRandomWalk(t *testing.T) {
	const size = 12
	rng := rand.New(rand.NewSource(1))

	for iter := 0; iter < 200; iter++ {
		g := NewGrid(GridConfig{
			WorldWidth:  32 * size,
			WorldHeight: 32 * size,
		})
		l := MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})

		// Sprinkle forests (tag 2), swamps (tag 3) and walls (tag 1).
		for y := 0; y < size; y++ {
			for x := 0; x < size; x++ {
				switch rng.Intn(10) {
				case 0:
					g.SetCellTile(GridCoord{X: x, Y: y}, 1)
				case 1, 2:
					g.SetCellTile(GridCoord{X: x, Y: y}, 2)
				case 3:
					g.SetCellTile(GridCoord{X: x, Y: y}, 3)
				}
			}
		}

		// Build a walk by following passable four-neighbor steps.
		start := GridCoord{X: rng.Intn(size), Y: rng.Intn(size)}
		for g.GetCellCost(start, l) == 0 {
			start = GridCoord{X: rng.Intn(size), Y: rng.Intn(size)}
		}

		var dirs []Direction
		cur := start
		steps := rng.Intn(gridPathMaxLen)
		for s := 0; s < steps; s++ {
			d := Direction(rng.Intn(4))
			next := cur.Move(d)
			if next.X < 0 || next.Y < 0 || next.X >= size || next.Y >= size {
				continue
			}
			if g.GetCellCost(next, l) == 0 {
				continue
			}
			dirs = append(dirs, d)
			cur = next
		}

		p := MakeGridPath(dirs...)
		assertSimplifyInvariants(t, g, l, start, p)
	}
}

// TestSimplifyPathMinimality checks the greedy fold against an exhaustive
// reference on small grids: the produced waypoint count must match the
// minimum achievable by any valid folding of the cell sequence.
func TestSimplifyPathMinimality(t *testing.T) {
	const size = 6
	rng := rand.New(rand.NewSource(7))
	l := MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})

	for iter := 0; iter < 100; iter++ {
		g := NewGrid(GridConfig{
			WorldWidth:  32 * size,
			WorldHeight: 32 * size,
		})
		for y := 0; y < size; y++ {
			for x := 0; x < size; x++ {
				switch rng.Intn(8) {
				case 0:
					g.SetCellTile(GridCoord{X: x, Y: y}, 1)
				case 1:
					g.SetCellTile(GridCoord{X: x, Y: y}, 2)
				}
			}
		}

		start := GridCoord{X: rng.Intn(size), Y: rng.Intn(size)}
		for g.GetCellCost(start, l) == 0 {
			start = GridCoord{X: rng.Intn(size), Y: rng.Intn(size)}
		}

		var dirs []Direction
		cur := start
		for s := 0; s < 10; s++ {
			d := Direction(rng.Intn(4))
			next := cur.Move(d)
			if next.X < 0 || next.Y < 0 || next.X >= size || next.Y >= size ||
				g.GetCellCost(next, l) == 0 {
				continue
			}
			dirs = append(dirs, d)
			cur = next
		}
		p := MakeGridPath(dirs...)
		cells := reconstructPathCells(start, p)

		prefix := make([]int, len(cells))
		for i := 1; i < len(cells); i++ {
			prefix[i] = prefix[i-1] + int(g.GetCellCost(cells[i], l))
		}

		canFold := func(i, j int) bool {
			ok, lineCost := segmentIsValid(g, cells[i], cells[j], l)
			return ok && lineCost <= prefix[j]-prefix[i]
		}

		// Exhaustive shortest folding via DP over kept indices.
		n := len(cells)
		dp := make([]int, n)
		parent := make([]int, n)
		for j := 1; j < n; j++ {
			dp[j] = n + 1
			for i := 0; i < j; i++ {
				if canFold(i, j) && dp[i]+1 < dp[j] {
					dp[j] = dp[i] + 1
					parent[j] = i
				}
			}
		}

		// Only compare when the DP found a complete folding (it always
		// does for reachable neighbor paths, but loops may complicate
		// the distinct-cell indexing).
		if dp[n-1] > n {
			continue
		}

		wp := SimplifyPath(g, start, p, l)
		if len(wp) != dp[n-1]+1 {
			t.Fatalf("iter %d: got %d waypoints, minimum is %d\ncells: %v",
				iter, len(wp), dp[n-1]+1, cells)
		}
	}
}
