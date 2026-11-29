package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

func TestFlowFieldThreeCells(t *testing.T) {
	// A single row of three cells.
	// The left cell costs 1, the middle cell costs 5, the right cell costs 1.
	// The target is the right cell.
	// A reverse Dijkstra from the target:
	//   target (right)  => remaining cost 0 (the target is free to "reach")
	//   middle         => enter target (1)                     => cost 1
	//   left           => enter middle (5) + enter target (1)  => cost 6
	// There is only one route, so the next step from the left cell is DirRight.
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * 32,
		WorldHeight: 32,
	})
	l := pathing.MakeGridLayer([8]uint8{0, 1, 5, 1})

	left := pathing.GridCoord{X: 0, Y: 0}
	middle := pathing.GridCoord{X: 1, Y: 0}
	right := pathing.GridCoord{X: 2, Y: 0}

	g.SetCellTile(left, 1)
	g.SetCellTile(middle, 2)
	g.SetCellTile(right, 3)

	ff := pathing.NewFlowField(pathing.FlowFieldConfig{})
	if !ff.Build(g, right, l) {
		t.Fatalf("Build failed for a valid target")
	}

	tests := []struct {
		name     string
		coord    pathing.GridCoord
		wantCost int
		wantDir  pathing.Direction
		hasDir   bool
	}{
		{name: "left", coord: left, wantCost: 6, wantDir: pathing.DirRight, hasDir: true},
		{name: "middle", coord: middle, wantCost: 1, wantDir: pathing.DirRight, hasDir: true},
		{name: "target", coord: right, wantCost: 0, hasDir: false},
	}
	for _, test := range tests {
		haveCost, ok := ff.Cost(test.coord)
		if !ok {
			t.Fatalf("%s: Cost(%v) reports unreachable", test.name, test.coord)
		}
		if haveCost != test.wantCost {
			t.Fatalf("%s: Cost(%v): have %d, want %d", test.name, test.coord, haveCost, test.wantCost)
		}

		haveDir, haveHasDir := ff.Next(test.coord)
		if haveHasDir != test.hasDir {
			t.Fatalf("%s: Next(%v) hasDir: have %v, want %v", test.name, test.coord, haveHasDir, test.hasDir)
		}
		if haveHasDir && haveDir != test.wantDir {
			t.Fatalf("%s: Next(%v): have %s, want %s", test.name, test.coord, haveDir, test.wantDir)
		}
	}

	// The field must agree with the original AStar cost convention.
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	result := astar.BuildPath(g, left, right, l)
	if result.Partial {
		t.Fatalf("AStar unexpectedly returned a partial path")
	}
	ffCost, _ := ff.Cost(left)
	if result.Cost != ffCost {
		t.Fatalf("flow field cost %d does not match the AStar cost %d", ffCost, result.Cost)
	}
}

func TestFlowFieldMatchesAStar(t *testing.T) {
	for i := range astarTests {
		test := astarTests[i]
		if test.partial {
			// Partial results are an AStar-specific fallback;
			// the flow field reports the destination as unreachable.
			continue
		}

		m := test.path
		parseResult := testParseGrid(t, m)

		l := test.layer
		if l == ([2]uint64{}) {
			l = pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
		}

		g := parseResult.grid
		astar := pathing.NewAStar(pathing.AStarConfig{
			NumCols: uint(parseResult.numCols),
			NumRows: uint(parseResult.numRows),
		})
		result := astar.BuildPath(g, parseResult.start, parseResult.dest, l)
		if result.Partial {
			t.Fatalf("%s: AStar unexpectedly returned a partial path", test.name)
		}

		ff := pathing.NewFlowField(pathing.FlowFieldConfig{
			NumCols: uint(parseResult.numCols),
			NumRows: uint(parseResult.numRows),
		})
		if !ff.Build(g, parseResult.dest, l) {
			t.Fatalf("%s: Build failed for a reachable target", test.name)
		}

		haveCost, ok := ff.Cost(parseResult.start)
		if !ok {
			t.Fatalf("%s: Cost(start) reports unreachable", test.name)
		}
		if haveCost != result.Cost {
			t.Fatalf("%s: cost mismatch: have %d, want %d", test.name, haveCost, result.Cost)
		}

		// Follow the field from the start and compare with the AStar path.
		pos := parseResult.start
		steps := 0
		for pos != parseResult.dest {
			dir, ok := ff.Next(pos)
			if !ok {
				t.Fatalf("%s: Next(%v) reports no direction at step %d", test.name, pos, steps)
			}
			prevCost, _ := ff.Cost(pos)
			pos = pos.Move(dir)
			nextCost, ok := ff.Cost(pos)
			if !ok {
				t.Fatalf("%s: moved to an unreachable cell at step %d", test.name, steps)
			}
			if nextCost >= prevCost {
				t.Fatalf("%s: cost did not decrease on step %d (%v: %d -> %d)",
					test.name, steps, pos, prevCost, nextCost)
			}
			steps++
			if steps > parseResult.numCols*parseResult.numRows {
				t.Fatalf("%s: the field does not lead to the target", test.name)
			}
		}
	}
}

func TestFlowFieldBlocked(t *testing.T) {
	// A 5x5 grid with a wall in the middle.
	// The target is in the left part; the right part is unreachable.
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  5 * 32,
		WorldHeight: 5 * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1, 0})

	for y := 0; y < 5; y++ {
		g.SetCellTile(pathing.GridCoord{X: 2, Y: y}, 1)
	}

	target := pathing.GridCoord{X: 0, Y: 2}
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: 5, NumRows: 5})
	if !ff.Build(g, target, l) {
		t.Fatalf("Build failed for a valid target")
	}

	if _, ok := ff.Cost(target); !ok {
		t.Fatalf("target is reported unreachable")
	}
	if _, ok := ff.Next(target); ok {
		t.Fatalf("target has a next direction")
	}

	// A blocked cell.
	if _, ok := ff.Cost(pathing.GridCoord{X: 2, Y: 2}); ok {
		t.Fatalf("blocked wall cell is reported reachable")
	}
	if _, ok := ff.Next(pathing.GridCoord{X: 2, Y: 2}); ok {
		t.Fatalf("blocked wall cell has a next direction")
	}

	// A passable cell behind the wall (unreachable).
	if _, ok := ff.Cost(pathing.GridCoord{X: 4, Y: 2}); ok {
		t.Fatalf("cell behind the wall is reported reachable")
	}
	if _, ok := ff.Next(pathing.GridCoord{X: 4, Y: 2}); ok {
		t.Fatalf("cell behind the wall has a next direction")
	}

	// An out-of-bounds cell.
	if _, ok := ff.Cost(pathing.GridCoord{X: -1, Y: 0}); ok {
		t.Fatalf("out-of-bounds cell is reported reachable")
	}
	if _, ok := ff.Cost(pathing.GridCoord{X: 5, Y: 0}); ok {
		t.Fatalf("out-of-bounds cell is reported reachable")
	}
}

func TestFlowFieldInvalidTarget(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  4 * 32,
		WorldHeight: 4 * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1, 0})

	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: 4, NumRows: 4})
	targets := []pathing.GridCoord{
		{X: -1, Y: 0},
		{X: 0, Y: -1},
		{X: 4, Y: 0},
		{X: 0, Y: 4},
		{X: 100, Y: 100},
	}
	for _, target := range targets {
		if ff.Build(g, target, l) {
			t.Fatalf("Build(%v) reported success for an out-of-bounds target", target)
		}
		if _, ok := ff.Cost(pathing.GridCoord{X: 0, Y: 0}); ok {
			t.Fatalf("field still reports cells as reachable after an invalid target")
		}
		if _, ok := ff.Next(pathing.GridCoord{X: 0, Y: 0}); ok {
			t.Fatalf("field still reports directions after an invalid target")
		}
	}

	// A blocked target is invalid too.
	g.SetCellTile(pathing.GridCoord{X: 1, Y: 1}, 1)
	if ff.Build(g, pathing.GridCoord{X: 1, Y: 1}, l) {
		t.Fatalf("Build reported success for a blocked target")
	}
	if _, ok := ff.Cost(pathing.GridCoord{X: 0, Y: 0}); ok {
		t.Fatalf("field still reports cells as reachable after a blocked target")
	}
}

func TestFlowFieldNotBuilt(t *testing.T) {
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: 4, NumRows: 4})
	if _, ok := ff.Cost(pathing.GridCoord{X: 0, Y: 0}); ok {
		t.Fatalf("a field that was never built reports a reachable cell")
	}
	if _, ok := ff.Next(pathing.GridCoord{X: 0, Y: 0}); ok {
		t.Fatalf("a field that was never built reports a direction")
	}
}

func TestFlowFieldRebuildAfterTerrainChange(t *testing.T) {
	// A 3x1 corridor. Initially the left cell costs 1 and the middle 5.
	// After the terrain change the middle cell becomes 1.
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * 32,
		WorldHeight: 32,
	})
	l := pathing.MakeGridLayer([8]uint8{0, 1, 5, 1})

	left := pathing.GridCoord{X: 0, Y: 0}
	middle := pathing.GridCoord{X: 1, Y: 0}
	right := pathing.GridCoord{X: 2, Y: 0}

	g.SetCellTile(left, 1)
	g.SetCellTile(middle, 2)
	g.SetCellTile(right, 3)

	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: 3, NumRows: 1})
	if !ff.Build(g, right, l) {
		t.Fatalf("Build failed")
	}
	if cost, ok := ff.Cost(left); !ok || cost != 6 {
		t.Fatalf("before terrain change: have (%d, %v), want (6, true)", cost, ok)
	}

	// Change the terrain: the middle cell now costs 1 (tag 1).
	g.SetCellTile(middle, 1)
	if !ff.Build(g, right, l) {
		t.Fatalf("Build failed after the terrain change")
	}
	if cost, ok := ff.Cost(left); !ok || cost != 2 {
		t.Fatalf("after terrain change: have (%d, %v), want (2, true)", cost, ok)
	}
	if dir, ok := ff.Next(left); !ok || dir != pathing.DirRight {
		t.Fatalf("after terrain change: have (%s, %v), want (DirRight, true)", dir, ok)
	}

	// Turn the middle cell back into a wall; the left cell must become unreachable.
	g.SetCellTile(middle, 2)
	g.SetCellIsBlocked(middle, true)
	if !ff.Build(g, right, l) {
		t.Fatalf("Build failed after the second terrain change")
	}
	if _, ok := ff.Cost(left); ok {
		t.Fatalf("left cell is still reachable after the middle became blocked")
	}
	if _, ok := ff.Next(left); ok {
		t.Fatalf("left cell still has a direction after the middle became blocked")
	}
}

func TestFlowFieldTieBreak(t *testing.T) {
	// An empty 3x3 grid with the target at its center.
	// Each neighbor of the target can reach it with the same cost (1),
	// so the direction stored for the center's neighbors is decided
	// purely by the tie-break rule: the smallest Direction value wins
	// (DirRight (0) < DirDown (1) < DirLeft (2) < DirUp (3)).
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * 32,
		WorldHeight: 3 * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1})

	target := pathing.GridCoord{X: 1, Y: 1}
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{NumCols: 3, NumRows: 3})
	if !ff.Build(g, target, l) {
		t.Fatalf("Build failed")
	}

	// Every cell in this empty 3x3 grid reaches the target with
	// a cost equal to its Manhattan distance to the target.
	for y := 0; y < 3; y++ {
		for x := 0; x < 3; x++ {
			c := pathing.GridCoord{X: x, Y: y}
			cost, ok := ff.Cost(c)
			if !ok {
				t.Fatalf("Cost(%v) reports unreachable", c)
			}
			if cost != c.Dist(target) {
				t.Fatalf("Cost(%v): have %d, want %d", c, cost, c.Dist(target))
			}
		}
	}

	// Four neighbors of the target, all with an equal cost (1).
	// Two routes may be equal from a diagonal cell as well; we check
	// them explicitly below.
	neighborCases := []struct {
		coord pathing.GridCoord
		want  pathing.Direction
	}{
		{coord: pathing.GridCoord{X: 0, Y: 1}, want: pathing.DirRight},
		{coord: pathing.GridCoord{X: 2, Y: 1}, want: pathing.DirLeft},
		{coord: pathing.GridCoord{X: 1, Y: 0}, want: pathing.DirDown},
		{coord: pathing.GridCoord{X: 1, Y: 2}, want: pathing.DirUp},
	}
	for _, test := range neighborCases {
		dir, ok := ff.Next(test.coord)
		if !ok {
			t.Fatalf("Next(%v) reports no direction", test.coord)
		}
		if dir != test.want {
			t.Fatalf("Next(%v): have %s, want %s", test.coord, dir, test.want)
		}
	}

	// The top-left cell {0,0} can go right or down with equal cost.
	// DirRight has the smaller value, so it must win.
	if dir, _ := ff.Next(pathing.GridCoord{X: 0, Y: 0}); dir != pathing.DirRight {
		t.Fatalf("Next({0,0}): have %s, want %s", dir, pathing.DirRight)
	}
	// The bottom-right cell {2,2} can go left or up with equal cost.
	// DirLeft (2) is smaller than DirUp (3).
	if dir, _ := ff.Next(pathing.GridCoord{X: 2, Y: 2}); dir != pathing.DirLeft {
		t.Fatalf("Next({2,2}): have %s, want %s", dir, pathing.DirLeft)
	}

	// Rebuild several times; the tie resolution must be identical.
	for i := 0; i < 3; i++ {
		if !ff.Build(g, target, l) {
			t.Fatalf("rebuild failed")
		}
		for _, test := range neighborCases {
			if dir, _ := ff.Next(test.coord); dir != test.want {
				t.Fatalf("rebuild %d: Next(%v): have %s, want %s",
					i, test.coord, dir, test.want)
			}
		}
	}
}

func TestFlowFieldMemoryBounded(t *testing.T) {
	// Building for a smaller grid after a bigger one must not keep
	// the old (larger) working space logically reachable, and the
	// field sizes must track the current grid.
	big := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  64 * 32,
		WorldHeight: 64 * 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1})
	ff := pathing.NewFlowField(pathing.FlowFieldConfig{})
	if !ff.Build(big, pathing.GridCoord{X: 10, Y: 10}, l) {
		t.Fatalf("Build failed for a big grid")
	}
	if cost, ok := ff.Cost(pathing.GridCoord{X: 63, Y: 63}); !ok || cost != 53+53 {
		t.Fatalf("big grid: have (%d, %v), want (106, true)", cost, ok)
	}

	small := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  2 * 32,
		WorldHeight: 2 * 32,
	})
	if !ff.Build(small, pathing.GridCoord{X: 0, Y: 0}, l) {
		t.Fatalf("Build failed for a small grid")
	}
	if cost, ok := ff.Cost(pathing.GridCoord{X: 1, Y: 1}); !ok || cost != 2 {
		t.Fatalf("small grid: have (%d, %v), want (2, true)", cost, ok)
	}
	// Coordinates of the old big grid must now be out of bounds.
	if _, ok := ff.Cost(pathing.GridCoord{X: 63, Y: 63}); ok {
		t.Fatalf("old big-grid coord is still reported reachable")
	}
}
