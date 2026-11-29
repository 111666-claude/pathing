package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

func indexTestLayer() pathing.GridLayer {
	return pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
}

func buildIndexTestGrid(m []string) (*pathing.Grid, pathing.GridCoord, pathing.GridCoord) {
	numCols := len(m[0])
	numRows := len(m)
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})
	var start, dest pathing.GridCoord
	for y, row := range m {
		for x, marker := range row {
			cell := pathing.GridCoord{X: x, Y: y}
			switch marker {
			case 'x':
				g.SetCellTile(cell, 1)
			case 'o':
				g.SetCellTile(cell, 2)
			case 'w':
				g.SetCellTile(cell, 3)
			case 'A':
				start = cell
			case 'B':
				dest = cell
			}
		}
	}
	return g, start, dest
}

// walkIndexPath follows the steps and returns the final coord along
// with the total traversal cost (using the GridLayer rules).
// It fails the test if the path tries to enter an impassable cell.
func walkIndexPath(tb testing.TB, g *pathing.Grid, l pathing.GridLayer, from pathing.GridCoord, steps []pathing.Direction) (pathing.GridCoord, int) {
	tb.Helper()
	pos := from
	cost := 0
	for _, d := range steps {
		pos = pos.Move(d)
		cellCost := g.GetCellCost(pos, l)
		if cellCost == 0 {
			tb.Fatalf("path enters an impassable cell %v", pos)
		}
		cost += int(cellCost)
	}
	return pos, cost
}

func TestGridIndexTwoRoomsOneDoor(t *testing.T) {
	// Two rooms connected by a single 1-cell wide door at {5, 4}.
	// Any path from A to B has to go through that door.
	m := []string{
		".....x.......",
		".A...x...B...",
		".....x.......",
		".....x.......",
		".............",
		".....x.......",
		".....x.......",
		".....x.......",
		".....x.......",
	}
	g, from, to := buildIndexTestGrid(m)
	l := indexTestLayer()
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 4,
		Layer:     l,
	})

	result := idx.BuildPath(from, to)
	if result.Partial {
		t.Fatalf("expected a complete path, got a partial one (finish=%v)", result.Finish)
	}
	// The shortest route: 3 down, 8 right, 3 up (or any of its permutations).
	if result.Cost != 14 {
		t.Fatalf("unexpected path cost: have %d, want 14", result.Cost)
	}

	door := pathing.GridCoord{X: 5, Y: 4}
	doorVisited := false
	pos := from
	cost := 0
	for _, d := range result.Steps {
		pos = pos.Move(d)
		if pos == door {
			doorVisited = true
		}
		cost += int(g.GetCellCost(pos, l))
	}
	if pos != to {
		t.Fatalf("path does not reach the destination: ended at %v, want %v", pos, to)
	}
	if cost != result.Cost {
		t.Fatalf("walked cost mismatch: have %d, want %d", cost, result.Cost)
	}
	if !doorVisited {
		t.Fatal("the path does not go through the only door")
	}

	// The total cost should match the AStar-computed one.
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	astarResult := astar.BuildPath(g, from, to, l)
	if astarResult.Partial {
		t.Fatal("AStar returned a partial result")
	}
	if astarResult.Cost != result.Cost {
		t.Fatalf("cost mismatch with AStar: index=%d astar=%d", result.Cost, astarResult.Cost)
	}
}

func TestGridIndexSingleChunk(t *testing.T) {
	// The whole map fits a single chunk; there are no entrances at all.
	m := []string{
		"......",
		".A.x..",
		"..xx..",
		"....B.",
		"......",
	}
	g, from, to := buildIndexTestGrid(m)
	l := indexTestLayer()
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 8,
		Layer:     l,
	})

	result := idx.BuildPath(from, to)
	if result.Partial {
		t.Fatal("expected a complete path, got a partial one")
	}
	pos, cost := walkIndexPath(t, g, l, from, result.Steps)
	if pos != to {
		t.Fatalf("path does not reach the destination: ended at %v, want %v", pos, to)
	}
	if cost != result.Cost {
		t.Fatalf("walked cost mismatch: have %d, want %d", cost, result.Cost)
	}

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	astarResult := astar.BuildPath(g, from, to, l)
	if astarResult.Partial || astarResult.Cost != result.Cost {
		t.Fatalf("cost mismatch with AStar: index=%d astar=%d (partial=%v)",
			result.Cost, astarResult.Cost, astarResult.Partial)
	}

	// A from==to query should give an empty complete path.
	same := idx.BuildPath(from, from)
	if same.Partial || same.Cost != 0 || len(same.Steps) != 0 || same.Finish != from {
		t.Fatalf("unexpected from==to result: %+v", same)
	}
}

func TestGridIndexEdgeChunks(t *testing.T) {
	// An 11x7 grid with a chunk size of 4: the last chunk column is
	// 3 cells wide and the last chunk row is 3 cells high.
	m := []string{
		"...........",
		".A...x.....",
		".....x...B.",
		".....x.....",
		".... .......",
		".....x.....",
		"...........",
	}
	g, from, to := buildIndexTestGrid(m)
	l := indexTestLayer()
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 4,
		Layer:     l,
	})

	result := idx.BuildPath(from, to)
	if result.Partial {
		t.Fatal("expected a complete path, got a partial one")
	}
	pos, cost := walkIndexPath(t, g, l, from, result.Steps)
	if pos != to {
		t.Fatalf("path does not reach the destination: ended at %v, want %v", pos, to)
	}
	if cost != result.Cost {
		t.Fatalf("walked cost mismatch: have %d, want %d", cost, result.Cost)
	}

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	astarResult := astar.BuildPath(g, from, to, l)
	if astarResult.Partial || astarResult.Cost != result.Cost {
		t.Fatalf("cost mismatch with AStar: index=%d astar=%d (partial=%v)",
			result.Cost, astarResult.Cost, astarResult.Partial)
	}
}

func TestGridIndexNoPath(t *testing.T) {
	// Two rooms with no door at all.
	m := []string{
		".....x.......",
		".A...x...B...",
		".....x.......",
		".....x.......",
		".....x.......",
		".....x.......",
	}
	g, from, to := buildIndexTestGrid(m)
	l := indexTestLayer()
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 4,
		Layer:     l,
	})

	result := idx.BuildPath(from, to)
	if !result.Partial {
		t.Fatal("expected a partial result")
	}
	pos, _ := walkIndexPath(t, g, l, from, result.Steps)
	if pos == to {
		t.Fatal("a partial path should not reach the destination")
	}
}

func TestGridIndexRebuild(t *testing.T) {
	// The door is initially closed; the index should react
	// to the grid changes after a Rebuild().
	m := []string{
		".....x.......",
		".A...x...B...",
		".....x.......",
		".....x.......",
		".....x.......",
		".....x.......",
		".....x.......",
	}
	g, from, to := buildIndexTestGrid(m)
	l := indexTestLayer()
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 4,
		Layer:     l,
	})
	door := pathing.GridCoord{X: 5, Y: 4}

	if result := idx.BuildPath(from, to); !result.Partial {
		t.Fatal("expected a partial result with a closed door")
	}

	// Open the door: a complete path should appear.
	g.SetCellTile(door, 0)
	idx.Rebuild()
	result := idx.BuildPath(from, to)
	if result.Partial {
		t.Fatal("expected a complete path after opening the door")
	}
	if result.Cost != 14 {
		t.Fatalf("unexpected path cost: have %d, want 14", result.Cost)
	}

	// Make the door tile expensive: the cost should go up accordingly.
	g.SetCellTile(door, 3)
	idx.Rebuild()
	result = idx.BuildPath(from, to)
	if result.Partial {
		t.Fatal("expected a complete path with an expensive door")
	}
	if result.Cost != 16 {
		t.Fatalf("unexpected path cost: have %d, want 16", result.Cost)
	}

	// Close the door again.
	g.SetCellTile(door, 1)
	idx.Rebuild()
	if result := idx.BuildPath(from, to); !result.Partial {
		t.Fatal("expected a partial result with a closed door")
	}
}

func TestGridIndexLongPath(t *testing.T) {
	// A path that is way longer than the AStar's max path length (56).
	numCols, numRows := 130, 70
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})
	l := indexTestLayer()
	idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
		ChunkSize: 8,
		Layer:     l,
	})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: numCols - 1, Y: numRows - 1}
	result := idx.BuildPath(from, to)
	if result.Partial {
		t.Fatal("expected a complete path, got a partial one")
	}
	wantCost := (numCols - 1) + (numRows - 1)
	if result.Cost != wantCost {
		t.Fatalf("unexpected path cost: have %d, want %d", result.Cost, wantCost)
	}
	if len(result.Steps) != wantCost {
		t.Fatalf("unexpected path length: have %d, want %d", len(result.Steps), wantCost)
	}
	pos, cost := walkIndexPath(t, g, l, from, result.Steps)
	if pos != to {
		t.Fatalf("path does not reach the destination: ended at %v, want %v", pos, to)
	}
	if cost != result.Cost {
		t.Fatalf("walked cost mismatch: have %d, want %d", cost, result.Cost)
	}
}

func TestGridIndexVsAStar(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	l := indexTestLayer()
	chunkSizes := []uint{2, 3, 4, 5, 8}

	for i := 0; i < 200; i++ {
		numCols := 4 + rng.Intn(27)
		numRows := 4 + rng.Intn(27)
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * uint(numCols),
			WorldHeight: 32 * uint(numRows),
		})
		for y := 0; y < numRows; y++ {
			for x := 0; x < numCols; x++ {
				cell := pathing.GridCoord{X: x, Y: y}
				switch r := rng.Intn(100); {
				case r < 15:
					g.SetCellTile(cell, 1)
				case r < 25:
					g.SetCellTile(cell, 2)
				case r < 30:
					g.SetCellTile(cell, 3)
				}
			}
		}
		chunkSize := chunkSizes[rng.Intn(len(chunkSizes))]
		idx := pathing.NewGridIndex(g, pathing.GridIndexConfig{
			ChunkSize: chunkSize,
			Layer:     l,
		})
		astar := pathing.NewAStar(pathing.AStarConfig{
			NumCols: uint(numCols),
			NumRows: uint(numRows),
		})

		from := pathing.GridCoord{X: rng.Intn(numCols), Y: rng.Intn(numRows)}
		to := pathing.GridCoord{X: rng.Intn(numCols), Y: rng.Intn(numRows)}

		want := astar.BuildPath(g, from, to, l)
		have := idx.BuildPath(from, to)

		if !have.Partial {
			// Every complete index path should be valid and
			// its walked cost should match the reported one.
			pos, cost := walkIndexPath(t, g, l, from, have.Steps)
			if pos != to {
				t.Fatalf("i=%d: path does not reach %v (ended at %v)", i, to, pos)
			}
			if cost != have.Cost {
				t.Fatalf("i=%d: walked cost %d != reported cost %d", i, cost, have.Cost)
			}
		}

		if want.Partial {
			// AStar gives up on long paths, so a partial AStar result
			// doesn't imply anything about the index result.
			continue
		}
		if have.Partial {
			t.Fatalf("i=%d: AStar found a path (cost=%d), but the index didn't",
				i, want.Cost)
		}
		if have.Cost != want.Cost {
			t.Fatalf("i=%d: cost mismatch: index=%d astar=%d", i, have.Cost, want.Cost)
		}
	}
}
