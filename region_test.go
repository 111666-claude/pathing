package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

// regionWant describes an expected cell ownership.
type regionWant struct {
	coord  pathing.GridCoord
	source int
	cost   uint32
}

func assertRegion(t *testing.T, m pathing.RegionMap, wants []regionWant) {
	t.Helper()
	for _, w := range wants {
		have := m.Get(w.coord)
		if have.Source != w.source || have.Cost != w.cost {
			t.Fatalf("Get(%v): have {source:%d cost:%d}, want {source:%d cost:%d}",
				w.coord, have.Source, have.Cost, w.source, w.cost)
		}
	}
}

// assertUnreachable makes sure every cell of the map but the given ones
// is reported as unreachable (source -1, cost 0).
func assertUnreachable(t *testing.T, m pathing.RegionMap, reachable map[pathing.GridCoord]bool) {
	t.Helper()
	for y := 0; y < m.NumRows(); y++ {
		for x := 0; x < m.NumCols(); x++ {
			c := pathing.GridCoord{X: x, Y: y}
			have := m.Get(c)
			if reachable[c] {
				if have.Source == -1 {
					t.Fatalf("Get(%v): expected a reachable cell, got source -1", c)
				}
				continue
			}
			if have.Source != -1 || have.Cost != 0 {
				t.Fatalf("Get(%v): expected unreachable {source:-1 cost:0}, got {source:%d cost:%d}",
					c, have.Source, have.Cost)
			}
		}
	}
}

// TestRegionOwnershipFiveCells covers the required one-row, five-cell map:
// sources at both ends, an expensive cell in the middle.
// It verifies the ownership boundaries, the accumulated costs and the
// equal-distance center cell tie-breaking.
func TestRegionOwnershipFiveCells(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  5 * cellSize,
		WorldHeight: cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})

	const (
		tilePlain = iota
		tileHill
	)
	// The middle cell is an expensive tile.
	g.SetCellTile(pathing.GridCoord{X: 2, Y: 0}, tileHill)

	// Plain cost 1, hill cost 5, everything else blocked.
	layer := pathing.MakeGridLayer([8]uint8{
		tilePlain: 1,
		tileHill:  5,
	})

	sources := []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: 4, Y: 0},
	}
	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{
		NumCols: 5,
		NumRows: 1,
	})
	m := r.BuildRegions(g, sources, layer)

	if m.NumCols() != 5 || m.NumRows() != 1 {
		t.Fatalf("map size: have %dx%d, want 5x1", m.NumCols(), m.NumRows())
	}

	// Costs use the AStar convention: entering a cell pays that cell cost,
	// the source cell itself costs 0.
	assertRegion(t, m, []regionWant{
		// Source cells own themselves with a zero cost.
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 0, cost: 0},
		{coord: pathing.GridCoord{X: 4, Y: 0}, source: 1, cost: 0},

		// From source 0: cell 1 costs 1; cell 2 costs 1+5=6.
		{coord: pathing.GridCoord{X: 1, Y: 0}, source: 0, cost: 1},
		// From source 1: cell 3 costs 1; cell 2 costs 1+5=6.
		{coord: pathing.GridCoord{X: 3, Y: 0}, source: 1, cost: 1},

		// The center is equally expensive from both sides (6 vs 6):
		// the smallest source index wins.
		{coord: pathing.GridCoord{X: 2, Y: 0}, source: 0, cost: 6},
	})

	// Reversing the source order must flip the tie-break winner.
	reversed := r.BuildRegions(g, []pathing.GridCoord{
		{X: 4, Y: 0},
		{X: 0, Y: 0},
	}, layer)
	assertRegion(t, reversed, []regionWant{
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 1, cost: 0},
		{coord: pathing.GridCoord{X: 1, Y: 0}, source: 1, cost: 1},
		{coord: pathing.GridCoord{X: 2, Y: 0}, source: 0, cost: 6},
		{coord: pathing.GridCoord{X: 3, Y: 0}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 4, Y: 0}, source: 0, cost: 0},
	})
}

// TestRegionOwnershipCostOverDistance proves that the ownership follows
// the real traversal cost rather than a straight-line distance:
// a geographically closer but expensive cell can belong to a farther source.
func TestRegionOwnershipCostOverDistance(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  5 * cellSize,
		WorldHeight: cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})

	const (
		tilePlain = iota
		tileHill
	)
	// Cell 1 (next to source 0) is a hill; the rest is plain.
	g.SetCellTile(pathing.GridCoord{X: 1, Y: 0}, tileHill)

	layer := pathing.MakeGridLayer([8]uint8{
		tilePlain: 1,
		tileHill:  5,
	})

	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{})
	m := r.BuildRegions(g, []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: 4, Y: 0},
	}, layer)

	// Cell 2 is at a straight-line distance 2 from source 0 and 2 from source 1,
	// but via source 0 it costs 5+1=6 while via source 1 it costs 1+1=2.
	assertRegion(t, m, []regionWant{
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 0, cost: 0},
		{coord: pathing.GridCoord{X: 1, Y: 0}, source: 0, cost: 5},
		{coord: pathing.GridCoord{X: 2, Y: 0}, source: 1, cost: 2},
		{coord: pathing.GridCoord{X: 3, Y: 0}, source: 1, cost: 1},
		{coord: pathing.GridCoord{X: 4, Y: 0}, source: 1, cost: 0},
	})
}

// TestRegionBlockedAndEdge covers obstacles, map edges and out-of-bounds queries:
// blocked cells split the map into two isolated regions.
func TestRegionBlockedAndEdge(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  5 * cellSize,
		WorldHeight: cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})

	const tilePlain = 0

	// A wall in the middle, set via the blocked bit.
	wall := pathing.GridCoord{X: 2, Y: 0}
	g.SetCellIsBlocked(wall, true)
	blockedLayer := pathing.MakeGridLayerWithBlocked(
		[8]uint8{tilePlain: 1},
		[8]uint8{}, // blocked tiles stay impassable
	)

	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{NumCols: 5, NumRows: 1})
	m := r.BuildRegions(g, []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: 4, Y: 0},
	}, blockedLayer)

	assertRegion(t, m, []regionWant{
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 0, cost: 0},
		{coord: pathing.GridCoord{X: 1, Y: 0}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 3, Y: 0}, source: 1, cost: 1},
		{coord: pathing.GridCoord{X: 4, Y: 0}, source: 1, cost: 0},
	})

	// The wall itself is unreachable.
	wallCell := m.Get(wall)
	if wallCell.Source != -1 || wallCell.Cost != 0 {
		t.Fatalf("wall: have {source:%d cost:%d}, want unreachable", wallCell.Source, wallCell.Cost)
	}

	// Out-of-bounds queries are reported as unreachable instead of panicking.
	for _, c := range []pathing.GridCoord{
		{X: -1, Y: 0},
		{X: 5, Y: 0},
		{X: 0, Y: -1},
		{X: 0, Y: 1},
	} {
		have := m.Get(c)
		if have.Source != -1 || have.Cost != 0 {
			t.Fatalf("out-of-bounds %v: have {source:%d cost:%d}, want unreachable", c, have.Source, have.Cost)
		}
	}
}

// TestRegionDuplicateAndImpassableSources covers duplicated sources,
// sources standing on blocked cells and out-of-bounds source coordinates.
func TestRegionDuplicateAndImpassableSources(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  4 * cellSize,
		WorldHeight: cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})

	const tilePlain = 0
	layer := pathing.MakeGridLayer([8]uint8{tilePlain: 1})

	// Block cell 2.
	blocked := pathing.GridCoord{X: 2, Y: 0}
	g.SetCellIsBlocked(blocked, true)

	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{NumCols: 4, NumRows: 1})
	m := r.BuildRegions(g, []pathing.GridCoord{
		{X: 0, Y: 0}, // valid, owner 0
		{X: 0, Y: 0}, // duplicate of owner 0: must be ignored
		{X: 2, Y: 0}, // impassable: must be skipped
		{X: 9, Y: 0}, // out of bounds: must be skipped
		{X: -1, Y: 0},
	}, layer)

	// The duplicate never becomes an owner; the impassable and OOB sources
	// do not claim anything. Cell 1 is reachable from source 0 only.
	assertRegion(t, m, []regionWant{
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 0, cost: 0},
		{coord: pathing.GridCoord{X: 1, Y: 0}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 3, Y: 0}, source: -1, cost: 0},
	})
	if got := m.Get(blocked); got.Source != -1 {
		t.Fatalf("blocked source cell: have source %d, want -1", got.Source)
	}
}

// TestRegionEmptySources verifies that an empty input yields a fully
// unreachable map instead of an error or a panic.
func TestRegionEmptySources(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * cellSize,
		WorldHeight: 2 * cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})
	layer := pathing.MakeGridLayer([8]uint8{1})

	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{})
	m := r.BuildRegions(g, nil, layer)

	if m.NumCols() != 3 || m.NumRows() != 2 {
		t.Fatalf("map size: have %dx%d, want 3x2", m.NumCols(), m.NumRows())
	}
	assertUnreachable(t, m, nil)

	// A nil map on a zero-sized grid must be handled too.
	emptyGrid := pathing.NewGrid(pathing.GridConfig{})
	emptyMap := r.BuildRegions(emptyGrid, nil, layer)
	if emptyMap.NumCols() != 0 || emptyMap.NumRows() != 0 {
		t.Fatalf("empty grid map size: have %dx%d, want 0x0", emptyMap.NumCols(), emptyMap.NumRows())
	}
}

// TestRegionFourNeighborsAndTies checks the 4-neighbor propagation on a
// two-dimensional grid, including a 4-way equidistant center tie.
func TestRegionFourNeighborsAndTies(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * cellSize,
		WorldHeight: 3 * cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})
	layer := pathing.MakeGridLayer([8]uint8{1})

	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{NumCols: 3, NumRows: 3})

	// Single source in the center reaches every cell through 4 neighbors.
	one := r.BuildRegions(g, []pathing.GridCoord{{X: 1, Y: 1}}, layer)
	assertRegion(t, one, []regionWant{
		{coord: pathing.GridCoord{X: 1, Y: 1}, source: 0, cost: 0},
		{coord: pathing.GridCoord{X: 0, Y: 1}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 2, Y: 1}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 1, Y: 0}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 1, Y: 2}, source: 0, cost: 1},
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 0, cost: 2},
		{coord: pathing.GridCoord{X: 2, Y: 2}, source: 0, cost: 2},
	})

	// Four corner sources: the center is at an equal cost (2) from all of
	// them, so the smallest source index (0) must win deterministically.
	four := r.BuildRegions(g, []pathing.GridCoord{
		{X: 0, Y: 0}, // 0
		{X: 2, Y: 0}, // 1
		{X: 0, Y: 2}, // 2
		{X: 2, Y: 2}, // 3
	}, layer)

	center := four.Get(pathing.GridCoord{X: 1, Y: 1})
	if center.Source != 0 || center.Cost != 2 {
		t.Fatalf("4-way tie center: have {source:%d cost:%d}, want {source:0 cost:2}",
			center.Source, center.Cost)
	}

	// Every corner owns itself for free.
	for i, c := range []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: 2, Y: 0},
		{X: 0, Y: 2},
		{X: 2, Y: 2},
	} {
		have := four.Get(c)
		if have.Source != i || have.Cost != 0 {
			t.Fatalf("corner %v: have {source:%d cost:%d}, want {source:%d cost:0}", c, have.Source, have.Cost, i)
		}
	}

	// Re-ordering the corner sources re-assigns the tie accordingly.
	reordered := r.BuildRegions(g, []pathing.GridCoord{
		{X: 2, Y: 2}, // 0
		{X: 0, Y: 0}, // 1
		{X: 2, Y: 0}, // 2
		{X: 0, Y: 2}, // 3
	}, layer)
	center = reordered.Get(pathing.GridCoord{X: 1, Y: 1})
	if center.Source != 0 || center.Cost != 2 {
		t.Fatalf("reordered 4-way tie: have {source:%d cost:%d}, want {source:0 cost:2}",
			center.Source, center.Cost)
	}
}

// TestRegionDoesNotMutateGrid ensures the query is read-only with respect
// to the Grid and that pathfinding entry points keep working afterwards.
func TestRegionDoesNotMutateGrid(t *testing.T) {
	const cellSize = 32
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  3 * cellSize,
		WorldHeight: cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})
	layer := pathing.MakeGridLayer([8]uint8{1})

	// Snapshot every cell tag and blocked bit.
	before := make([]struct {
		tile    uint8
		blocked bool
	}, 3)
	for x := 0; x < 3; x++ {
		c := pathing.GridCoord{X: x, Y: 0}
		tile, blocked := g.GetCellTile2(c)
		before[x] = struct {
			tile    uint8
			blocked bool
		}{tile, blocked}
	}

	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{NumCols: 3, NumRows: 1})
	_ = r.BuildRegions(g, []pathing.GridCoord{{X: 0, Y: 0}, {X: 2, Y: 0}}, layer)

	for x := 0; x < 3; x++ {
		c := pathing.GridCoord{X: x, Y: 0}
		tile, blocked := g.GetCellTile2(c)
		if tile != before[x].tile || blocked != before[x].blocked {
			t.Fatalf("cell %v mutated: had {%d %v}, now {%d %v}", c, before[x].tile, before[x].blocked, tile, blocked)
		}
	}

	// The original pathfinding entry point still works and agrees on costs.
	astar := pathing.NewAStar(pathing.AStarConfig{NumCols: 3, NumRows: 1})
	res := astar.BuildPath(g, pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 2, Y: 0}, layer)
	if res.Partial || res.Cost != 2 {
		t.Fatalf("AStar after BuildRegions: have {partial:%v cost:%d}, want {false 2}", res.Partial, res.Cost)
	}
}

// TestRegionResolverReuse verifies that reusing a resolver does not leak
// ownership data between calls and grows its storage lazily.
func TestRegionResolverReuse(t *testing.T) {
	const cellSize = 32
	layer := pathing.MakeGridLayer([8]uint8{1})

	// Start with no size hints: storage grows on the first call.
	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{})

	small := pathing.NewGrid(pathing.GridConfig{
		WorldWidth: 2 * cellSize, WorldHeight: cellSize,
		CellWidth: cellSize, CellHeight: cellSize,
	})
	m1 := r.BuildRegions(small, []pathing.GridCoord{{X: 0, Y: 0}}, layer)
	if m1.Get(pathing.GridCoord{X: 1, Y: 0}).Source != 0 {
		t.Fatal("first call did not assign the expected owner")
	}

	// A bigger grid triggers the lazy storage growth and a fresh generation.
	big := pathing.NewGrid(pathing.GridConfig{
		WorldWidth: 4 * cellSize, WorldHeight: 2 * cellSize,
		CellWidth: cellSize, CellHeight: cellSize,
	})
	m2 := r.BuildRegions(big, []pathing.GridCoord{{X: 3, Y: 1}}, layer)

	// Cells not reachable from the single corner source's region still get a
	// deterministic answer, and no stale owner from the previous call leaks.
	assertRegion(t, m2, []regionWant{
		{coord: pathing.GridCoord{X: 3, Y: 1}, source: 0, cost: 0},
		{coord: pathing.GridCoord{X: 0, Y: 0}, source: 0, cost: 4},
	})

	// The previous RegionMap view is backed by reused storage; new queries
	// must go through the freshly returned map. Sanity-check the new map only.
	if got := m2.NumCols(); got != 4 {
		t.Fatalf("grown map cols: have %d, want 4", got)
	}
}

func BenchmarkRegionResolver(b *testing.B) {
	const cellSize = 32
	const n = 30
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  n * cellSize,
		WorldHeight: n * cellSize,
		CellWidth:   cellSize,
		CellHeight:  cellSize,
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	// A few obstacles and costly tiles to make the propagation non-trivial.
	for i := 0; i < n; i += 4 {
		g.SetCellTile(pathing.GridCoord{X: i, Y: n / 2}, 1)
		g.SetCellTile(pathing.GridCoord{X: n / 2, Y: i}, 2)
	}
	sources := []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: n - 1, Y: 0},
		{X: 0, Y: n - 1},
		{X: n - 1, Y: n - 1},
	}
	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{NumCols: n, NumRows: n})
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		_ = r.BuildRegions(g, sources, layer)
	}
}
