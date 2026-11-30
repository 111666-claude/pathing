package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

// referenceRegions is an independent, deliberately simple multi-source
// Dijkstra used only as a test oracle. It recomputes the expected ownership
// and minimum cost for every cell with explicit smallest-index tie-breaking.
func referenceRegions(g *pathing.Grid, sources []pathing.GridCoord, l pathing.GridLayer) map[pathing.GridCoord]struct {
	owner int
	cost  uint32
} {
	cols, rows := g.NumCols(), g.NumRows()
	type state struct {
		dist  uint32
		owner int
	}
	result := map[pathing.GridCoord]state{}

	type item struct {
		c     pathing.GridCoord
		dist  uint32
		owner int
	}

	// A plain slice-as-priority-queue keeps the oracle independent
	// from the library's own minheap implementation.
	var pq []item
	for owner, src := range sources {
		if src.X < 0 || src.Y < 0 || src.X >= cols || src.Y >= rows {
			continue
		}
		if g.GetCellCost(src, l) == 0 {
			continue
		}
		if _, ok := result[src]; ok {
			continue
		}
		result[src] = state{dist: 0, owner: owner}
		pq = append(pq, item{c: src, dist: 0, owner: owner})
	}

	for len(pq) != 0 {
		// Extract the minimum (dist, then owner) entry.
		best := 0
		for i := 1; i < len(pq); i++ {
			if pq[i].dist < pq[best].dist ||
				(pq[i].dist == pq[best].dist && pq[i].owner < pq[best].owner) {
				best = i
			}
		}
		cur := pq[best]
		pq = append(pq[:best], pq[best+1:]...)

		stored := result[cur.c]
		if stored.dist != cur.dist || stored.owner != cur.owner {
			continue
		}

		for _, d := range []pathing.Direction{
			pathing.DirRight, pathing.DirDown,
			pathing.DirLeft, pathing.DirUp,
		} {
			next := cur.c.Move(d)
			if next.X < 0 || next.Y < 0 || next.X >= cols || next.Y >= rows {
				continue
			}
			step := g.GetCellCost(next, l)
			if step == 0 {
				continue
			}
			nd := cur.dist + uint32(step)
			old, ok := result[next]
			if !ok || nd < old.dist || (nd == old.dist && cur.owner < old.owner) {
				result[next] = state{dist: nd, owner: cur.owner}
				pq = append(pq, item{c: next, dist: nd, owner: cur.owner})
			}
		}
	}

	out := make(map[pathing.GridCoord]struct {
		owner int
		cost  uint32
	}, len(result))
	for c, st := range result {
		out[c] = struct {
			owner int
			cost  uint32
		}{st.owner, st.dist}
	}
	return out
}

// TestRegionRandomizedCompare fuzzes random grids, layers and source sets and
// compares the resolver output cell-by-cell against the brute-force oracle,
// including unreachable cells and the smallest-index tie-breaking.
func TestRegionRandomizedCompare(t *testing.T) {
	const cellSize = 32
	const tileKinds = 4
	// Costs per tile tag; tag 0 is sometimes blocked, tags vary in weight.
	costTables := [][8]uint8{
		{1, 0, 2, 3, 0, 0, 0, 0},
		{1, 1, 1, 1, 0, 0, 0, 0},
		{2, 0, 5, 1, 0, 0, 0, 0},
		{1, 3, 0, 7, 0, 0, 0, 0},
	}

	rng := rand.New(rand.NewSource(42))
	r := pathing.NewRegionResolver(pathing.RegionResolverConfig{})

	for iter := 0; iter < 200; iter++ {
		cols := 1 + rng.Intn(8)
		rows := 1 + rng.Intn(6)
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  uint(cols) * cellSize,
			WorldHeight: uint(rows) * cellSize,
			CellWidth:   cellSize,
			CellHeight:  cellSize,
		})
		layer := pathing.MakeGridLayer(costTables[rng.Intn(len(costTables))])

		for y := 0; y < rows; y++ {
			for x := 0; x < cols; x++ {
				c := pathing.GridCoord{X: x, Y: y}
				tag := uint8(rng.Intn(tileKinds))
				g.SetCellTile(c, tag)
				if rng.Intn(5) == 0 {
					g.SetCellIsBlocked(c, true)
				}
			}
		}

		// Build a random source set, deliberately allowing duplicates
		// and occasional out-of-bounds coordinates.
		numSources := rng.Intn(6)
		sources := make([]pathing.GridCoord, 0, numSources)
		for s := 0; s < numSources; s++ {
			switch rng.Intn(6) {
			case 0:
				sources = append(sources, pathing.GridCoord{X: -1, Y: rng.Intn(rows)})
			case 1:
				sources = append(sources, pathing.GridCoord{X: cols, Y: rng.Intn(rows)})
			default:
				sources = append(sources, pathing.GridCoord{
					X: rng.Intn(cols),
					Y: rng.Intn(rows),
				})
			}
		}

		have := r.BuildRegions(g, sources, layer)
		want := referenceRegions(g, sources, layer)

		for y := 0; y < rows; y++ {
			for x := 0; x < cols; x++ {
				c := pathing.GridCoord{X: x, Y: y}
				got := have.Get(c)
				expected, reachable := want[c]
				if !reachable {
					if got.Source != -1 || got.Cost != 0 {
						t.Fatalf("iter %d cell %v: have {src:%d cost:%d}, want unreachable",
							iter, c, got.Source, got.Cost)
					}
					continue
				}
				if got.Source != expected.owner || got.Cost != expected.cost {
					t.Fatalf("iter %d cell %v: have {src:%d cost:%d}, want {src:%d cost:%d}",
						iter, c, got.Source, got.Cost, expected.owner, expected.cost)
				}
			}
		}
	}
}
