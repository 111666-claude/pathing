package pathing

import "math"

// RegionCell describes the multi-source region ownership of a single grid cell.
type RegionCell struct {
	// Source is the index (in the sources slice passed to BuildRegions)
	// of the source this cell belongs to.
	// A value of -1 means that the cell is not reachable from any source
	// (blocked, isolated, or queried outside of the grid bounds).
	Source int

	// Cost is the minimum accumulated movement cost of reaching this cell
	// from its owning source.
	// The source cell itself has a cost of 0.
	// It is 0 for the cells with a Source value of -1.
	Cost uint32
}

// RegionMap is a BuildRegions() call result.
//
// It maps every grid cell to its owning source and the minimum
// movement cost of reaching it.
//
// A RegionMap is a lightweight view over the RegionResolver working storage.
// It stays valid until the RegionResolver is used again (its next BuildRegions
// call); copy the values you need if you want to keep them for longer.
type RegionMap struct {
	numCols int
	numRows int
	cells   []regionCell
	gen     uint32
}

// NumCols returns the number of columns of the grid this map was built for.
func (m RegionMap) NumCols() int { return m.numCols }

// NumRows returns the number of rows of the grid this map was built for.
func (m RegionMap) NumRows() int { return m.numRows }

// Get returns the region ownership information for the given cell coordinate.
//
// An out-of-bounds coordinate, just like an unreachable cell,
// is reported with a Source value of -1 and a Cost of 0.
func (m RegionMap) Get(c GridCoord) RegionCell {
	if c.X < 0 || c.Y < 0 || c.X >= m.numCols || c.Y >= m.numRows {
		return RegionCell{Source: -1}
	}
	i := c.Y*m.numCols + c.X
	cell := m.cells[i]
	if cell.gen != m.gen {
		// Never reached by any source.
		return RegionCell{Source: -1}
	}
	return RegionCell{
		Source: int(cell.owner),
		Cost:   cell.dist,
	}
}

// RegionResolver implements a multi-source region ownership query.
// You must use NewRegionResolver() to obtain an instance of this type.
//
// It runs a Dijkstra-like search from several sources at once,
// propagating through the 4 cell neighbors while respecting
// the GridLayer movement costs.
//
// Every reachable cell is assigned to its closest (minimum cost) source.
// Ties are resolved deterministically in favor of the source
// with the smallest index in the BuildRegions sources argument.
//
// Once created, you should re-use it to build region maps.
// Do not throw the instance away after building a region map once.
type RegionResolver struct {
	frontier *minheap[regionCoord]
	cells    []regionCell
	numCols  int
	numRows  int
	gen      uint32
}

type regionCell struct {
	dist  uint32
	gen   uint32
	owner int32
}

type regionCoord struct {
	index int
	owner int32
	dist  uint32
}

// RegionResolverConfig is a NewRegionResolver() function parameter.
type RegionResolverConfig struct {
	// NumCols and NumRows are size hints for the RegionResolver constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	// If left at 0, the working storage is grown lazily on demand.
	NumCols uint
	NumRows uint
}

// NewRegionResolver creates a ready-to-use RegionResolver object.
func NewRegionResolver(config RegionResolverConfig) *RegionResolver {
	r := &RegionResolver{
		frontier: newMinheap[regionCoord](64),
		gen:      1,
		numCols:  int(config.NumCols),
		numRows:  int(config.NumRows),
	}
	if config.NumCols != 0 && config.NumRows != 0 {
		r.cells = make([]regionCell, config.NumCols*config.NumRows)
	}
	return r
}

// BuildRegions assigns every reachable grid cell to its closest source.
//
// The sources coordinates are used together with their slice indices:
// the returned RegionMap refers to a source by its position in this slice.
//
// The propagation rules mirror the AStar pathfinding:
// the GridLayer turns every tile tag into a movement cost,
// where 0 means that the cell can not be traversed.
// Entering a cell adds its cost to the accumulated distance,
// so the source cell itself costs 0.
//
// The edge cases are handled as follows:
//   - Empty sources slice: every cell is reported as unreachable (Source of -1).
//   - Out-of-bounds sources: skipped, they do not affect the result.
//   - Sources standing on an impassable (cost 0) cell: skipped.
//   - Duplicated sources: only the first occurrence (smallest index) wins;
//     later duplicates are ignored.
//   - Ties on the minimum cost: resolved by the smallest source index.
//
// This call does not modify the Grid and it never affects
// the GreedyBFS/AStar pathfinding results.
func (r *RegionResolver) BuildRegions(g *Grid, sources []GridCoord, l GridLayer) RegionMap {
	numCols := int(g.numCols)
	numRows := int(g.numRows)

	r.ensureStorage(numCols, numRows)
	r.numCols = numCols
	r.numRows = numRows
	r.frontier.Reset()
	r.nextGen()

	// Seed every valid source with a zero distance.
	for owner, src := range sources {
		if src.X < 0 || src.Y < 0 || src.X >= numCols || src.Y >= numRows {
			continue
		}
		// A source on an impassable cell can not own anything.
		if g.GetCellCost(src, l) == 0 {
			continue
		}
		i := src.Y*numCols + src.X
		cell := &r.cells[i]
		if cell.gen == r.gen {
			// A duplicated source: the first occurrence keeps the ownership.
			continue
		}
		cell.gen = r.gen
		cell.dist = 0
		cell.owner = int32(owner)
		r.frontier.Push(0, regionCoord{
			index: i,
			owner: int32(owner),
			dist:  0,
		})
	}

	// Multi-source Dijkstra: the frontier is ordered by the accumulated cost.
	for !r.frontier.IsEmpty() {
		current := r.frontier.Pop()
		cell := &r.cells[current.index]

		// Skip stale entries. An entry is stale when a better distance
		// was found, or when an equal distance is already owned
		// by a smaller-indexed source.
		if cell.gen != r.gen || cell.dist != current.dist || cell.owner != current.owner {
			continue
		}

		x := current.index % numCols
		y := current.index / numCols

		for _, offset := range &neighborOffsets {
			nx := x + offset.X
			ny := y + offset.Y
			if nx < 0 || ny < 0 || nx >= numCols || ny >= numRows {
				continue
			}
			stepCost := g.getCellCost(uint(nx), uint(ny), l)
			if stepCost == 0 {
				continue
			}
			nextDist := current.dist + uint32(stepCost)
			// Defensive guard against an overflow on pathological costs.
			if nextDist < current.dist {
				continue
			}

			ni := ny*numCols + nx
			neighbor := &r.cells[ni]
			if neighbor.gen != r.gen {
				// First time this cell is reached.
			} else if neighbor.dist < nextDist {
				continue
			} else if neighbor.dist == nextDist && neighbor.owner <= current.owner {
				continue
			}

			neighbor.gen = r.gen
			neighbor.dist = nextDist
			neighbor.owner = current.owner
			r.frontier.Push(int(nextDist), regionCoord{
				index: ni,
				owner: current.owner,
				dist:  nextDist,
			})
		}
	}

	return RegionMap{
		numCols: numCols,
		numRows: numRows,
		cells:   r.cells,
		gen:     r.gen,
	}
}

func (r *RegionResolver) ensureStorage(numCols, numRows int) {
	need := numCols * numRows
	if need <= len(r.cells) {
		return
	}
	r.cells = make([]regionCell, need)
}

func (r *RegionResolver) nextGen() {
	if r.gen == math.MaxUint32 {
		// Extremely unlikely, but keep the generation logic correct.
		for i := range r.cells {
			r.cells[i] = regionCell{}
		}
		r.gen = 1
		return
	}
	r.gen++
}
