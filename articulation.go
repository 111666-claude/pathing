package pathing

// ArticulationPoint is a single cut vertex reported by [ArticulationFinder].
//
// A passable cell is an articulation point when removing it (together with
// its four incident edges) increases the number of connected components of
// the passable-cell graph: the region that used to contain the cell gets
// split, or a leaf cell gets detached.
type ArticulationPoint struct {
	// Coord is the cut cell coordinate.
	Coord GridCoord

	// Region is the identifier of the connected component the cell
	// belonged to before the removal.
	//
	// Regions are numbered starting from 0 in the order their first
	// cell is encountered during a row-major (Y, then X) scan.
	Region int
}

// ArticulationFinder finds articulation points (cut cells) of a Grid.
//
// The analysis works on the graph induced by the GridLayer:
// every cell whose layer cost is non-zero (including the blocked-bit
// overrides configured via [MakeGridLayerWithBlocked]) is a vertex,
// and two vertices sharing a side are connected by an edge.
// Diagonal adjacency does not count.
//
// The check never modifies the Grid and takes O(V+E) time and O(V)
// memory, where V is the number of cells and E the number of
// passable side-adjacencies, so it stays bounded for large maps.
//
// Once created, you should re-use the finder instead of constructing
// a new one for every check.
type ArticulationFinder struct {
	// Per-cell algorithm state, indexed by y*gridNumCols+x.
	// disc is the DFS discovery order (-1 = not visited).
	// low is the lowest discovery order reachable from the subtree.
	// parent is the DFS tree parent (-1 = DFS root).
	// region is the connected component id the cell belongs to.
	// isArt marks the cells identified as articulation points.
	disc   []int32
	low    []int32
	parent []int32
	region []int32
	isArt  []bool

	// Reusable DFS working stacks. A frame is a pair
	// (cell, next neighbor offset index).
	stackCell []int32
	stackNext []uint8

	// Reusable result slice; returned to the caller and rebuilt on every run.
	result []ArticulationPoint
}

// ArticulationFinderConfig is a [NewArticulationFinder] parameter.
type ArticulationFinderConfig struct {
	// NumCols and NumRows are size hints for the ArticulationFinder constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	// If you keep them at 0, the max amount of the working space will be allocated.
	// It's like a size hint: the constructor may allocate a smaller working area
	// if the grids you're going to operate on are small.
	NumCols uint
	NumRows uint
}

// NewArticulationFinder creates a ready-to-use ArticulationFinder object.
func NewArticulationFinder(config ArticulationFinderConfig) *ArticulationFinder {
	if config.NumCols == 0 {
		config.NumCols = gridMapSide
	}
	if config.NumRows == 0 {
		config.NumRows = gridMapSide
	}

	f := &ArticulationFinder{}

	size := int(config.NumCols) * int(config.NumRows)
	f.disc = make([]int32, size)
	f.low = make([]int32, size)
	f.parent = make([]int32, size)
	f.region = make([]int32, size)
	f.isArt = make([]bool, size)
	// A DFS stack never holds more cells than the grid itself.
	f.stackCell = make([]int32, 0, size)
	f.stackNext = make([]uint8, 0, size)

	return f
}

// FindArticulationPoints reports every passable cell whose removal
// increases the number of connected components of the passable graph.
//
// The result is sorted by cell coordinate in row-major order (Y first,
// then X) and every entry carries the original connected component id.
// An already disconnected map is handled naturally: every component is
// analyzed independently and a zero-area (or fully blocked) map yields
// an empty result.
//
// The Grid is never modified. The returned slice is owned by the
// finder and reused on the next call, so copy it if you need to keep
// the results across runs.
func (f *ArticulationFinder) FindArticulationPoints(g *Grid, l GridLayer) []ArticulationPoint {
	f.result = f.result[:0]

	numCols := g.numCols
	numRows := g.numRows
	numCells := numCols * numRows
	if numCells == 0 {
		return f.result
	}

	// The finder may have been created with smaller size hints than the
	// actual grid. Grow the working arrays once; subsequent runs reuse them.
	if numCells > uint(len(f.disc)) {
		f.disc = make([]int32, numCells)
		f.low = make([]int32, numCells)
		f.parent = make([]int32, numCells)
		f.region = make([]int32, numCells)
		f.isArt = make([]bool, numCells)
		f.stackCell = make([]int32, 0, numCells)
		f.stackNext = make([]uint8, 0, numCells)
	}

	disc := f.disc[:numCells]
	low := f.low[:numCells]
	parent := f.parent[:numCells]
	region := f.region[:numCells]
	isArt := f.isArt[:numCells]
	for i := range disc {
		disc[i] = -1
		isArt[i] = false
	}

	stackCell := f.stackCell[:0]
	stackNext := f.stackNext[:0]

	timer := int32(0)
	regionID := int32(0)

	for root := uint(0); root < numCells; root++ {
		rootX := root % numCols
		rootY := root / numCols
		if disc[root] != -1 || g.getCellCost(rootX, rootY, l) == 0 {
			continue
		}

		// Start a new connected component. Run an iterative DFS that
		// computes discovery order and low-link values to identify
		// articulation points (Tarjan's algorithm, undirected variant).
		disc[root] = timer
		low[root] = timer
		timer++
		parent[root] = -1
		region[root] = regionID
		rootChildren := int32(0)

		stackCell = append(stackCell, int32(root))
		stackNext = append(stackNext, 0)

		for len(stackCell) != 0 {
			top := len(stackCell) - 1
			u := uint(stackCell[top])
			next := stackNext[top]

			if next < uint8(len(neighborOffsets)) {
				stackNext[top] = next + 1

				ux := u % numCols
				uy := u / numCols
				offset := neighborOffsets[next]
				vx := ux + uint(offset.X)
				vy := uy + uint(offset.Y)
				if vx >= numCols || vy >= numRows {
					continue
				}
				v := vy*numCols + vx
				if g.getCellCost(vx, vy, l) == 0 {
					continue
				}

				if disc[v] == -1 {
					// v becomes a DFS child of u. When u itself is the
					// component root, this grows the root child count.
					isRootChild := parent[u] == -1
					parent[v] = int32(u)
					region[v] = regionID
					disc[v] = timer
					low[v] = timer
					timer++
					if isRootChild {
						rootChildren++
					}
					stackCell = append(stackCell, int32(v))
					stackNext = append(stackNext, 0)
					continue
				}

				// An already visited neighbor that is not the DFS parent
				// is a back edge; parallel edges cannot occur on a grid.
				if int32(v) != parent[u] && disc[v] < low[u] {
					low[u] = disc[v]
				}
				continue
			}

			// All neighbors of u were processed: pop the frame and,
			// unless u is the root, update the parent's low-link and
			// test the non-root articulation condition.
			stackCell = stackCell[:top]
			stackNext = stackNext[:top]

			p := parent[u]
			if p == -1 {
				// The DFS root is an articulation point only when it
				// has more than one DFS tree child.
				if rootChildren > 1 {
					isArt[u] = true
				}
				continue
			}

			// Non-root vertex: it is an articulation point when one of
			// its subtrees can reach neither p nor anything above it.
			//
			// Note that disc[root] == 0 would make the low[u] >= disc[p]
			// test trivially true, so a root parent is skipped here;
			// the root gets its dedicated multi-child rule below.
			pu := uint(p)
			if low[u] < low[pu] {
				low[pu] = low[u]
			}
			if parent[pu] != -1 && low[u] >= disc[pu] {
				isArt[pu] = true
			}
		}

		regionID++
	}

	// A row-major scan of the flat cell index space yields the stable
	// (Y, then X) coordinate ordering required for the result.
	for i := uint(0); i < numCells; i++ {
		if !isArt[i] {
			continue
		}
		f.result = append(f.result, ArticulationPoint{
			Coord: GridCoord{
				X: int(i % numCols),
				Y: int(i / numCols),
			},
			Region: int(region[i]),
		})
	}

	f.stackCell = stackCell
	f.stackNext = stackNext

	return f.result
}
