package pathing

// flowFieldNoCost is a sentinel cost value that means "this cell can't
// reach the flow field target".
const flowFieldNoCost = uint32(0xffffffff)

// FlowField is a reusable target-oriented cost field.
//
// Unlike AStar or GreedyBFS, which run a separate search for every
// start/destination pair, a FlowField runs a single reverse search
// from one target and then answers as many start queries as needed
// in O(1). It is a good fit for the situations where many units
// are chasing the same destination.
//
// The field stores, for every cell, the minimal cost of moving from
// that cell to the target and the first direction to take on that
// route. The costs are computed from the "entry" cost of the cells
// that are visited on the way; the cost of the starting cell itself
// is not included, but the cost of the target cell is. In other words,
// Cost(c) is exactly the cost that AStar.BuildPath would report for
// a path from c to the target (for a reachable destination).
//
// A FlowField that was built for some Grid and GridLayer becomes stale
// when the grid terrain changes. Call Build again to rebuild it.
// The memory used by the field is proportional to the number of
// cells in the grid it was built for.
//
// Use NewFlowField() to obtain an instance and then re-use it.
// A zero value FlowField is not ready to use.
type FlowField struct {
	costs []uint32
	dirs  []uint8

	frontier *minheap[flowFieldNode]

	numCols int
	numRows int
	target  GridCoord
	built   bool
}

// FlowFieldConfig is a NewFlowField() function parameter.
type FlowFieldConfig struct {
	// NumCols and NumRows are size hints for the FlowField constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy
	// to initialize these.
	// If you keep them at 0, no working space is allocated until
	// the first Build call. The field will grow to fit the grid
	// passed to Build in any case.
	NumCols uint
	NumRows uint
}

type flowFieldNode struct {
	Cell uint32
	Cost uint32
}

// NewFlowField creates a ready-to-use FlowField object.
func NewFlowField(config FlowFieldConfig) *FlowField {
	f := &FlowField{
		frontier: newMinheap[flowFieldNode](32),
	}
	if config.NumCols != 0 && config.NumRows != 0 {
		f.resize(int(config.NumCols), int(config.NumRows))
	}
	return f
}

// Build (re)computes the field for the given grid, layer and target.
//
// A target that is outside the grid or that can't be entered
// (its cell cost is 0) is invalid: Build returns false and the field
// becomes empty, so all the subsequent queries report "not reachable".
//
// Terrain blocked by the layer (a cell cost of 0) is never used
// by the field. Cells that can't be reached from the target within
// the grid bounds are also reported as "not reachable".
//
// When several directions provide the same cost, the one with the
// smallest Direction value wins (DirRight < DirDown < DirLeft < DirUp).
// This makes tie resolutions deterministic and independent of
// the search order.
//
// Build reuses the previously allocated memory whenever possible,
// but its memory is always bounded by the number of the grid cells.
func (f *FlowField) Build(g *Grid, target GridCoord, l GridLayer) bool {
	numCols := g.NumCols()
	numRows := g.NumRows()

	f.numCols = numCols
	f.numRows = numRows
	f.target = target
	f.built = false

	f.resize(numCols, numRows)

	// Reset the whole field to the "not reachable" state.
	// This is also what makes the field safe to rebuild after
	// a terrain change: no stale data survives until here.
	for i := range f.costs {
		f.costs[i] = flowFieldNoCost
	}
	for i := range f.dirs {
		f.dirs[i] = uint8(DirNone)
	}

	f.frontier.Reset()

	if target.X < 0 || target.Y < 0 || target.X >= numCols || target.Y >= numRows {
		return false
	}
	if g.GetCellCost(target, l) == 0 {
		return false
	}

	targetIndex := target.Y*numCols + target.X
	f.costs[targetIndex] = 0
	f.frontier.Push(0, flowFieldNode{Cell: uint32(targetIndex), Cost: 0})

	for !f.frontier.IsEmpty() {
		current := f.frontier.Pop()

		// The first pop of a cell with its current cost is the final
		// (settled) one. Later pops with a higher cost are stale
		// duplicates produced by the lazy-deletion approach.
		currentIndex := int(current.Cell)
		if f.costs[currentIndex] != current.Cost {
			continue
		}

		currentCost := current.Cost
		currentX := currentIndex % numCols
		currentY := currentIndex / numCols

		// Moving from a neighbor into the current cell costs
		// the current cell's entry cost.
		currentEntryCost := uint32(g.getCellCost(uint(currentX), uint(currentY), l))

		for dir, offset := range &neighborOffsets {
			nextX := currentX + offset.X
			nextY := currentY + offset.Y
			if nextX < 0 || nextY < 0 || nextX >= numCols || nextY >= numRows {
				continue
			}
			if g.getCellCost(uint(nextX), uint(nextY), l) == 0 {
				continue
			}

			nextIndex := nextY*numCols + nextX
			oldCost := f.costs[nextIndex]
			if currentCost > flowFieldNoCost-currentEntryCost {
				// Saturate instead of wrapping around. This requires
				// a path with ~2^32 cost to trigger, but it keeps the
				// "unreachable" sentinel from ever being produced
				// by an arithmetic overflow.
				continue
			}
			newCost := currentCost + currentEntryCost
			nextDir := uint8(Direction(dir).Reversed())
			if newCost < oldCost {
				f.costs[nextIndex] = newCost
				f.dirs[nextIndex] = nextDir
				f.frontier.Push(int(newCost), flowFieldNode{Cell: uint32(nextIndex), Cost: newCost})
			} else if newCost == oldCost && nextDir < f.dirs[nextIndex] {
				// Equal cost, a canonical direction is selected.
				// No need to re-push the cell: the cost is unchanged
				// and the directions of other cells only depend on costs.
				f.dirs[nextIndex] = nextDir
			}
		}
	}

	f.built = true
	return true
}

// Target returns the target coord that was passed to the last Build call.
// If the field was never built, a zero coord is returned.
func (f *FlowField) Target() GridCoord {
	return f.target
}

// Cost returns the minimal cost of moving from c to the field target.
//
// The second return value is false if the field was not built,
// if c is outside the grid, or if c can't reach the target.
// The target cell itself always has a zero cost and reports true
// when the field is valid.
func (f *FlowField) Cost(c GridCoord) (int, bool) {
	if !f.built {
		return 0, false
	}
	if c.X < 0 || c.Y < 0 || c.X >= f.numCols || c.Y >= f.numRows {
		return 0, false
	}
	cost := f.costs[c.Y*f.numCols+c.X]
	if cost == flowFieldNoCost {
		return 0, false
	}
	return int(cost), true
}

// Next returns the direction to take to get closer to the target from c.
//
// The second return value is false if the field was not built,
// if c is outside the grid, if c can't reach the target, or if c is
// the target itself (there is no next step in that case).
func (f *FlowField) Next(c GridCoord) (Direction, bool) {
	if !f.built {
		return DirNone, false
	}
	if c.X < 0 || c.Y < 0 || c.X >= f.numCols || c.Y >= f.numRows {
		return DirNone, false
	}
	index := c.Y*f.numCols + c.X
	if f.costs[index] == flowFieldNoCost {
		return DirNone, false
	}
	dir := f.dirs[index]
	if dir == uint8(DirNone) {
		// Only the target (or an unreachable cell, handled above)
		// has no direction.
		return DirNone, false
	}
	return Direction(dir), true
}

// resize resizes the field storage to fit a numCols*numRows grid.
//
// The storage is re-used when possible to keep the rebuilds allocation-free
// for the same grid, but a significantly smaller grid releases it, so the
// memory does not stay tied to a previously built bigger grid.
func (f *FlowField) resize(numCols, numRows int) {
	size := numCols * numRows

	if size > cap(f.costs) || cap(f.costs) > 2*size+1024 {
		f.costs = make([]uint32, size)
	} else {
		f.costs = f.costs[:size]
	}

	if size > cap(f.dirs) || cap(f.dirs) > 2*size+1024 {
		f.dirs = make([]uint8, size)
	} else {
		f.dirs = f.dirs[:size]
	}
}
