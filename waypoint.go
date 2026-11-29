package pathing

// Waypoint is a world-space position on a simplified path.
//
// The X and Y values use the same coordinate system as the Grid world
// coordinates; a waypoint always points to a cell center and can be
// produced with Grid.CoordToPos().
type Waypoint struct {
	X float64
	Y float64
}

// SimplifyPath turns a cell-by-cell GridPath into a small ordered list
// of world-space waypoints connected by straight line segments.
//
// It is an optional post-processing step: the input path is never
// modified, its iteration position is left untouched and the returned
// waypoints follow the original movement order, starting at the given
// start cell. Replaying the input path from start must stay inside the
// grid; any segment that reaches an out-of-bounds cell is rejected and
// the corresponding bend is kept.
//
// A middle cell may be dropped only when the straight segment between
// the two kept waypoints satisfies both of these conditions:
//
//   - Every cell swept by the segment is traversable on the given layer.
//     A cost of 0 means "blocked" (see GridLayer); the grid "blocked"
//     bit is respected through the layer, exactly like in BuildPath.
//     When a segment passes exactly through a cell corner, the two cells
//     on both sides of the corner are required to be traversable, so a
//     line can never slip diagonally through a blocked corner or a wall.
//   - The segment movement cost is not higher than the cost of the
//     original path cells it replaces. The cost is summed per entered
//     cell, using the same convention as AStar (the start cell is not
//     charged); at an exact corner crossing only the entered diagonal
//     cell is charged, while the two side cells still have to be open.
//
// The swept-cell test works on cell indices rather than pixel geometry,
// so grids with non-square CellWidth/CellHeight values are handled
// identically to square ones. All comparisons use integer arithmetic,
// therefore the result is deterministic.
//
// A zero-length path (start cell being the destination, or an empty path)
// yields a single waypoint at the start cell. Partial paths are handled
// like complete ones: they are simplified as far as the traversability
// and cost rules allow.
func SimplifyPath(g *Grid, start GridCoord, p GridPath, l GridLayer) []Waypoint {
	// A GridPath holds at most gridPathMaxLen steps, so every working
	// buffer below is bounded by gridPathMaxLen+1 and can live on the
	// stack: apart from the returned waypoint slice, SimplifyPath does
	// no heap allocations.
	var cellBuf [gridPathMaxLen + 1]GridCoord
	var costBuf [gridPathMaxLen + 1]int
	var keptBuf [gridPathMaxLen + 1]GridCoord

	// Reconstruct the ordered cell sequence without touching p's
	// iterator state: Get(i) reports the i-th step regardless of pos.
	cells := cellBuf[:1]
	cells[0] = start

	cur := start
	for i := 0; i < p.Len(); i++ {
		cur = cur.Move(p.Get(i))
		cells = append(cells, cur)
	}

	// Prefix entry costs: prefixCost[k] is the cost of entering
	// cells[1..k], so the original segment cells[i+1..j] costs
	// prefixCost[j]-prefixCost[i].
	prefixCost := costBuf[:len(cells)]
	runningCost := 0
	for i := 1; i < len(cells); i++ {
		runningCost += int(g.GetCellCost(cells[i], l))
		prefixCost[i] = runningCost
	}

	// Greedy line folding: keep the furthest cell reachable from the
	// current waypoint by a single valid segment. On a grid where
	// reachability is transitive this produces the minimum number of
	// waypoints any folding of this cell sequence can have.
	kept := keptBuf[:1]
	kept[0] = cells[0]

	// A cell may appear more than once in a path containing loops.
	// A waypoint can never point back at an already kept cell, otherwise
	// the output route would move backwards.
	isKept := func(c GridCoord) bool {
		for _, k := range kept {
			if k == c {
				return true
			}
		}
		return false
	}

	i := 0
	for i < len(cells)-1 {
		j := -1
		for k := i + 1; k < len(cells); k++ {
			if isKept(cells[k]) {
				continue
			}
			ok, lineCost := segmentIsValid(g, cells[i], cells[k], l)
			if !ok {
				// Neither traversability nor the cost cap is monotone
				// along k: a segment to a further cell may route around
				// the blocked or expensive area, so keep scanning.
				continue
			}
			if lineCost <= prefixCost[k]-prefixCost[i] {
				j = k
			}
		}
		if j == -1 {
			// No straight segment from the current waypoint passes the
			// rules. Advance to the next original cell instead: two
			// neighboring path cells are always connected by a valid
			// segment, because every cell of a built path is reachable.
			// Cells that merely loop back to an already kept waypoint
			// are skipped until a new cell appears.
			j = i + 1
			for j < len(cells) && isKept(cells[j]) {
				j++
			}
			if j >= len(cells) {
				break
			}
		}
		kept = append(kept, cells[j])
		i = j
	}

	waypoints := make([]Waypoint, len(kept))
	for i, c := range kept {
		x, y := g.CoordToPos(c)
		waypoints[i] = Waypoint{X: x, Y: y}
	}

	return waypoints
}

// segmentIsValid reports whether a straight center-to-center segment
// between the two cells can replace the path cells in between, and
// returns the segment movement cost.
//
// A false result means at least one swept cell is blocked (a zero layer
// cost, which also covers out-of-bounds cells and the grid blocked bit).
//
// At an exact corner crossing the two side cells are only grazed by the
// segment, so they are required to be traversable but are not charged:
// the diagonal cell entered at that crossing is charged once, matching
// the AStar convention of paying for every cell that is entered.
func segmentIsValid(g *Grid, from, to GridCoord, l GridLayer) (bool, int) {
	if from == to {
		return true, 0
	}

	ok, cost := true, 0

	lineCoveredCells(from, to, func(c GridCoord, grazed bool) bool {
		if c == from {
			// The starting cell is paid by the previous segment,
			// matching the AStar per-entry cost convention.
			return true
		}
		cellCost := g.GetCellCost(c, l)
		if cellCost == 0 {
			ok = false
			return false
		}
		if !grazed {
			cost += int(cellCost)
		}
		return true
	})

	return ok, cost
}

// lineCoveredCells enumerates every grid cell swept by the straight
// segment connecting the centers of the from and to cells, invoking f
// for each cell, the from cell first.
//
// The boolean argument of f reports whether the cell is only grazed:
// a grazed cell is a corner side cell touched at a single point where
// the segment crosses two cell borders at once. Such cells still count
// as swept for traversability purposes, but callers doing per-entry
// cost accounting should not charge them. A false f result stops the
// enumeration.
//
// The traversal is an integer Amanatides-Woo style DDA performed in a
// doubled cell space: cell centers then have odd coordinates and cell
// borders even coordinates, which keeps every crossing time an exact
// rational number and the whole computation free of floating point.
//
// When the segment crosses a horizontal and a vertical border at the
// same time (an exact cell corner), both cells adjacent to that corner
// are reported (grazed) before the diagonal one, so callers applying a
// traversability test never allow a segment to cut through the corner
// between two blocked cells.
func lineCoveredCells(from, to GridCoord, f func(c GridCoord, grazed bool) bool) {
	dx := to.X - from.X
	dy := to.Y - from.Y

	stepX := 1
	if dx < 0 {
		stepX = -1
	}
	stepY := 1
	if dy < 0 {
		stepY = -1
	}

	adx := intabs(dx)
	ady := intabs(dy)

	cellX, cellY := from.X, from.Y
	if !f(from, false) {
		return
	}

	if dx == 0 {
		// Purely vertical segment: only the column changes.
		for k := 0; k < ady; k++ {
			cellY += stepY
			if !f(GridCoord{X: cellX, Y: cellY}, false) {
				return
			}
		}
		return
	}
	if dy == 0 {
		// Purely horizontal segment: only the row changes.
		for k := 0; k < adx; k++ {
			cellX += stepX
			if !f(GridCoord{X: cellX, Y: cellY}, false) {
				return
			}
		}
		return
	}

	// Crossing times are kept as fractions with a common denominator,
	// so every comparison is an exact integer one:
	//
	//	tMaxX = numX / (2*adx*ady), tMaxY = numY / (2*adx*ady)
	//
	// A border crossing advances the matching numerator by one whole
	// parameter unit expressed in that common denominator.
	//
	// The values stay small: adx and ady are bounded by gridPathMaxLen
	// (56), so a numerator never exceeds 2*adx*ady (~6k) and there is
	// no risk of an int overflow on any supported platform.
	numX := ady         // tMaxX starts at 1/(2*adx)
	numY := adx         // tMaxY starts at 1/(2*ady)
	stepXNum := 2 * ady // one t-unit between vertical borders
	stepYNum := 2 * adx // one t-unit between horizontal borders

	for {
		if cellX == to.X && cellY == to.Y {
			return
		}

		// tMaxX <= tMaxY  <=>  numX <= numY, the denominators match.
		switch {
		case numX < numY:
			// Crosses a vertical border only.
			cellX += stepX
			if !f(GridCoord{X: cellX, Y: cellY}, false) {
				return
			}
			numX += stepXNum
		case numY < numX:
			// Crosses a horizontal border only.
			cellY += stepY
			if !f(GridCoord{X: cellX, Y: cellY}, false) {
				return
			}
			numY += stepYNum
		default:
			// Exact corner crossing: report both side cells as grazed
			// first, then advance diagonally. Only the entered diagonal
			// cell is a regular (charged) visit.
			sideX := GridCoord{X: cellX + stepX, Y: cellY}
			sideY := GridCoord{X: cellX, Y: cellY + stepY}
			if !f(sideX, true) || !f(sideY, true) {
				return
			}
			cellX += stepX
			cellY += stepY
			if !f(GridCoord{X: cellX, Y: cellY}, false) {
				return
			}
			numX += stepXNum
			numY += stepYNum
		}
	}
}
