package pathing

// OpaqueFunc reports whether a cell blocks the line of sight.
//
// It is only called for the cells that are located inside the grid bounds.
// It is never called for the origin cell and for the cell whose
// visibility is being checked.
type OpaqueFunc func(c GridCoord) bool

// VisibleCellsConfig is a VisibleCells() and AppendVisibleCells() parameter.
type VisibleCellsConfig struct {
	// Origin is the observer cell.
	//
	// The origin cell is always a part of the result.
	// If the origin is located outside of the grid bounds,
	// the result contains only the origin cell.
	Origin GridCoord

	// Radius is the sight distance measured in cells.
	// The cells are filtered by the Chebyshev distance, so a cell
	// {x, y} is a candidate when both |x-origin.x| and |y-origin.y|
	// values are not greater than the radius.
	//
	// Negative values are treated as 0; a radius of 0 makes only
	// the origin cell visible.
	Radius int

	// Opaque is a sight blocking rule.
	//
	// If nil, a cell is opaque when Grid.GetCellIsBlocked reports
	// true for it.
	//
	// An opaque cell is visible itself, but it blocks the sight
	// to the cells behind it.
	Opaque OpaqueFunc
}

// VisibleCells returns the cells that are visible from the observer cell.
//
// The visibility is checked against the cell centers: a cell C is visible
// when the segment between the origin's center and C's center does not
// intersect the interior of any opaque cell, excluding the origin and the
// C cells themselves.
//
// If the segment goes exactly through a corner shared by four cells,
// it only touches the two side cells by that corner. In that case, the
// sight is blocked only when both side cells are opaque. This is the
// usual "permissive" convention: a single wall that is touched by a corner
// does not hide the cell behind that corner, but two walls that form a
// sealed corner do. The result is symmetric: if A sees B, then B sees A.
//
// All cells within the radius are candidates, but only the cells inside
// the grid bounds can be reported. Opaque cells themselves are always
// reported when the line of sight reaches them.
//
// The cells are reported in a stable order: sorted by their Y coordinate
// first and by their X coordinate second (the row-major order).
//
// The query does not modify the grid and does not affect the pathfinding.
// See AppendVisibleCells() if you want to reuse the result buffer.
func (g *Grid) VisibleCells(config VisibleCellsConfig) []GridCoord {
	return g.AppendVisibleCells(nil, config)
}

// AppendVisibleCells is like VisibleCells, but it appends the result
// to the dst slice and returns the extended slice.
//
// The appended cells are sorted by their Y coordinate first and
// by their X coordinate second, but the existing dst content
// is left untouched.
func (g *Grid) AppendVisibleCells(dst []GridCoord, config VisibleCellsConfig) []GridCoord {
	origin := config.Origin
	numCols := int(g.numCols)
	numRows := int(g.numRows)

	if origin.X < 0 || origin.X >= numCols || origin.Y < 0 || origin.Y >= numRows {
		return append(dst, origin)
	}

	radius := config.Radius
	if radius < 0 {
		radius = 0
	}

	minX := origin.X - radius
	if minX < 0 {
		minX = 0
	}
	maxX := origin.X + radius
	if maxX > numCols-1 {
		maxX = numCols - 1
	}
	minY := origin.Y - radius
	if minY < 0 {
		minY = 0
	}
	maxY := origin.Y + radius
	if maxY > numRows-1 {
		maxY = numRows - 1
	}

	// The row-major scan order makes the result sorted without
	// a separate sorting step.
	for y := minY; y <= maxY; y++ {
		for x := minX; x <= maxX; x++ {
			c := GridCoord{X: x, Y: y}
			if c == origin || g.hasLineOfSight(origin, c, config.Opaque) {
				dst = append(dst, c)
			}
		}
	}

	return dst
}

// hasLineOfSight reports whether the target cell is visible from the origin cell.
//
// The check is performed on the segment between the cell centers using an
// integer-only supercover traversal. The origin and target cells are never
// checked for opacity; every other traversed cell is.
func (g *Grid) hasLineOfSight(origin, target GridCoord, opaque OpaqueFunc) bool {
	dx := target.X - origin.X
	dy := target.Y - origin.Y
	if dx == 0 && dy == 0 {
		return true
	}

	nx := intabs(dx)
	ny := intabs(dy)
	sx := 1
	if dx < 0 {
		sx = -1
	}
	sy := 1
	if dy < 0 {
		sy = -1
	}

	cx, cy := origin.X, origin.Y
	ix, iy := 0, 0
	for ix < nx || iy < ny {
		// Compare the distances to the next vertical and horizontal
		// cell boundary. Both sides are multiplied by nx*ny to keep
		// the comparison integer-only.
		p := (1 + 2*ix) * ny
		q := (1 + 2*iy) * nx
		switch {
		case p < q:
			ix++
			cx += sx
		case p > q:
			iy++
			cy += sy
		default:
			// The segment passes exactly through the corner shared
			// by the current cell and the next diagonal cell.
			// The two side cells are touched by the corner only,
			// so the sight is blocked if both of them are opaque.
			if g.cellBlocksSight(GridCoord{X: cx + sx, Y: cy}, opaque) &&
				g.cellBlocksSight(GridCoord{X: cx, Y: cy + sy}, opaque) {
				return false
			}
			ix++
			iy++
			cx += sx
			cy += sy
		}

		if cx == target.X && cy == target.Y {
			// The target cell is visible even when it's opaque.
			return true
		}
		if g.cellBlocksSight(GridCoord{X: cx, Y: cy}, opaque) {
			return false
		}
	}

	return true
}

func (g *Grid) cellBlocksSight(c GridCoord, opaque OpaqueFunc) bool {
	if c.X < 0 || c.X >= int(g.numCols) || c.Y < 0 || c.Y >= int(g.numRows) {
		// Out-of-bounds cells have no tile, so they never block the sight.
		return false
	}
	if opaque != nil {
		return opaque(c)
	}
	return g.GetCellIsBlocked(c)
}

// OpaqueFromLayer returns an OpaqueFunc that treats the cells with
// a zero traversal cost as opaque ones.
//
// It's a convenient way to use the same GridLayer for both the
// pathfinding and the visibility queries.
func OpaqueFromLayer(g *Grid, l GridLayer) OpaqueFunc {
	return func(c GridCoord) bool {
		return g.GetCellCost(c, l) == 0
	}
}
