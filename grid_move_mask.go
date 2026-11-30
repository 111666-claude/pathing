package pathing

// moveMaskSetFlag marks a cell whose movement mask was explicitly declared.
// The lower 4 bits are the actual MoveMask value.
const moveMaskSetFlag = 1 << 4

// SetCellMoveMask declares the directions in which a movement may *leave*
// the given cell.
//
// This is a directed movement rule: it only restricts the outgoing edges of
// this cell. It does not say anything about the moves that lead *into* this
// cell, and it does not affect the outgoing edges of any other cell.
// In other words, if a cell allows an exit to its right, that does not make
// the reverse (left) exit of the right neighbour legal by itself.
//
// Cells with no declared mask can be left in all four axial directions
// (the usual undirected Grid behaviour). Once a mask is declared, only the
// directions included in it are allowed. Use ClearCellMoveMask to restore
// the default.
//
// A direction that points outside of the grid is never usable, even if it
// is included in the mask; the map edges always stay solid.
// Similarly, an exit that leads into a non-traversable cell is rejected by
// the pathfinders.
//
// Out-of-bounds coordinates are ignored.
func (g *Grid) SetCellMoveMask(c GridCoord, mask MoveMask) {
	x := uint(c.X)
	y := uint(c.Y)
	if x >= g.numCols || y >= g.numRows {
		return
	}
	if g.moveMasks == nil {
		g.moveMasks = make([]uint8, int(g.numCols*g.numRows))
	}
	g.moveMasks[y*g.numCols+x] = uint8(mask)&moveMaskAllBits | moveMaskSetFlag
}

// ClearCellMoveMask removes a mask declared by SetCellMoveMask,
// restoring the default four-directional movement for this cell.
//
// Out-of-bounds coordinates are ignored.
func (g *Grid) ClearCellMoveMask(c GridCoord) {
	x := uint(c.X)
	y := uint(c.Y)
	if x >= g.numCols || y >= g.numRows {
		return
	}
	if g.moveMasks != nil {
		g.moveMasks[y*g.numCols+x] = 0
	}
}

// IsCellMoveMaskSet reports whether the cell has an explicitly declared
// movement mask. Cells without one use the default four-directional movement.
//
// An out-of-bounds cell reports false.
func (g *Grid) IsCellMoveMaskSet(c GridCoord) bool {
	x := uint(c.X)
	y := uint(c.Y)
	if x >= g.numCols || y >= g.numRows {
		return false
	}
	return g.moveMasks != nil && g.moveMasks[y*g.numCols+x]&moveMaskSetFlag != 0
}

// GetCellMoveMask returns the directions in which a movement may leave
// the given cell.
//
// If the cell has no declared mask, MoveAll is returned.
// An explicitly declared empty mask is returned as MoveNone.
//
// An out-of-bounds cell returns MoveNone.
func (g *Grid) GetCellMoveMask(c GridCoord) MoveMask {
	x := uint(c.X)
	y := uint(c.Y)
	if x >= g.numCols || y >= g.numRows {
		return MoveNone
	}
	return g.getCellMoveMask(x, y)
}

// getCellMoveMask is GetCellMoveMask for the in-bounds cell coordinates.
// It is used by the pathfinding hot loops.
func (g *Grid) getCellMoveMask(x, y uint) MoveMask {
	moveMasks := g.moveMasks
	if moveMasks == nil {
		return MoveAll
	}
	v := moveMasks[y*g.numCols+x]
	if v&moveMaskSetFlag == 0 {
		return MoveAll
	}
	return MoveMask(v & moveMaskAllBits)
}
