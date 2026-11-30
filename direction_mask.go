package pathing

// MoveMask is a bit set of axial movement directions.
//
// It is used to describe per-cell exit rules for the directed pathfinding.
// A cell can only be left in the directions included in its mask.
//
// The zero value means "no movement is allowed".
// The MoveAll value includes all four axial directions.
type MoveMask uint8

const (
	MoveNone MoveMask = 0

	MoveRight MoveMask = 1 << DirRight
	MoveDown  MoveMask = 1 << DirDown
	MoveLeft  MoveMask = 1 << DirLeft
	MoveUp    MoveMask = 1 << DirUp

	MoveAll MoveMask = MoveRight | MoveDown | MoveLeft | MoveUp

	// moveMaskAllBits covers the 4 direction bits and nothing else.
	moveMaskAllBits = uint8(MoveAll)
)

// Has reports whether the mask includes the given direction.
// DirNone and any other non-axial direction always report false.
func (m MoveMask) Has(d Direction) bool {
	if d < DirRight || d > DirUp {
		return false
	}
	return m&(1<<d) != 0
}

// With returns a mask that has the given direction added to it.
// Non-axial directions do not affect the result.
func (m MoveMask) With(d Direction) MoveMask {
	if d < DirRight || d > DirUp {
		return m
	}
	return m | (1 << d)
}

// Without returns a mask that has the given direction removed from it.
// Non-axial directions do not affect the result.
func (m MoveMask) Without(d Direction) MoveMask {
	if d < DirRight || d > DirUp {
		return m
	}
	return m &^ (1 << d)
}
