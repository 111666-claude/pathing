package pathing

import (
	"math"
	"reflect"
	"testing"
)

func collectCoveredCells(from, to GridCoord) []GridCoord {
	cells := make([]GridCoord, 0)
	lineCoveredCells(from, to, func(c GridCoord, _ bool) bool {
		cells = append(cells, c)
		return true
	})
	return cells
}

// collectCoveredCellsWithFlag returns the swept cells together with the
// grazed flag reported by the DDA.
func collectCoveredCellsWithFlag(from, to GridCoord) []struct {
	Cell   GridCoord
	Grazed bool
} {
	out := make([]struct {
		Cell   GridCoord
		Grazed bool
	}, 0)
	lineCoveredCells(from, to, func(c GridCoord, grazed bool) bool {
		out = append(out, struct {
			Cell   GridCoord
			Grazed bool
		}{c, grazed})
		return true
	})
	return out
}

func TestLineCoveredCellsAxisAligned(t *testing.T) {
	tests := []struct {
		name string
		from GridCoord
		to   GridCoord
		want []GridCoord
	}{
		{
			name: "zero length",
			from: GridCoord{X: 2, Y: 2},
			to:   GridCoord{X: 2, Y: 2},
			want: []GridCoord{{X: 2, Y: 2}},
		},
		{
			name: "horizontal right",
			from: GridCoord{X: 0, Y: 1},
			to:   GridCoord{X: 3, Y: 1},
			want: []GridCoord{
				{X: 0, Y: 1}, {X: 1, Y: 1}, {X: 2, Y: 1}, {X: 3, Y: 1},
			},
		},
		{
			name: "horizontal left",
			from: GridCoord{X: 3, Y: 1},
			to:   GridCoord{X: 0, Y: 1},
			want: []GridCoord{
				{X: 3, Y: 1}, {X: 2, Y: 1}, {X: 1, Y: 1}, {X: 0, Y: 1},
			},
		},
		{
			name: "vertical down",
			from: GridCoord{X: 1, Y: 0},
			to:   GridCoord{X: 1, Y: 3},
			want: []GridCoord{
				{X: 1, Y: 0}, {X: 1, Y: 1}, {X: 1, Y: 2}, {X: 1, Y: 3},
			},
		},
		{
			name: "vertical up",
			from: GridCoord{X: 1, Y: 3},
			to:   GridCoord{X: 1, Y: 0},
			want: []GridCoord{
				{X: 1, Y: 3}, {X: 1, Y: 2}, {X: 1, Y: 1}, {X: 1, Y: 0},
			},
		},
	}

	for _, test := range tests {
		t.Run(test.name, func(t *testing.T) {
			have := collectCoveredCells(test.from, test.to)
			if !reflect.DeepEqual(have, test.want) {
				t.Fatalf("covered cells mismatch\nhave: %v\nwant: %v", have, test.want)
			}
		})
	}
}

func TestLineCoveredCellsDiagonal(t *testing.T) {
	// A 2-step diagonal crosses an exact corner on each step.
	// Hand-drawn coverage (from (0,0) to (2,2)):
	//
	//	+---+---+---+
	//	|   | s | d |   s = corner side cell (must be open)
	//	+---+---+---+   d = diagonal cell (charged)
	//	| s | d | s |
	//	+---+---+---+
	//	| A | s | d |   A = start
	//	+---+---+---+
	//
	// The two side cells of each corner are reported before the
	// diagonal cell, so any blocked corner is visible to the caller.
	want := []GridCoord{
		{X: 0, Y: 0}, // start
		{X: 1, Y: 0}, // corner 1 side
		{X: 0, Y: 1}, // corner 1 side
		{X: 1, Y: 1}, // corner 1 diagonal
		{X: 2, Y: 1}, // corner 2 side
		{X: 1, Y: 2}, // corner 2 side
		{X: 2, Y: 2}, // corner 2 diagonal (end)
	}
	have := collectCoveredCells(GridCoord{X: 0, Y: 0}, GridCoord{X: 2, Y: 2})
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("diagonal covered cells mismatch\nhave: %v\nwant: %v", have, want)
	}

	// Reverse direction must enumerate the same cells in reverse order.
	revWant := make([]GridCoord, len(want))
	for i, c := range want {
		revWant[len(want)-1-i] = c
	}
	revHave := collectCoveredCells(GridCoord{X: 2, Y: 2}, GridCoord{X: 0, Y: 0})
	if !reflect.DeepEqual(revHave, revWant) {
		t.Fatalf("reversed diagonal covered cells mismatch\nhave: %v\nwant: %v", revHave, revWant)
	}
}

func TestLineCoveredCellsSteepShallow(t *testing.T) {
	// Segment (0,0) -> (2,1), hand-drawn:
	//
	//	+-------+-------+-------+
	//	|       |       |   B   |   B = end (2,1)
	//	+-------+-------+-------+
	//	|   A   |       |       |   A = start (0,0)
	//	+-------+-------+-------+
	//
	// The line crosses the horizontal border at t=1 and the vertical
	// border x=1 at t=0.5, so (1,0) is entered before (1,1),
	// and (2,1) is reached through the second vertical border.
	want := []GridCoord{
		{X: 0, Y: 0},
		{X: 1, Y: 0},
		{X: 1, Y: 1},
		{X: 2, Y: 1},
	}
	have := collectCoveredCells(GridCoord{X: 0, Y: 0}, GridCoord{X: 2, Y: 1})
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("shallow line covered cells mismatch\nhave: %v\nwant: %v", have, want)
	}

	// A steep line is the transposed picture.
	wantSteep := []GridCoord{
		{X: 0, Y: 0},
		{X: 0, Y: 1},
		{X: 1, Y: 1},
		{X: 1, Y: 2},
	}
	haveSteep := collectCoveredCells(GridCoord{X: 0, Y: 0}, GridCoord{X: 1, Y: 2})
	if !reflect.DeepEqual(haveSteep, wantSteep) {
		t.Fatalf("steep line covered cells mismatch\nhave: %v\nwant: %v", haveSteep, wantSteep)
	}
}

func TestLineCoveredCellsNegativeQuadrant(t *testing.T) {
	// Deltas are negative on both axes; the enumeration must stay
	// deterministic and stay on the segment.
	want := []GridCoord{
		{X: 2, Y: 2},
		{X: 1, Y: 2},
		{X: 2, Y: 1},
		{X: 1, Y: 1},
		{X: 0, Y: 1},
		{X: 1, Y: 0},
		{X: 0, Y: 0},
	}
	have := collectCoveredCells(GridCoord{X: 2, Y: 2}, GridCoord{X: 0, Y: 0})
	if !reflect.DeepEqual(have, want) {
		t.Fatalf("negative quadrant covered cells mismatch\nhave: %v\nwant: %v", have, want)
	}
}

// bruteForceCoveredCells computes the swept cell set independently using
// dense parametric sampling in world coordinates and serves as a
// cross-check of the integer DDA implementation.
func bruteForceCoveredCells(t *testing.T, from, to GridCoord, cellW, cellH int) map[GridCoord]bool {
	t.Helper()

	fx0 := float64(from.X)*float64(cellW) + float64(cellW)/2
	fy0 := float64(from.Y)*float64(cellH) + float64(cellH)/2
	fx1 := float64(to.X)*float64(cellW) + float64(cellW)/2
	fy1 := float64(to.Y)*float64(cellH) + float64(cellH)/2

	seen := make(map[GridCoord]bool)
	const samples = 4096
	for i := 0; i <= samples; i++ {
		tt := float64(i) / float64(samples)
		x := fx0 + (fx1-fx0)*tt
		y := fy0 + (fy1-fy0)*tt
		// Floor division: world coords may be negative here.
		cx := int(math.Floor(x / float64(cellW)))
		cy := int(math.Floor(y / float64(cellH)))
		seen[GridCoord{X: cx, Y: cy}] = true
	}
	return seen
}

func TestLineCoveredCellsMatchesSampling(t *testing.T) {
	const cellW, cellH = 32, 48 // Intentionally non-square.

	for dx := -4; dx <= 4; dx++ {
		for dy := -4; dy <= 4; dy++ {
			from := GridCoord{X: 6, Y: 6}
			to := GridCoord{X: from.X + dx, Y: from.Y + dy}

			haveSet := make(map[GridCoord]bool)
			lineCoveredCells(from, to, func(c GridCoord, _ bool) bool {
				if haveSet[c] {
					t.Fatalf("cell %v reported twice for segment %v->%v", c, from, to)
				}
				haveSet[c] = true
				return true
			})

			wantSet := bruteForceCoveredCells(t, from, to, cellW, cellH)

			// Every sampled cell must be covered by the DDA.
			for c := range wantSet {
				if !haveSet[c] {
					t.Fatalf("segment %v->%v misses sampled cell %v\nhave: %v", from, to, c, haveSet)
				}
			}

			// Extra cells are only the conservative corner side cells:
			// they share an edge with a sampled cell and a corner with
			// the diagonal cell the DDA enters at that crossing.
			for c := range haveSet {
				if wantSet[c] {
					continue
				}
				shared := false
				for _, n := range []GridCoord{
					{X: c.X + 1, Y: c.Y},
					{X: c.X - 1, Y: c.Y},
					{X: c.X, Y: c.Y + 1},
					{X: c.X, Y: c.Y - 1},
				} {
					if wantSet[n] {
						shared = true
						break
					}
				}
				if !shared {
					t.Fatalf("segment %v->%v reports unexpected cell %v not near any corner", from, to, c)
				}
			}
		}
	}
}

func TestLineCoveredCellsCallbackStops(t *testing.T) {
	var visited []GridCoord
	lineCoveredCells(GridCoord{X: 0, Y: 0}, GridCoord{X: 4, Y: 0}, func(c GridCoord, _ bool) bool {
		visited = append(visited, c)
		return len(visited) < 2
	})
	want := []GridCoord{{X: 0, Y: 0}, {X: 1, Y: 0}}
	if !reflect.DeepEqual(visited, want) {
		t.Fatalf("callback stop mismatch\nhave: %v\nwant: %v", visited, want)
	}
}

func TestLineCoveredCellsGrazedFlag(t *testing.T) {
	// On an exact diagonal, the two corner side cells of every corner
	// crossing must be marked grazed while all other visits are regular.
	flagged := collectCoveredCellsWithFlag(GridCoord{X: 0, Y: 0}, GridCoord{X: 2, Y: 2})
	grazedSet := make(map[GridCoord]bool)
	for _, v := range flagged {
		if v.Grazed {
			grazedSet[v.Cell] = true
		}
	}
	wantGrazed := map[GridCoord]bool{
		{X: 1, Y: 0}: true,
		{X: 0, Y: 1}: true,
		{X: 2, Y: 1}: true,
		{X: 1, Y: 2}: true,
	}
	if !reflect.DeepEqual(grazedSet, wantGrazed) {
		t.Fatalf("grazed set mismatch\nhave: %v\nwant: %v", grazedSet, wantGrazed)
	}

	// Axis-aligned segments never graze anything.
	for _, v := range collectCoveredCellsWithFlag(GridCoord{X: 0, Y: 0}, GridCoord{X: 3, Y: 0}) {
		if v.Grazed {
			t.Fatalf("axis-aligned cell %v reported as grazed", v.Cell)
		}
	}
}

// TestSegmentIsValidCostRules pins the segment cost model:
// blocked cells (including corner side cells) reject a segment, while
// grazed side cells of an open corner are traversable but not charged.
func TestSegmentIsValidCostRules(t *testing.T) {
	// 3x3 all-plain grid.
	g := NewGrid(GridConfig{WorldWidth: 96, WorldHeight: 96})
	l := MakeGridLayer([8]uint8{1, 0, 3, 0, 0, 0, 0, 0})

	ok, cost := segmentIsValid(g, GridCoord{X: 0, Y: 0}, GridCoord{X: 2, Y: 2}, l)
	if !ok {
		t.Fatal("open diagonal must be valid")
	}
	// Two diagonal cells entered, each costs 1; the four grazed side
	// cells are not charged.
	if cost != 2 {
		t.Fatalf("open diagonal cost = %d, want 2", cost)
	}

	// Close the center cell: every A->B line touches it through a corner,
	// so the segment must be rejected even though it is only grazed.
	g.SetCellTile(GridCoord{X: 1, Y: 1}, 1)
	ok, _ = segmentIsValid(g, GridCoord{X: 0, Y: 0}, GridCoord{X: 2, Y: 2}, l)
	if ok {
		t.Fatal("diagonal across a blocked center corner must be rejected")
	}

	// Reopen it and place a forest at one grazed side cell instead.
	g.SetCellTile(GridCoord{X: 1, Y: 1}, 0)
	g.SetCellTile(GridCoord{X: 1, Y: 0}, 2)
	ok, cost = segmentIsValid(g, GridCoord{X: 0, Y: 0}, GridCoord{X: 2, Y: 2}, l)
	if !ok {
		t.Fatal("an expensive but passable grazed cell must not reject the segment")
	}
	if cost != 2 {
		t.Fatalf("grazed forest must not be charged, cost = %d, want 2", cost)
	}

	// A diagonal that enters the forest as a regular (non-grazed) cell
	// charges its cost 3.
	g2 := NewGrid(GridConfig{WorldWidth: 160, WorldHeight: 128})
	g2.SetCellTile(GridCoord{X: 2, Y: 1}, 2)
	ok, cost = segmentIsValid(g2, GridCoord{X: 0, Y: 0}, GridCoord{X: 4, Y: 2}, l)
	if !ok {
		t.Fatal("segment through passable forest must be valid")
	}
	// Entered cells on the (0,0)->(4,2) line are (1,0), (1,1), (2,1),
	// (3,1), (3,2), (4,2); the forest (cost 3) is one of them, so the
	// total is five plain cells plus the forest one.
	if cost != 8 {
		t.Fatalf("entered forest cost mismatch, cost = %d, want 8", cost)
	}

	// Out-of-bounds endpoints make the segment invalid.
	ok, _ = segmentIsValid(g, GridCoord{X: 0, Y: 0}, GridCoord{X: 9, Y: 9}, l)
	if ok {
		t.Fatal("out-of-bounds segment must be rejected")
	}

	// Zero-length segments are valid and free.
	ok, cost = segmentIsValid(g, GridCoord{X: 1, Y: 1}, GridCoord{X: 1, Y: 1}, l)
	if !ok || cost != 0 {
		t.Fatalf("zero-length segment: ok=%v cost=%d, want true/0", ok, cost)
	}
}
