package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

// TestCoopPlannerConstructible is a compile-time/constructor smoke check.
func TestCoopPlannerConstructible(t *testing.T) {
	p := pathing.NewCoopPlanner(pathing.CoopConfig{})
	if p == nil {
		t.Fatal("NewCoopPlanner returned nil")
	}
}

// TestCoopEmptyPlan covers the no-units edge case.
func TestCoopEmptyPlan(t *testing.T) {
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * 3,
		WorldHeight: 32 * 3,
	})
	planner := pathing.NewCoopPlanner(pathing.CoopConfig{})
	results := planner.BuildPlan(g, nil, coopLayer)
	if len(results) != 0 {
		t.Fatalf("empty plan returned %d results", len(results))
	}
}

// TestCoopHeapOrdering exercises the planner on many random small
// scenarios so the internal space-time heap is stressed under heavy
// equal-priority (tie) conditions. Every successful plan must remain
// collision-free; unschedulable units must report a defined status.
func TestCoopRandomizedStress(t *testing.T) {
	rng := rand.New(rand.NewSource(42))
	const side = 8
	layer := pathing.MakeGridLayer([8]uint8{1, 0})

	for iter := 0; iter < 200; iter++ {
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * side,
			WorldHeight: 32 * side,
		})
		// Sprinkle a few random walls.
		for w := 0; w < side; w++ {
			c := pathing.GridCoord{X: rng.Intn(side), Y: rng.Intn(side)}
			g.SetCellTile(c, 1)
		}

		units := make([]pathing.CoopUnit, 6)
		used := map[uint32]bool{}
		pickCell := func() pathing.GridCoord {
			for {
				c := pathing.GridCoord{X: rng.Intn(side), Y: rng.Intn(side)}
				if g.GetCellCost(c, layer) != 0 && !used[pathing.PackCoord(c)] {
					used[pathing.PackCoord(c)] = true
					return c
				}
			}
		}
		for i := range units {
			units[i] = pathing.CoopUnit{From: pickCell(), To: pickCell()}
		}

		planner := pathing.NewCoopPlanner(pathing.CoopConfig{
			NumCols:  side,
			NumRows:  side,
			MaxSteps: 24,
		})
		results := planner.BuildPlan(g, units, layer)

		if len(results) != len(units) {
			t.Fatalf("iter %d: got %d results, want %d", iter, len(results), len(units))
		}

		// Validate every reported status is a defined value and that all
		// successful plans are mutually conflict-free.
		okUnits := make([]pathing.CoopUnit, 0, len(units))
		okResults := make([]pathing.CoopPlanResult, 0, len(units))
		for i, r := range results {
			switch r.Status {
			case pathing.CoopOK,
				pathing.CoopStartConflict,
				pathing.CoopGoalOccupied,
				pathing.CoopNoPath,
				pathing.CoopHorizonExceeded,
				pathing.CoopSearchLimit:
			default:
				t.Fatalf("iter %d unit %d: undefined status %d", iter, i, r.Status)
			}
			if r.Status == pathing.CoopOK {
				okUnits = append(okUnits, units[i])
				okResults = append(okResults, r)
			}
		}
		validateCoopPlan(t, g, layer, okUnits, okResults)
	}
}
