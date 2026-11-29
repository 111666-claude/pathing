package pathing

import (
	"testing"
)

func TestFlowFieldResizeReleasesMemory(t *testing.T) {
	f := NewFlowField(FlowFieldConfig{})

	big := NewGrid(GridConfig{
		WorldWidth:  64 * 32,
		WorldHeight: 64 * 32,
	})
	l := MakeGridLayer([8]uint8{1})
	if !f.Build(big, GridCoord{X: 10, Y: 10}, l) {
		t.Fatalf("Build failed for a big grid")
	}
	if want := 64 * 64; len(f.costs) != want || len(f.dirs) != want {
		t.Fatalf("big grid field sizes: costs=%d dirs=%d, want %d",
			len(f.costs), len(f.dirs), want)
	}

	small := NewGrid(GridConfig{
		WorldWidth:  2 * 32,
		WorldHeight: 2 * 32,
	})
	if !f.Build(small, GridCoord{X: 0}, l) {
		t.Fatalf("Build failed for a small grid")
	}
	if want := 4; len(f.costs) != want || len(f.dirs) != want {
		t.Fatalf("small grid field sizes: costs=%d dirs=%d, want %d",
			len(f.costs), len(f.dirs), want)
	}
	if cap(f.costs) > 2*4+1024 {
		t.Fatalf("costs backing array was not released: cap=%d", cap(f.costs))
	}
	if cap(f.dirs) > 2*4+1024 {
		t.Fatalf("dirs backing array was not released: cap=%d", cap(f.dirs))
	}

	// The same-size rebuild must not allocate, though.
	allocs := testing.AllocsPerRun(10, func() {
		f.Build(small, GridCoord{X: 0}, l)
	})
	if allocs > 5 {
		// Some allocations come from the frontier growth on the first
		// runs; the point is that the field storage itself is not
		// re-allocated on every rebuild.
		t.Fatalf("too many allocations per rebuild: %v", allocs)
	}
}
