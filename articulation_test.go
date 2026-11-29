package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

// parseArticulationGrid builds a grid from an ASCII map.
//
// Markers:
//
//	'#' or 'x' - impassable cell (tile tag 0)
//	'.' - passable cell (tile tag 1)
//	'b' - passable tile with the blocked bit set (passable only via a blocked-aware layer)
//	'~' - tile tag 0 with the blocked bit set (always impassable)
func parseArticulationGrid(tb testing.TB, rows []string) *pathing.Grid {
	tb.Helper()

	numRows := len(rows)
	numCols := len(rows[0])
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})

	for y, row := range rows {
		for x, marker := range row {
			cell := pathing.GridCoord{X: x, Y: y}
			switch marker {
			case '#', 'x':
				// Leave the default tile tag 0: impassable for every layer.
			case '.':
				g.SetCellTile(cell, 1)
			case 'b':
				g.SetCellTile(cell, 1)
				g.SetCellIsBlocked(cell, true)
			case '~':
				g.SetCellIsBlocked(cell, true)
			default:
				tb.Fatalf("unexpected map marker %q at (%d,%d)", marker, x, y)
			}
		}
	}

	return g
}

var articulationTestLayer = pathing.MakeGridLayer([8]uint8{1: 1})

var blockedAwareLayer = pathing.MakeGridLayerWithBlocked(
	[8]uint8{1: 1}, // normal tiles: tag 1 is passable
	[8]uint8{1: 1}, // blocked tiles: tag 1 is still passable
)

// bruteForceArticulation is a reference implementation that removes every
// passable cell in turn and counts connected components with a flood fill.
// It returns articulation points as (packed coord -> region id) pairs,
// computed independently from the production code.
func bruteForceArticulation(g *pathing.Grid, l pathing.GridLayer) map[uint32]int {
	numCols := g.NumCols()
	numRows := g.NumRows()

	articulations := make(map[uint32]int)
	if numCols == 0 || numRows == 0 {
		return articulations
	}

	passable := make([]bool, numCols*numRows)
	baselineRegion := make([]int, numCols*numRows)
	for y := 0; y < numRows; y++ {
		for x := 0; x < numCols; x++ {
			c := pathing.GridCoord{X: x, Y: y}
			if g.GetCellCost(c, l) != 0 {
				passable[y*numCols+x] = true
			}
		}
	}

	flood := func(skip int) (int, []int) {
		marks := make([]int, numCols*numRows)
		for i := range marks {
			marks[i] = -1
		}
		components := 0
		for start := 0; start < len(marks); start++ {
			if !passable[start] || start == skip || marks[start] != -1 {
				continue
			}
			marks[start] = components
			queue := []int{start}
			for len(queue) != 0 {
				u := queue[0]
				queue = queue[1:]
				ux := u % numCols
				uy := u / numCols
				neighbors := [4][2]int{
					{ux + 1, uy},
					{ux - 1, uy},
					{ux, uy + 1},
					{ux, uy - 1},
				}
				for _, n := range neighbors {
					nx, ny := n[0], n[1]
					if nx < 0 || ny < 0 || nx >= numCols || ny >= numRows {
						continue
					}
					v := ny*numCols + nx
					if !passable[v] || v == skip || marks[v] != -1 {
						continue
					}
					marks[v] = components
					queue = append(queue, v)
				}
			}
			components++
		}
		return components, marks
	}

	baselineCount, baselineMarks := flood(-1)
	for i := range passable {
		baselineRegion[i] = baselineMarks[i]
	}

	for i := range passable {
		if !passable[i] {
			continue
		}
		count, _ := flood(i)
		if count > baselineCount {
			c := pathing.GridCoord{X: i % numCols, Y: i / numCols}
			articulations[pathing.PackCoord(c)] = baselineRegion[i]
		}
	}
	return articulations
}

func assertMatchesBruteForce(t *testing.T, g *pathing.Grid, l pathing.GridLayer) []pathing.ArticulationPoint {
	t.Helper()

	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	got := finder.FindArticulationPoints(g, l)
	want := bruteForceArticulation(g, l)

	if len(got) != len(want) {
		t.Fatalf("articulation count mismatch: have %d points %+v, want %d points", len(got), got, len(want))
	}

	// The result must be stably sorted in row-major (Y, then X) order.
	for i := 1; i < len(got); i++ {
		prev := got[i-1].Coord
		cur := got[i].Coord
		if cur.Y < prev.Y || (cur.Y == prev.Y && cur.X <= prev.X) {
			t.Fatalf("result is not sorted in row-major order at index %d: %+v after %+v", i, cur, prev)
		}
	}

	for _, point := range got {
		wantRegion, ok := want[pathing.PackCoord(point.Coord)]
		if !ok {
			t.Fatalf("cell %+v reported as articulation point, brute force disagrees", point.Coord)
		}
		if point.Region != wantRegion {
			t.Fatalf("cell %+v region mismatch: have %d, want %d", point.Coord, point.Region, wantRegion)
		}
	}

	return got
}

func TestArticulationEmptyAndDegenerate(t *testing.T) {
	// Zero-area maps (zero width, zero height, both) must not panic
	// and must report no cut cells.
	for _, config := range []pathing.GridConfig{
		{WorldWidth: 0, WorldHeight: 0},
		{WorldWidth: 32, WorldHeight: 0},
		{WorldWidth: 0, WorldHeight: 32},
	} {
		g := pathing.NewGrid(config)
		finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{})
		if points := finder.FindArticulationPoints(g, articulationTestLayer); len(points) != 0 {
			t.Fatalf("zero-area grid %+x yielded points: %+v", config, points)
		}
	}

	// A fully blocked 3x3 map has no passable vertices.
	g := parseArticulationGrid(t, []string{
		"###",
		"###",
		"###",
	})
	assertMatchesBruteForce(t, g, articulationTestLayer)

	// A single passable cell and a two-cell edge have no cut cell:
	// removing the only/one vertex cannot increase the component count.
	g = parseArticulationGrid(t, []string{"#."})
	assertMatchesBruteForce(t, g, articulationTestLayer)
	g = parseArticulationGrid(t, []string{"..."})
	assertMatchesBruteForce(t, g, articulationTestLayer)
}

func TestArticulationStraightCorridor(t *testing.T) {
	// Hand-computed sample: a three-cell straight corridor.
	//
	//   (0,0) - (1,0) - (2,0)
	//
	// Only the middle cell (1,0) is a cut cell; the two end cells
	// are leaves whose removal does not split anything.
	g := parseArticulationGrid(t, []string{"..."})
	got := assertMatchesBruteForce(t, g, articulationTestLayer)

	if len(got) != 1 {
		t.Fatalf("3-cell corridor: want exactly 1 articulation point, have %+v", got)
	}
	if got[0].Coord != (pathing.GridCoord{X: 1, Y: 0}) {
		t.Fatalf("3-cell corridor: want cut at {1,0}, have %+v", got[0].Coord)
	}
	if got[0].Region != 0 {
		t.Fatalf("3-cell corridor: want region 0, have %d", got[0].Region)
	}

	// A longer corridor: every inner cell is an articulation point,
	// the two end cells are not.
	g = parseArticulationGrid(t, []string{"....."})
	got = assertMatchesBruteForce(t, g, articulationTestLayer)
	wantCoords := []pathing.GridCoord{
		{X: 1, Y: 0},
		{X: 2, Y: 0},
		{X: 3, Y: 0},
	}
	if len(got) != len(wantCoords) {
		t.Fatalf("5-cell corridor: want %d cut cells, have %+v", len(wantCoords), got)
	}
	for i, want := range wantCoords {
		if got[i].Coord != want {
			t.Fatalf("5-cell corridor point %d: want %+v, have %+v", i, want, got[i].Coord)
		}
	}
}

func TestArticulationRingHasNoCuts(t *testing.T) {
	// Hand-computed sample: a 3x3 ring corridor.
	//
	//   . . .
	//   . # .   <- the center is blocked; every passable cell sits
	//   . . .      on a cycle, so removing any one of them leaves the
	//              remaining 7 cells connected. No cut cells.
	g := parseArticulationGrid(t, []string{
		"...",
		".#.",
		"...",
	})
	got := assertMatchesBruteForce(t, g, articulationTestLayer)
	if len(got) != 0 {
		t.Fatalf("3x3 ring must have no articulation points, have %+v", got)
	}

	// A fully solid 3x3 square contains cycles everywhere as well.
	g = parseArticulationGrid(t, []string{
		"...",
		"...",
		"...",
	})
	got = assertMatchesBruteForce(t, g, articulationTestLayer)
	if len(got) != 0 {
		t.Fatalf("solid 3x3 square must have no articulation points, have %+v", got)
	}
}

func TestArticulationDisconnectedMap(t *testing.T) {
	// Two disconnected components.
	//
	// Region 0 (top-left): a 3-cell corridor, its middle cell (1,0) is the cut.
	// Region 1 (right): a U-shaped corridor ".../.#./..." whose five
	// non-leaf cells are all cut cells of that tree-shaped component.
	//
	// Region ids follow the row-major discovery order.
	g := parseArticulationGrid(t, []string{
		"...#...",
		"###.#.#",
		"###...#",
	})
	got := assertMatchesBruteForce(t, g, articulationTestLayer)

	want := []pathing.ArticulationPoint{
		{Coord: pathing.GridCoord{X: 1, Y: 0}, Region: 0},
		{Coord: pathing.GridCoord{X: 5, Y: 0}, Region: 1},
		{Coord: pathing.GridCoord{X: 5, Y: 1}, Region: 1},
		{Coord: pathing.GridCoord{X: 3, Y: 2}, Region: 1},
		{Coord: pathing.GridCoord{X: 4, Y: 2}, Region: 1},
		{Coord: pathing.GridCoord{X: 5, Y: 2}, Region: 1},
	}
	if len(got) != len(want) {
		t.Fatalf("disconnected map: want %d articulation points, have %+v", len(want), got)
	}
	for i := range want {
		if got[i] != want[i] {
			t.Fatalf("disconnected map point %d: want %+v, have %+v", i, want[i], got[i])
		}
	}
}

func TestArticulationBlockedBits(t *testing.T) {
	// 'b' cells carry the blocked bit. With the default layer they are
	// impassable; with the blocked-aware layer they are passable.
	rows := []string{
		".b.",
		"b#b",
		".b.",
	}

	// Default layer: only the four corners are passable and none of them
	// is adjacent to another - zero components of size > 1, no cut cells.
	g := parseArticulationGrid(t, rows)
	got := assertMatchesBruteForce(t, g, articulationTestLayer)
	if len(got) != 0 {
		t.Fatalf("blocked ring with default layer: want no cut cells, have %+v", got)
	}

	// Blocked-aware layer: the ring opens up and the cycle has no cut cells.
	got = assertMatchesBruteForce(t, g, blockedAwareLayer)
	if len(got) != 0 {
		t.Fatalf("blocked-aware ring: want no cut cells, have %+v", got)
	}

	// A blocked bit on the bridge itself must make it impassable:
	// the corridor splits into two isolated end cells, no cut cells.
	g = parseArticulationGrid(t, []string{".b."})
	got = assertMatchesBruteForce(t, g, articulationTestLayer)
	if len(got) != 0 {
		t.Fatalf("blocked bridge: want no cut cells, have %+v", got)
	}

	// And the same map under the blocked-aware layer keeps the bridge cut.
	got = assertMatchesBruteForce(t, g, blockedAwareLayer)
	if len(got) != 1 || got[0].Coord != (pathing.GridCoord{X: 1, Y: 0}) {
		t.Fatalf("blocked-aware bridge: want single cut at {1,0}, have %+v", got)
	}
}

func TestArticulationBridgeBreak(t *testing.T) {
	// The motivating failure mode: two ring rooms that meet at exactly
	// one shared cell (a figure-eight topology). The shared cell is the
	// ONLY articulation point of the map: both rooms are cycles, so every
	// other cell has an alternate route around its own room. Blocking
	// the shared cell disconnects the right room (and anything spawned
	// there) from the left room.
	//
	// Layout (7x7), B is the shared bridge cell (3,3):
	//
	//   . . . . . . .
	//   . # # . # # .
	//   . # # . # # .
	//   . . . B . . .      <- only B connects the two ring perimeters
	//   . # # . # # .
	//   . # # . # # .
	//   . . . . . . .
	//
	// The left ring is the perimeter of rows/cols 1..3 and the right
	// ring is the perimeter of rows/cols 3..5; they share exactly B.
	// Hand-checked: deleting any cell other than B leaves one component;
	// deleting B leaves two (the two room perimeters).
	g := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * 7, WorldHeight: 32 * 7})
	passable := func(cells ...pathing.GridCoord) {
		for _, c := range cells {
			g.SetCellTile(c, 1)
		}
	}
	ring := func(originX, originY int) {
		// Perimeter of a 3x3 box whose bottom-right corner is the shared B.
		for d := 0; d < 3; d++ {
			passable(pathing.GridCoord{X: originX + d, Y: originY})     // top row
			passable(pathing.GridCoord{X: originX + d, Y: originY + 2}) // bottom row
			passable(pathing.GridCoord{X: originX, Y: originY + d})     // left col
			passable(pathing.GridCoord{X: originX + 2, Y: originY + d}) // right col
		}
	}
	// Left ring occupies columns/rows 1..3; B is its (3,3) corner.
	ring(1, 1)
	// Right ring occupies columns/rows 3..5; B is its (3,3) corner.
	ring(3, 3)

	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	got := finder.FindArticulationPoints(g, articulationTestLayer)

	wantCuts := []pathing.GridCoord{
		{X: 3, Y: 3},
	}
	if len(got) != len(wantCuts) {
		t.Fatalf("bridge map: want %d articulation point, have %+v", len(wantCuts), got)
	}
	for i, want := range wantCuts {
		if got[i].Coord != want {
			t.Fatalf("bridge map cut %d: want %+v, have %+v", i, want, got[i].Coord)
		}
		if got[i].Region != 0 {
			t.Fatalf("bridge map cut %d: want region 0, have %d", i, got[i].Region)
		}
	}

	// Counter-example: actually block the bridge cell. The map falls
	// apart into two disconnected components, and a pair-wise path query
	// from the spawn to the right room fails. The audit check must have
	// flagged this cell before the blockage happened.
	blocked := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(g.NumCols()),
		WorldHeight: 32 * uint(g.NumRows()),
	})
	for y := 0; y < blocked.NumRows(); y++ {
		for x := 0; x < blocked.NumCols(); x++ {
			c := pathing.GridCoord{X: x, Y: y}
			if g.GetCellCost(c, articulationTestLayer) != 0 {
				blocked.SetCellTile(c, 1)
			}
		}
	}
	bridge := pathing.GridCoord{X: 3, Y: 3}
	blocked.SetCellTile(bridge, 0)

	bfs := pathing.NewGreedyBFS(pathing.GreedyBFSConfig{
		NumCols: uint(blocked.NumCols()),
		NumRows: uint(blocked.NumRows()),
	})
	spawn := pathing.GridCoord{X: 1, Y: 2}
	rightRoom := pathing.GridCoord{X: 4, Y: 4}
	result := bfs.BuildPath(blocked, spawn, rightRoom, articulationTestLayer)
	if result.Finish == rightRoom {
		t.Fatal("path to the right room still exists after the bridge was blocked")
	}
	if !result.Partial {
		t.Fatal("expected a partial (failed) path result after the bridge break")
	}

	// On the broken map the former bridge is no longer a vertex at all.
	// The two ring perimeters open up into simple paths whose inner cells
	// become articulation points of their own remnant - but the bridge
	// cell itself must have disappeared from the audit output, proving
	// the warning identified the exact cell whose removal disconnects
	// the spawn from the right room.
	gotAfter := finder.FindArticulationPoints(blocked, articulationTestLayer)
	for _, point := range gotAfter {
		if point.Coord == bridge {
			t.Fatalf("blocked bridge cell %+v must not appear in the audit output", bridge)
		}
	}
	if len(gotAfter) == 0 {
		t.Fatal("broken bridge map: expected the opened ring paths to expose new cut cells")
	}
	// The remnants are now two separate regions.
	regions := map[int]bool{}
	for _, point := range gotAfter {
		regions[point.Region] = true
	}
	if len(regions) != 2 {
		t.Fatalf("broken bridge map: want 2 regions in the audit output, have %d", len(regions))
	}

	// And the brute-force oracle independently confirms both maps.
	assertMatchesBruteForce(t, g, articulationTestLayer)
	assertMatchesBruteForce(t, blocked, articulationTestLayer)
}

func TestArticulationDoesNotModifyGrid(t *testing.T) {
	rows := []string{
		"...",
		".#.",
		"...",
	}
	g := parseArticulationGrid(t, rows)

	snapshot := make([]byte, 0, g.NumCols()*g.NumRows())
	for y := 0; y < g.NumRows(); y++ {
		for x := 0; x < g.NumCols(); x++ {
			c := pathing.GridCoord{X: x, Y: y}
			tag, isBlocked := g.GetCellTile2(c)
			snapshot = append(snapshot, tag)
			if isBlocked {
				snapshot[len(snapshot)-1] |= 0b1000
			}
		}
	}

	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
	for i := 0; i < 3; i++ {
		_ = finder.FindArticulationPoints(g, articulationTestLayer)
	}

	idx := 0
	for y := 0; y < g.NumRows(); y++ {
		for x := 0; x < g.NumCols(); x++ {
			c := pathing.GridCoord{X: x, Y: y}
			tag, isBlocked := g.GetCellTile2(c)
			want := snapshot[idx]
			idx++
			if tag != want&0b0111 || isBlocked != (want&0b1000 != 0) {
				t.Fatalf("grid cell %+v changed after FindArticulationPoints", c)
			}
		}
	}
}

func TestArticulationRepeatedRuns(t *testing.T) {
	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{})

	// Run the same check repeatedly: results must be identical every time.
	corridor := parseArticulationGrid(t, []string{"..."})
	var first []pathing.ArticulationPoint
	for i := 0; i < 5; i++ {
		got := finder.FindArticulationPoints(corridor, articulationTestLayer)
		if i == 0 {
			first = append([]pathing.ArticulationPoint(nil), got...)
			continue
		}
		if len(got) != len(first) {
			t.Fatalf("run %d: result length changed", i)
		}
		for j := range got {
			if got[j] != first[j] {
				t.Fatalf("run %d: point %d changed from %+v to %+v", i, j, first[j], got[j])
			}
		}
	}

	// Reuse the same finder on a different, larger map: it must still
	// agree with the brute-force reference.
	ring := parseArticulationGrid(t, []string{
		".....",
		"...#.",
		"#....",
		".#...",
		".....",
	})
	assertMatchesBruteForce(t, ring, articulationTestLayer)
}

func TestArticulationRandomized(t *testing.T) {
	// Deterministic fuzzing: generate many random small maps (including
	// thin, disconnected and nearly-closed ones) and require the finder
	// to match the independent brute-force oracle on every one of them.
	rng := rand.New(rand.NewSource(20261130))
	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{})

	for iter := 0; iter < 400; iter++ {
		numCols := rng.Intn(8)
		numRows := rng.Intn(8)
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * uint(numCols),
			WorldHeight: 32 * uint(numRows),
		})

		useBlockedLayer := iter%3 == 0
		for y := 0; y < numRows; y++ {
			for x := 0; x < numCols; x++ {
				cell := pathing.GridCoord{X: x, Y: y}
				switch rng.Intn(4) {
				case 0:
					// Impassable tag-0 cell.
				case 1:
					g.SetCellTile(cell, 1)
					if useBlockedLayer {
						g.SetCellIsBlocked(cell, true)
					}
				default:
					g.SetCellTile(cell, 1)
				}
			}
		}

		layer := articulationTestLayer
		if useBlockedLayer {
			layer = blockedAwareLayer
		}
		got := finder.FindArticulationPoints(g, layer)
		want := bruteForceArticulation(g, layer)
		if len(got) != len(want) {
			t.Fatalf("iter %d (%dx%d, blocked=%v): count mismatch, have %+v, want %d points",
				iter, numCols, numRows, useBlockedLayer, got, len(want))
		}
		for _, point := range got {
			wantRegion, ok := want[pathing.PackCoord(point.Coord)]
			if !ok {
				t.Fatalf("iter %d: cell %+v flagged, brute force disagrees", iter, point.Coord)
			}
			if point.Region != wantRegion {
				t.Fatalf("iter %d: cell %+v region have %d, want %d",
					iter, point.Coord, point.Region, wantRegion)
			}
		}
	}
}

func TestArticulationLargeMap(t *testing.T) {
	// A 120x120 open map with several wall strips: large enough to exceed
	// the default gridMapSide-based hint of a zero-config finder and to
	// make a recursive DFS risky, while staying cross-checkable.
	const size = 120
	rows := make([]string, size)
	for y := range rows {
		row := make([]byte, size)
		for x := range row {
			row[x] = '.'
		}
		// Vertical wall strips with a single gate each.
		if y%30 == 15 {
			for x := 0; x < size; x++ {
				if x != size/2 {
					row[x] = '#'
				}
			}
		}
		rows[y] = string(row)
	}
	g := parseArticulationGrid(t, rows)

	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{})
	got := finder.FindArticulationPoints(g, articulationTestLayer)

	// Every wall strip is crossed by a single 3-cell vertical passage
	// column (x = size/2 at y-1, y, y+1). All three cells of each narrow
	// neck are articulation points: the gate itself and the two cells
	// directly above and below it. 4 strips * 3 neck cells = 12 points.
	if len(got) != 12 {
		t.Fatalf("large map: want 12 neck articulation points, have %d: %+v", len(got), got)
	}
	gateRows := []int{15, 45, 75, 105}
	wantIndex := 0
	for _, gateY := range gateRows {
		for _, dy := range []int{-1, 0, 1} {
			point := got[wantIndex]
			wantIndex++
			if point.Coord.X != size/2 || point.Coord.Y != gateY+dy {
				t.Fatalf("large map point %d: want {%d,%d}, have %+v",
					wantIndex-1, size/2, gateY+dy, point)
			}
			if point.Region != 0 {
				t.Fatalf("large map point %d: want region 0, have %d", wantIndex-1, point.Region)
			}
		}
	}

	// Cross-check the whole map against the brute-force oracle as well.
	assertMatchesBruteForce(t, g, articulationTestLayer)

	// A fully solid large map has no cut cells.
	solidRows := make([]string, size)
	for y := range solidRows {
		row := make([]byte, size)
		for x := range row {
			row[x] = '.'
		}
		solidRows[y] = string(row)
	}
	solid := parseArticulationGrid(t, solidRows)
	if points := finder.FindArticulationPoints(solid, articulationTestLayer); len(points) != 0 {
		t.Fatalf("solid large map: want no cut cells, have %+v", points)
	}
}

func TestArticulationEdgeCells(t *testing.T) {
	// An L-shaped corridor along the grid edges. Its corner cell sits on
	// the map border and is still detected as a cut cell; the two leaf
	// endpoints (including the (0,0) corner leaf) are not cuts.
	g := parseArticulationGrid(t, []string{
		"...#",
		"##.#",
		"##.#",
		"####",
	})
	got := assertMatchesBruteForce(t, g, articulationTestLayer)
	want := []pathing.GridCoord{
		{X: 1, Y: 0},
		{X: 2, Y: 0},
		{X: 2, Y: 1},
	}
	if len(got) != len(want) {
		t.Fatalf("L corridor: want %d cut cells, have %+v", len(want), got)
	}
	for i, c := range want {
		if got[i].Coord != c {
			t.Fatalf("L corridor point %d: want %+v, have %+v", i, c, got[i].Coord)
		}
		if got[i].Region != 0 {
			t.Fatalf("L corridor point %d: want region 0, have %d", i, got[i].Region)
		}
	}
}

func BenchmarkArticulationFinder(b *testing.B) {
	const size = 120
	rows := make([]string, size)
	for y := range rows {
		row := make([]byte, size)
		for x := range row {
			row[x] = '.'
		}
		if y%30 == 15 {
			for x := 0; x < size; x++ {
				if x != size/2 {
					row[x] = '#'
				}
			}
		}
		rows[y] = string(row)
	}
	g := parseArticulationGrid(b, rows)
	finder := pathing.NewArticulationFinder(pathing.ArticulationFinderConfig{
		NumCols: size,
		NumRows: size,
	})
	layer := articulationTestLayer

	b.ReportAllocs()
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		if points := finder.FindArticulationPoints(g, layer); len(points) != 12 {
			b.Fatalf("want 12 articulation points, have %d", len(points))
		}
	}
}
