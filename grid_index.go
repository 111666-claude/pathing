package pathing

import (
	"math"
)

// GridIndexConfig is a NewGridIndex() function parameter.
// See field comments for more details.
type GridIndexConfig struct {
	// ChunkSize is a side of a square map region (in cells) that is used
	// to partition the grid.
	// Bigger chunks make the index slower to build, but leave less work
	// for the graph search part of the queries.
	// If left unset (0), the default value of 8 is used.
	ChunkSize uint

	// Layer interprets the grid tile tags as traversal costs.
	// It plays the same role as the layer argument of the AStar.BuildPath()
	// method, so the index-built paths have the same costs as
	// the AStar-built ones.
	//
	// The index is built for this exact layer.
	// If the grid tile tags (or blocked bits) change, call Rebuild()
	// to make these changes take effect.
	Layer GridLayer
}

// GridIndex is a reusable partitioned navigation index built on top of a Grid.
// You must use NewGridIndex() function to obtain an instance of this type.
//
// Building a path with an AStar means scanning a significant part of the grid
// on every query, which gets expensive on big maps and long distances.
// GridIndex precomputes the passable entrances between the neighboring
// chunks (square map regions) along with the shortest intra-chunk
// connection costs, so a cross-map query only needs to:
//   - run a small local search inside the start and destination chunks
//   - run a graph search over the precomputed chunk entrances
//   - stitch the final path from the short intra-chunk segments
//
// The resulting paths and their total costs follow the exact same
// GridLayer cost rules as AStar.BuildPath().
//
// Unlike AStar, the index-built paths are not limited to gridPathMaxLen steps.
//
// Once created, you should re-use it to build paths.
// Do not throw the instance away after building the path once.
type GridIndex struct {
	g     *Grid
	layer GridLayer

	chunkSize    int
	numChunkCols int
	numChunkRows int

	// nodeCells maps an entrance node id to its grid coord.
	nodeCells []GridCoord

	// The entrance graph in a CSR form.
	edgeOffset []int32
	edgeTo     []int32
	edgeCost   []int32

	// A chunk -> its entrance nodes mapping in a CSR form.
	chunkNodeOffset []int32
	chunkNodes      []int32

	// Scratch memory reused between the queries.
	segOrigin GridCoord
	segCost   *coordMap
	segPath   *coordMap
	segHeap   *minheap[indexSegCoord]

	graphHeap *minheap[indexGraphCoord]
	graphGen  uint32
	gGen      []uint32
	gDist     []int32
	gPrev     []int32
	gGoalGen  []uint32
	gGoal     []int32

	// Per-query graph search parameters.
	qGoalNode    int32
	qVirtualBase int32
	qGoalCell    GridCoord

	startEdgeNode []int32
	startEdgeCost []int32

	// Virtual (per-query) graph nodes used when the path starts
	// from an impassable cell that sits on a chunk boundary.
	// There can be at most 4 of them, one per a neighbor cell.
	virtNum      int
	virtCells    [4]GridCoord
	virtEdgeNode [4][]int32
	virtEdgeCost [4][]int32

	pathNodes []int32
	segBuf    []Direction
	stepsBuf  []Direction

	// Used to produce AStar-compatible partial results.
	astar *AStar
}

// GridIndexPath is a GridIndex.BuildPath() method return value.
type GridIndexPath struct {
	// Steps is the sequence of move directions that leads
	// from the start coord to the Finish coord.
	//
	// The slice is owned by the GridIndex and will be overwritten
	// by the next BuildPath() call; copy it if you need to keep it around.
	Steps []Direction

	// Finish is where the constructed path ends.
	// For a complete path it's the destination coord;
	// for a partial path it's the coord the path was able to reach.
	Finish GridCoord

	// Cost is the total movement cost of the path, computed with
	// the same rules as AStar.BuildPath() does.
	Cost int

	// Whether this is a partial path result.
	// This happens if the destination can't be reached.
	Partial bool
}

type indexSegCoord struct {
	Coord GridCoord
	Cost  int32
}

type indexGraphCoord struct {
	Node int32
	Cost int32
}

// NewGridIndex creates a ready-to-use GridIndex object.
// See GridIndexConfig comment to learn more.
//
// The constructor builds the index right away;
// call Rebuild() after changing the grid contents.
func NewGridIndex(g *Grid, config GridIndexConfig) *GridIndex {
	chunkSize := int(config.ChunkSize)
	if chunkSize == 0 {
		chunkSize = 8
	}

	idx := &GridIndex{
		g:         g,
		layer:     config.Layer,
		chunkSize: chunkSize,

		segCost:   newCoordMap(chunkSize, chunkSize),
		segPath:   newCoordMap(chunkSize, chunkSize),
		segHeap:   newMinheap[indexSegCoord](32),
		graphHeap: newMinheap[indexGraphCoord](64),

		astar: NewAStar(AStarConfig{
			NumCols: uint(g.NumCols()),
			NumRows: uint(g.NumRows()),
		}),
	}
	idx.numChunkCols = (int(g.numCols) + chunkSize - 1) / chunkSize
	idx.numChunkRows = (int(g.numRows) + chunkSize - 1) / chunkSize

	idx.Rebuild()

	return idx
}

// Rebuild recomputes the index data using the current grid state.
// Call it after changing the grid tile tags or blocked bits
// to make these changes take effect.
func (idx *GridIndex) Rebuild() {
	g := idx.g
	cs := idx.chunkSize
	numCols := int(g.numCols)
	numRows := int(g.numRows)

	idx.nodeCells = idx.nodeCells[:0]
	nodeIDs := make(map[uint32]int32)
	type graphEdge struct{ from, to, cost int32 }
	edges := make([]graphEdge, 0, 256)

	addNode := func(c GridCoord) int32 {
		k := PackCoord(c)
		if id, ok := nodeIDs[k]; ok {
			return id
		}
		id := int32(len(idx.nodeCells))
		nodeIDs[k] = id
		idx.nodeCells = append(idx.nodeCells, c)
		return id
	}

	// Find the entrances: pairs of passable cells that sit on the opposite
	// sides of a chunk boundary. Crossing a boundary through such a pair
	// costs exactly as much as entering the destination cell.
	for bx := cs; bx < numCols; bx += cs {
		for y := 0; y < numRows; y++ {
			a := GridCoord{X: bx - 1, Y: y}
			b := GridCoord{X: bx, Y: y}
			costA := g.getCellCost(uint(a.X), uint(a.Y), idx.layer)
			costB := g.getCellCost(uint(b.X), uint(b.Y), idx.layer)
			if costA == 0 || costB == 0 {
				continue
			}
			na := addNode(a)
			nb := addNode(b)
			edges = append(edges, graphEdge{na, nb, int32(costB)})
			edges = append(edges, graphEdge{nb, na, int32(costA)})
		}
	}
	for by := cs; by < numRows; by += cs {
		for x := 0; x < numCols; x++ {
			a := GridCoord{X: x, Y: by - 1}
			b := GridCoord{X: x, Y: by}
			costA := g.getCellCost(uint(a.X), uint(a.Y), idx.layer)
			costB := g.getCellCost(uint(b.X), uint(b.Y), idx.layer)
			if costA == 0 || costB == 0 {
				continue
			}
			na := addNode(a)
			nb := addNode(b)
			edges = append(edges, graphEdge{na, nb, int32(costB)})
			edges = append(edges, graphEdge{nb, na, int32(costA)})
		}
	}

	numChunks := idx.numChunkCols * idx.numChunkRows
	chunkLists := make([][]int32, numChunks)
	for id, c := range idx.nodeCells {
		ch := idx.chunkIndexOf(c)
		chunkLists[ch] = append(chunkLists[ch], int32(id))
	}

	// Precompute the shortest intra-chunk connection costs
	// between every pair of the chunk entrances.
	for ch := 0; ch < numChunks; ch++ {
		nodes := chunkLists[ch]
		if len(nodes) < 2 {
			continue
		}
		for _, from := range nodes {
			idx.chunkDijkstra(ch, idx.nodeCells[from], false)
			for _, to := range nodes {
				if to == from {
					continue
				}
				d, ok := idx.segCost.Get(idx.segKey(idx.nodeCells[to]))
				if !ok {
					continue
				}
				edges = append(edges, graphEdge{from, to, int32(d)})
			}
		}
	}

	// Flatten the chunk -> nodes mapping.
	if cap(idx.chunkNodeOffset) < numChunks+1 {
		idx.chunkNodeOffset = make([]int32, numChunks+1)
	}
	idx.chunkNodeOffset = idx.chunkNodeOffset[:numChunks+1]
	idx.chunkNodes = idx.chunkNodes[:0]
	for ch := 0; ch < numChunks; ch++ {
		idx.chunkNodeOffset[ch] = int32(len(idx.chunkNodes))
		idx.chunkNodes = append(idx.chunkNodes, chunkLists[ch]...)
	}
	idx.chunkNodeOffset[numChunks] = int32(len(idx.chunkNodes))

	// Flatten the edges into a CSR form.
	numNodes := len(idx.nodeCells)
	if cap(idx.edgeOffset) < numNodes+1 {
		idx.edgeOffset = make([]int32, numNodes+1)
	}
	idx.edgeOffset = idx.edgeOffset[:numNodes+1]
	for i := range idx.edgeOffset {
		idx.edgeOffset[i] = 0
	}
	for _, e := range edges {
		idx.edgeOffset[e.from+1]++
	}
	for i := 1; i <= numNodes; i++ {
		idx.edgeOffset[i] += idx.edgeOffset[i-1]
	}
	if cap(idx.edgeTo) < len(edges) {
		idx.edgeTo = make([]int32, len(edges))
		idx.edgeCost = make([]int32, len(edges))
	}
	idx.edgeTo = idx.edgeTo[:len(edges)]
	idx.edgeCost = idx.edgeCost[:len(edges)]
	cursor := make([]int32, numNodes)
	copy(cursor, idx.edgeOffset[:numNodes])
	for _, e := range edges {
		pos := cursor[e.from]
		idx.edgeTo[pos] = e.to
		idx.edgeCost[pos] = e.cost
		cursor[e.from]++
	}

	// (Re)allocate the graph search scratch space.
	// +2 for the virtual start and goal nodes,
	// +4 for the per-query virtual nodes (see virtCells).
	n := numNodes + 2 + 4
	idx.gGen = make([]uint32, n)
	idx.gDist = make([]int32, n)
	idx.gPrev = make([]int32, n)
	idx.gGoalGen = make([]uint32, n)
	idx.gGoal = make([]int32, n)
	idx.graphGen = 0
}

// BuildPath attempts to find a path between the two coordinates
// using the precomputed chunk index.
//
// The returned path cost is identical to the one AStar.BuildPath()
// would compute for the same grid and layer, but the path itself
// may take a different (equally cheap) route.
//
// If the destination can't be reached, a partial result is returned,
// following the AStar.BuildPath() behavior.
func (idx *GridIndex) BuildPath(from, to GridCoord) GridIndexPath {
	var result GridIndexPath
	if from == to {
		result.Finish = to
		result.Steps = idx.stepsBuf[:0]
		return result
	}

	g := idx.g
	if uint(from.X) >= g.numCols || uint(from.Y) >= g.numRows ||
		uint(to.X) >= g.numCols || uint(to.Y) >= g.numRows ||
		g.getCellCost(uint(to.X), uint(to.Y), idx.layer) == 0 {
		return idx.partialPath(from, to)
	}

	fromChunk := idx.chunkIndexOf(from)
	toChunk := idx.chunkIndexOf(to)

	numNodes := int32(len(idx.nodeCells))
	startNode := numNodes
	goalNode := numNodes + 1
	virtualBase := numNodes + 2

	idx.nextGraphGen()
	idx.qGoalNode = goalNode
	idx.qVirtualBase = virtualBase
	idx.qGoalCell = to

	// The start node edges: the shortest costs from `from`
	// to every entrance of its chunk (plus a direct edge to `to`,
	// if it happens to share the chunk).
	idx.startEdgeNode = idx.startEdgeNode[:0]
	idx.startEdgeCost = idx.startEdgeCost[:0]
	idx.chunkDijkstra(fromChunk, from, false)
	directCost := int32(-1)
	if fromChunk == toChunk {
		if d, ok := idx.segCost.Get(idx.segKey(to)); ok {
			directCost = int32(d)
		}
	}
	for _, n := range idx.chunkNodesList(fromChunk) {
		if d, ok := idx.segCost.Get(idx.segKey(idx.nodeCells[n])); ok {
			idx.startEdgeNode = append(idx.startEdgeNode, n)
			idx.startEdgeCost = append(idx.startEdgeCost, int32(d))
		}
	}

	// If the start cell itself can't be traversed (e.g. it's marked
	// as blocked because a unit stands on it), the regular pathing
	// rules still allow leaving it for free (AStar does the same).
	// The chunk-confined search above can't cross a chunk boundary
	// from such a cell, so every passable cross-boundary neighbor
	// becomes a virtual graph node with its own set of edges.
	idx.virtNum = 0
	if g.getCellCost(uint(from.X), uint(from.Y), idx.layer) == 0 {
		for _, offset := range &neighborOffsets {
			next := from.Add(offset)
			if uint(next.X) >= g.numCols || uint(next.Y) >= g.numRows {
				continue
			}
			nextCost := g.getCellCost(uint(next.X), uint(next.Y), idx.layer)
			if nextCost == 0 {
				continue
			}
			nextChunk := idx.chunkIndexOf(next)
			if nextChunk == fromChunk {
				continue
			}
			v := idx.virtNum
			idx.virtNum++
			vnode := virtualBase + int32(v)
			idx.virtCells[v] = next
			idx.virtEdgeNode[v] = idx.virtEdgeNode[v][:0]
			idx.virtEdgeCost[v] = idx.virtEdgeCost[v][:0]
			idx.chunkDijkstra(nextChunk, next, false)
			for _, n := range idx.chunkNodesList(nextChunk) {
				if d, ok := idx.segCost.Get(idx.segKey(idx.nodeCells[n])); ok {
					idx.virtEdgeNode[v] = append(idx.virtEdgeNode[v], n)
					idx.virtEdgeCost[v] = append(idx.virtEdgeCost[v], int32(d))
				}
			}
			if nextChunk == toChunk {
				if d, ok := idx.segCost.Get(idx.segKey(to)); ok {
					idx.gGoalGen[vnode] = idx.graphGen
					idx.gGoal[vnode] = int32(d)
				}
			}
			idx.startEdgeNode = append(idx.startEdgeNode, vnode)
			idx.startEdgeCost = append(idx.startEdgeCost, int32(nextCost))
		}
	}

	// The goal node edges: the shortest costs from every entrance
	// of the destination chunk to `to`.
	// A reversed-cost search from `to` gives exactly these values.
	idx.chunkDijkstra(toChunk, to, true)
	for _, n := range idx.chunkNodesList(toChunk) {
		if d, ok := idx.segCost.Get(idx.segKey(idx.nodeCells[n])); ok {
			idx.gGoalGen[n] = idx.graphGen
			idx.gGoal[n] = int32(d)
		}
	}

	// Run a Dijkstra search over the entrance graph.
	idx.setGraphDist(startNode, 0, -1)
	heap := idx.graphHeap
	heap.Reset()
	heap.Push(0, indexGraphCoord{Node: startNode})
	found := false
	for !heap.IsEmpty() {
		current := heap.Pop()
		d, ok := idx.graphDist(current.Node)
		if !ok || d != current.Cost {
			continue // A stale heap entry
		}
		if current.Node == goalNode {
			found = true
			break
		}
		if current.Node == startNode {
			for i, n := range idx.startEdgeNode {
				idx.relaxGraph(n, current.Cost+idx.startEdgeCost[i], startNode)
			}
			if directCost >= 0 {
				idx.relaxGraph(goalNode, current.Cost+directCost, startNode)
			}
			continue
		}
		if current.Node >= virtualBase {
			v := current.Node - virtualBase
			for i, n := range idx.virtEdgeNode[v] {
				idx.relaxGraph(n, current.Cost+idx.virtEdgeCost[v][i], current.Node)
			}
		} else {
			for e := idx.edgeOffset[current.Node]; e < idx.edgeOffset[current.Node+1]; e++ {
				idx.relaxGraph(idx.edgeTo[e], current.Cost+idx.edgeCost[e], current.Node)
			}
		}
		if idx.gGoalGen[current.Node] == idx.graphGen {
			idx.relaxGraph(goalNode, current.Cost+idx.gGoal[current.Node], current.Node)
		}
	}

	if !found {
		return idx.partialPath(from, to)
	}

	// Collect the abstract path: a sequence of the entrance nodes
	// leading from the start chunk to the goal chunk.
	// (The virtual start/goal nodes are not a part of it.)
	idx.pathNodes = idx.pathNodes[:0]
	for n := idx.gPrev[goalNode]; n != startNode; n = idx.gPrev[n] {
		idx.pathNodes = append(idx.pathNodes, n)
	}

	// Turn the abstract path into the actual steps.
	// Every same-chunk hop is expanded into a real intra-chunk path,
	// every cross-chunk hop is a single step over the chunk boundary.
	cellOf := func(n int32) GridCoord {
		if n < virtualBase {
			return idx.nodeCells[n]
		}
		return idx.virtCells[n-virtualBase]
	}
	steps := idx.stepsBuf[:0]
	prevCell := from
	prevChunk := fromChunk
	for i := len(idx.pathNodes) - 1; i >= 0; i-- {
		cell := cellOf(idx.pathNodes[i])
		chunk := idx.chunkIndexOf(cell)
		if chunk == prevChunk {
			steps = idx.chunkSegmentSteps(chunk, prevCell, cell, steps)
		} else {
			steps = append(steps, directionBetween(prevCell, cell))
		}
		prevCell = cell
		prevChunk = chunk
	}
	if toChunk == prevChunk {
		steps = idx.chunkSegmentSteps(toChunk, prevCell, to, steps)
	} else {
		steps = append(steps, directionBetween(prevCell, to))
	}
	idx.stepsBuf = steps // Save the (possibly grown) capacity for later

	result.Steps = steps
	result.Finish = to
	result.Cost = int(idx.gDist[goalNode])
	return result
}

// partialPath builds an AStar-compatible partial result.
func (idx *GridIndex) partialPath(from, to GridCoord) GridIndexPath {
	r := idx.astar.BuildPath(idx.g, from, to, idx.layer)
	steps := idx.stepsBuf[:0]
	p := r.Steps
	for p.HasNext() {
		steps = append(steps, p.Next())
	}
	idx.stepsBuf = steps // Save the (possibly grown) capacity for later
	return GridIndexPath{
		Steps:   steps,
		Finish:  r.Finish,
		Cost:    r.Cost,
		Partial: true,
	}
}

// chunkDijkstra runs a Dijkstra search from the given coord,
// confined to the given chunk. The distances are left in idx.segCost
// and can be queried with idx.segKey().
//
// In the normal mode moving into a cell costs that cell's cost
// (the regular pathing rules). In the reversed mode moving out
// of a cell costs that cell's cost; the resulting distances match
// the normal-mode costs of travelling towards the search origin.
func (idx *GridIndex) chunkDijkstra(chunk int, from GridCoord, reversed bool) {
	x0, y0, w, h := idx.chunkRect(chunk)
	idx.segOrigin = GridCoord{X: x0, Y: y0}

	costmap := idx.segCost
	costmap.Reset()
	heap := idx.segHeap
	heap.Reset()

	localFrom := GridCoord{X: from.X - x0, Y: from.Y - y0}
	heap.Push(0, indexSegCoord{Coord: localFrom})
	for !heap.IsEmpty() {
		current := heap.Pop()
		k := costmap.packCoord(current.Coord)
		if costmap.Contains(k) {
			continue
		}
		costmap.Set(k, uint32(current.Cost))

		var currentCellCost uint8
		if reversed {
			currentCellCost = idx.g.getCellCost(uint(x0+current.Coord.X), uint(y0+current.Coord.Y), idx.layer)
			if currentCellCost == 0 {
				continue
			}
		}

		for _, offset := range &neighborOffsets {
			next := current.Coord.Add(offset)
			if uint(next.X) >= uint(w) || uint(next.Y) >= uint(h) {
				continue
			}
			var stepCost uint8
			if reversed {
				stepCost = currentCellCost
			} else {
				stepCost = idx.g.getCellCost(uint(x0+next.X), uint(y0+next.Y), idx.layer)
			}
			if stepCost == 0 {
				continue
			}
			nk := costmap.packCoord(next)
			if costmap.Contains(nk) {
				continue
			}
			heap.Push(int(current.Cost)+int(stepCost), indexSegCoord{
				Coord: next,
				Cost:  current.Cost + int32(stepCost),
			})
		}
	}
}

// chunkSegmentSteps builds an actual intra-chunk path between
// the two coords of the given chunk, appending the steps to out.
func (idx *GridIndex) chunkSegmentSteps(chunk int, from, to GridCoord, out []Direction) []Direction {
	x0, y0, w, h := idx.chunkRect(chunk)
	localFrom := GridCoord{X: from.X - x0, Y: from.Y - y0}
	localTo := GridCoord{X: to.X - x0, Y: to.Y - y0}

	costmap := idx.segCost
	costmap.Reset()
	pathmap := idx.segPath
	pathmap.Reset()
	heap := idx.segHeap
	heap.Reset()

	heap.Push(0, indexSegCoord{Coord: localFrom})
	for !heap.IsEmpty() {
		current := heap.Pop()
		k := costmap.packCoord(current.Coord)
		if cost, ok := costmap.Get(k); ok && int32(cost) < current.Cost {
			continue // A stale heap entry
		}
		if current.Coord == localTo {
			break
		}
		for dir, offset := range &neighborOffsets {
			next := current.Coord.Add(offset)
			if uint(next.X) >= uint(w) || uint(next.Y) >= uint(h) {
				continue
			}
			cellCost := idx.g.getCellCost(uint(x0+next.X), uint(y0+next.Y), idx.layer)
			if cellCost == 0 {
				continue
			}
			newCost := current.Cost + int32(cellCost)
			nk := costmap.packCoord(next)
			if cost, ok := costmap.Get(nk); ok && int32(cost) <= newCost {
				continue
			}
			costmap.Set(nk, uint32(newCost))
			pathmap.Set(nk, uint32(dir))
			heap.Push(int(newCost), indexSegCoord{Coord: next, Cost: newCost})
		}
	}

	// Walk the path backwards, then append it in the reverse order.
	seg := idx.segBuf[:0]
	pos := localTo
	limit := w*h + 1 // A safety net; the loop should never hit it
	for pos != localFrom && limit != 0 {
		d, _ := pathmap.Get(pathmap.packCoord(pos))
		seg = append(seg, Direction(d))
		pos = pos.reversedMove(Direction(d))
		limit--
	}
	idx.segBuf = seg // Save the (possibly grown) capacity for later
	for i := len(seg) - 1; i >= 0; i-- {
		out = append(out, seg[i])
	}
	return out
}

func (idx *GridIndex) segKey(c GridCoord) uint {
	return idx.segCost.packCoord(c.Sub(idx.segOrigin))
}

func (idx *GridIndex) chunkIndexOf(c GridCoord) int {
	return (c.Y/idx.chunkSize)*idx.numChunkCols + c.X/idx.chunkSize
}

func (idx *GridIndex) chunkRect(chunk int) (x0, y0, w, h int) {
	cy := chunk / idx.numChunkCols
	cx := chunk - cy*idx.numChunkCols
	x0 = cx * idx.chunkSize
	y0 = cy * idx.chunkSize
	w = idx.chunkSize
	if max := int(idx.g.numCols) - x0; max < w {
		w = max
	}
	h = idx.chunkSize
	if max := int(idx.g.numRows) - y0; max < h {
		h = max
	}
	return x0, y0, w, h
}

func (idx *GridIndex) chunkNodesList(chunk int) []int32 {
	return idx.chunkNodes[idx.chunkNodeOffset[chunk]:idx.chunkNodeOffset[chunk+1]]
}

func (idx *GridIndex) nextGraphGen() {
	if idx.graphGen == math.MaxUint32 {
		// For most users, this will never happen.
		// But to be safe, we need to handle this correctly.
		for i := range idx.gGen {
			idx.gGen[i] = 0
		}
		for i := range idx.gGoalGen {
			idx.gGoalGen[i] = 0
		}
		idx.graphGen = 1
	} else {
		idx.graphGen++
	}
}

func (idx *GridIndex) graphDist(n int32) (int32, bool) {
	if idx.gGen[n] == idx.graphGen {
		return idx.gDist[n], true
	}
	return 0, false
}

func (idx *GridIndex) setGraphDist(n int32, cost, prev int32) {
	idx.gGen[n] = idx.graphGen
	idx.gDist[n] = cost
	idx.gPrev[n] = prev
}

func (idx *GridIndex) relaxGraph(n int32, cost, prev int32) {
	if d, ok := idx.graphDist(n); ok && d <= cost {
		return
	}
	idx.setGraphDist(n, cost, prev)
	// The heuristic is a Manhattan distance to the goal; it's admissible
	// (and consistent) since entering any cell costs at least 1 point.
	var h int
	switch {
	case n == idx.qGoalNode:
		h = 0
	case n < idx.qVirtualBase:
		h = idx.nodeCells[n].Dist(idx.qGoalCell)
	default:
		h = idx.virtCells[n-idx.qVirtualBase].Dist(idx.qGoalCell)
	}
	idx.graphHeap.Push(int(cost)+h, indexGraphCoord{Node: n, Cost: cost})
}

func directionBetween(a, b GridCoord) Direction {
	switch {
	case b.X > a.X:
		return DirRight
	case b.X < a.X:
		return DirLeft
	case b.Y > a.Y:
		return DirDown
	default:
		return DirUp
	}
}
