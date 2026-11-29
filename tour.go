package pathing

const (
	// tourDefaultMaxCheckpoints is the default checkpoint limit
	// for a TourPlanner. It keeps the exact optimization affordable.
	tourDefaultMaxCheckpoints = 10

	// tourMaxCheckpointsLimit is the hard upper bound for the
	// configured checkpoint limit. The tour planner uses an
	// exponential (but bounded) dynamic programming solver,
	// so we never allow more checkpoints than this.
	tourMaxCheckpointsLimit = 12

	// tourUnreachableCost marks a pair of nodes that can't be
	// connected by a single AStar path (either because of the
	// blocked cells or because of the AStar path length limit).
	tourUnreachableCost = 1 << 30
)

// TourStatus is a BuildTour() outcome.
type TourStatus int

const (
	// TourOK means a complete round trip was constructed.
	TourOK TourStatus = iota

	// TourInvalidStart means the camp cell is outside the grid
	// bounds or is blocked according to the layer.
	TourInvalidStart

	// TourTooManyCheckpoints means the number of unique checkpoints
	// exceeds the configured limit. Duplicate checkpoints don't count
	// towards the limit.
	TourTooManyCheckpoints

	// TourUnreachable means some checkpoint can't be connected to the
	// camp (or a complete tour can't be assembled within the path
	// finder's per-segment length limit).
	TourUnreachable
)

// String returns a human-readable status name.
func (s TourStatus) String() string {
	switch s {
	case TourOK:
		return "ok"
	case TourInvalidStart:
		return "invalid start"
	case TourTooManyCheckpoints:
		return "too many checkpoints"
	case TourUnreachable:
		return "unreachable"
	default:
		return "unknown"
	}
}

// TourConfig is a NewTourPlanner() function parameter.
type TourConfig struct {
	// NumCols and NumRows are size hints for the internal AStar.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy
	// to initialize these.
	NumCols uint
	NumRows uint

	// MaxCheckpoints limits the number of unique checkpoints a single
	// tour can visit. Zero selects the default (10). The value is
	// clamped to a safe upper bound (12).
	MaxCheckpoints int
}

// TourResult is a BuildTour() method return value.
type TourResult struct {
	// Status reports whether the tour was constructed and why not otherwise.
	Status TourStatus

	// Path is the complete cell-by-cell route. It starts at the camp,
	// visits every checkpoint, and ends at the camp again.
	//
	// For a tour with no checkpoints the path is empty (there are no steps).
	// The path is not limited to a single GridPath capacity, so a long
	// tour is represented fully.
	//
	// Adjacent path cells are always neighbors on the grid.
	// The camp cell itself is not counted as a movement cost;
	// every other cell entry is counted with its GridLayer cost.
	Path []GridCoord

	// Order is the formal checkpoint visit order chosen by the planner.
	// It contains every unique checkpoint exactly once.
	// The Path is built as a concatenation of the shortest paths between
	// the consecutive Order cells (camp -> Order[0] -> ... -> Order[n-1] -> camp).
	Order []GridCoord

	// Visited is the order in which the Path encounters the checkpoints
	// for the first time. It's usually equal to Order, but a shortest path
	// to a formally-later checkpoint may pass through another checkpoint,
	// making that incidental visit happen first. Such a checkpoint is still
	// considered visited, so it's not visited twice or counted twice.
	Visited []GridCoord

	// Cost is the total tour movement cost.
	// It is the sum of the GridLayer costs of all the cells entered,
	// including the checkpoints and the final camp cell.
	Cost int

	// Unreachable holds the checkpoints that can't be reached from the camp.
	// It's only filled for TourUnreachable results when a specific
	// checkpoint is known to be the problem.
	Unreachable []GridCoord
}

// TourPlanner builds shortest round trips that visit a set of checkpoints
// and return to the camp. It's a "traveling repairman" solver: unlike a
// per-segment BuildPath chain, it chooses the visit order that minimizes
// the total movement cost.
//
// The solver is exact for the configured (bounded) number of checkpoints:
// it computes the shortest AStar path for every pair of interesting cells
// and then runs a Held-Karp style dynamic programming over the checkpoint
// subsets.
//
// The shortest walk that visits every checkpoint can be taken as a
// concatenation of shortest segments in some checkpoint order: if a
// shortest segment passes through another checkpoint, that checkpoint is
// visited "for free", and splitting the walk at that point never increases
// its cost (the segment is then exactly the sum of the two sub-segments).
// Therefore the optimal checkpoint permutation yields the optimal walk,
// and an incidental pass-through is allowed and doesn't invalidate the result.
//
// A TourPlanner reuses its internal buffers and an internal AStar instance,
// so it should be created once and reused instead of being re-created per
// tour. Like the other pathfinders, it's not safe for concurrent use.
//
// BuildTour doesn't modify the Grid and doesn't affect the results of the
// regular BuildPath calls.
type TourPlanner struct {
	astar          *AStar
	maxCheckpoints int

	// nodes is camp + unique checkpoints (in the first-occurrence order).
	nodes []GridCoord
	// costs is an m*m matrix of directed AStar movement costs.
	// m is len(nodes). Unreachable pairs are assigned tourUnreachableCost.
	costs []int
	// segs is an m*m matrix of the corresponding AStar paths.
	segs []GridPath
	// dp is a checkpoint-subset dynamic programming table.
	// The state (mask, cur) is stored at dp[mask*m+cur].
	dp []int
	// anchors is the reconstructed visit order (node indices).
	anchors []int
}

// NewTourPlanner creates a ready-to-use TourPlanner object.
func NewTourPlanner(config TourConfig) *TourPlanner {
	maxCheckpoints := config.MaxCheckpoints
	if maxCheckpoints <= 0 {
		maxCheckpoints = tourDefaultMaxCheckpoints
	}
	if maxCheckpoints > tourMaxCheckpointsLimit {
		maxCheckpoints = tourMaxCheckpointsLimit
	}

	return &TourPlanner{
		astar: NewAStar(AStarConfig{
			NumCols: config.NumCols,
			NumRows: config.NumRows,
		}),
		maxCheckpoints: maxCheckpoints,
	}
}

// MaxCheckpoints returns the effective checkpoint limit of this planner.
func (p *TourPlanner) MaxCheckpoints() int {
	return p.maxCheckpoints
}

// BuildTour finds the cheapest round trip that starts at the camp,
// visits every checkpoint at least once, and returns to the camp.
//
// The movement rules are the same as for AStar.BuildPath:
// the layer maps tile tags to movement costs, and a zero cost means
// "blocked". The tour cost is the sum of the costs of all the cells
// entered along the way.
//
// Duplicate checkpoints are coalesced (their first occurrence defines
// the position in the deterministic ordering). A checkpoint may be
// located on the camp cell; it's then considered visited for free.
//
// When several visits orders have the same total cost, the planner picks
// the lexicographically smallest one using the unique checkpoint order
// (first occurrence in the checkpoints slice), so the result is deterministic.
//
// If a checkpoint is unreachable, TourUnreachable is returned and the
// Unreachable field lists the problematic checkpoints. Each individual
// AStar segment is subject to the usual pathfinder path length limit;
// a tour that would require a longer segment is reported as unreachable too.
func (p *TourPlanner) BuildTour(g *Grid, camp GridCoord, checkpoints []GridCoord, l GridLayer) TourResult {
	var result TourResult

	if camp.X < 0 || camp.Y < 0 || uint(camp.X) >= g.numCols || uint(camp.Y) >= g.numRows ||
		g.getCellCost(uint(camp.X), uint(camp.Y), l) == 0 {
		result.Status = TourInvalidStart
		return result
	}

	// Collect the camp and the unique checkpoints.
	// Checkpoints that are equal to the camp are kept as separate nodes:
	// they are real checkpoints that are visited at the very start.
	nodes := p.nodes[:0]
	nodes = append(nodes, camp)
	for _, c := range checkpoints {
		dup := false
		for i := 1; i < len(nodes); i++ {
			if nodes[i] == c {
				dup = true
				break
			}
		}
		if dup {
			continue
		}
		if len(nodes)-1 == p.maxCheckpoints {
			p.nodes = nodes
			result.Status = TourTooManyCheckpoints
			return result
		}
		nodes = append(nodes, c)
	}
	p.nodes = nodes

	numCheckpoints := len(nodes) - 1
	if numCheckpoints == 0 {
		result.Status = TourOK
		return result
	}

	numNodes := numCheckpoints + 1

	// Prepare the working space.
	matrixSize := numNodes * numNodes
	if cap(p.costs) < matrixSize {
		p.costs = make([]int, matrixSize)
	}
	p.costs = p.costs[:matrixSize]
	if cap(p.segs) < matrixSize {
		p.segs = make([]GridPath, matrixSize)
	}
	p.segs = p.segs[:matrixSize]

	// Compute all the pairwise shortest paths and their costs.
	// This is directed: for a symmetric grid both directions will be equal,
	// but we don't rely on that.
	for i := 0; i < numNodes; i++ {
		for j := 0; j < numNodes; j++ {
			idx := i*numNodes + j
			if i == j {
				p.costs[idx] = 0
				p.segs[idx] = GridPath{}
				continue
			}
			r := p.astar.BuildPath(g, nodes[i], nodes[j], l)
			if r.Partial || r.Finish != nodes[j] {
				p.costs[idx] = tourUnreachableCost
				p.segs[idx] = GridPath{}
				continue
			}
			p.costs[idx] = r.Cost
			p.segs[idx] = r.Steps
		}
	}

	// Report the checkpoints that can't be reached from the camp.
	// This also covers out-of-bounds and blocked checkpoint cells.
	var unreachable []GridCoord
	for k := 1; k < numNodes; k++ {
		if p.costs[k] >= tourUnreachableCost {
			if unreachable == nil {
				unreachable = make([]GridCoord, 0, numCheckpoints)
			}
			unreachable = append(unreachable, nodes[k])
		}
	}
	if len(unreachable) != 0 {
		result.Status = TourUnreachable
		result.Unreachable = unreachable
		return result
	}

	// Dynamic programming over the checkpoint subsets.
	//
	// dp[mask*m+cur] is the minimum cost of a route that starts at cur,
	// visits every checkpoint in mask (which doesn't contain cur),
	// and then returns to the camp (node 0).
	// The camp itself is represented by cur=0.
	numMasks := 1 << numCheckpoints
	dpSize := numMasks * numNodes
	if cap(p.dp) < dpSize {
		p.dp = make([]int, dpSize)
	}
	dp := p.dp[:dpSize]

	// The empty mask: go straight back to the camp.
	for cur := 0; cur < numNodes; cur++ {
		dp[cur] = p.costs[cur*numNodes+0]
	}
	for mask := 1; mask < numMasks; mask++ {
		base := mask * numNodes
		for cur := 0; cur < numNodes; cur++ {
			if cur != 0 && mask&(1<<(cur-1)) != 0 {
				// cur is not visited yet, so it can't be the
				// starting position of a "visited" state.
				dp[base+cur] = tourUnreachableCost
				continue
			}
			best := tourUnreachableCost
			for k := 1; k < numNodes; k++ {
				bit := 1 << (k - 1)
				if mask&bit == 0 {
					continue
				}
				stepCost := p.costs[cur*numNodes+k]
				if stepCost >= tourUnreachableCost {
					continue
				}
				tailCost := dp[(mask^bit)*numNodes+k]
				if tailCost >= tourUnreachableCost {
					continue
				}
				if cost := stepCost + tailCost; cost < best {
					best = cost
				}
			}
			dp[base+cur] = best
		}
	}
	p.dp = dp

	totalCost := dp[(numMasks-1)*numNodes+0]
	if totalCost >= tourUnreachableCost {
		// Every checkpoint is reachable from the camp individually,
		// but no complete tour can be assembled under the AStar
		// per-segment path length limit.
		result.Status = TourUnreachable
		return result
	}

	// Reconstruct the lexicographically smallest optimal visit order.
	// Knowing the optimal cost for every (remaining mask, cur) state lets
	// us greedily pick the smallest feasible next checkpoint at every step.
	anchors := p.anchors[:0]
	remaining := numMasks - 1
	cur := 0
	budget := totalCost
	for remaining != 0 {
		chosen := -1
		for k := 1; k < numNodes; k++ {
			bit := 1 << (k - 1)
			if remaining&bit == 0 {
				continue
			}
			stepCost := p.costs[cur*numNodes+k]
			if stepCost >= tourUnreachableCost {
				continue
			}
			tailCost := dp[(remaining^bit)*numNodes+k]
			if tailCost >= tourUnreachableCost {
				continue
			}
			if stepCost+tailCost == budget {
				chosen = k
				break
			}
		}
		if chosen == -1 {
			// Can't happen for a valid DP table; guard just in case.
			p.anchors = anchors
			result.Status = TourUnreachable
			return result
		}
		anchors = append(anchors, chosen)
		budget -= p.costs[cur*numNodes+chosen]
		remaining ^= 1 << (chosen - 1)
		cur = chosen
	}
	p.anchors = anchors

	// Convert the anchor sequence into the actual cell path.
	// Pre-compute the exact capacity from the segment lengths.
	pathCapacity := 1 // The starting camp cell.
	prev := 0
	for _, k := range anchors {
		pathCapacity += p.segs[prev*numNodes+k].Len()
		prev = k
	}
	pathCapacity += p.segs[prev*numNodes+0].Len()

	path := make([]GridCoord, 0, pathCapacity)
	path = append(path, camp)
	pos := camp
	tourCost := 0

	appendSegment := func(fromNode, toNode int) bool {
		seg := p.segs[fromNode*numNodes+toNode]
		for seg.HasNext() {
			pos = pos.Move(seg.Next())
			path = append(path, pos)
		}
		tourCost += p.costs[fromNode*numNodes+toNode]
		return pos == nodes[toNode]
	}

	prev = 0
	for _, k := range anchors {
		if !appendSegment(prev, k) {
			result.Status = TourUnreachable
			return result
		}
		prev = k
	}
	if !appendSegment(prev, 0) {
		result.Status = TourUnreachable
		return result
	}

	// Find the first-visit order along the actual path.
	// A shortest segment may pass through a checkpoint that is located
	// later in the formal order; it still counts as visited.
	visited := make([]GridCoord, 0, numCheckpoints)
	var visitMask int
	for _, c := range path {
		for k := 1; k < numNodes; k++ {
			bit := 1 << (k - 1)
			if visitMask&bit == 0 && nodes[k] == c {
				visitMask |= bit
				visited = append(visited, nodes[k])
			}
		}
	}
	if visitMask != numMasks-1 {
		// All anchors are on the path, so this is an internal invariant.
		result.Status = TourUnreachable
		return result
	}

	order := make([]GridCoord, len(anchors))
	for i, k := range anchors {
		order[i] = nodes[k]
	}

	result.Status = TourOK
	result.Path = path
	result.Order = order
	result.Visited = visited
	result.Cost = tourCost
	return result
}
