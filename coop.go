package pathing

const (
	coopDefaultMaxSteps    = 64
	coopDefaultMaxExpanded = 50000
)

// CoopRetryStrategy controls what a CoopPlanner does when a unit
// can't be scheduled on the first attempt.
type CoopRetryStrategy int

const (
	// CoopRetryNone means a single planning attempt using MaxSteps
	// as the search horizon.
	CoopRetryNone CoopRetryStrategy = iota

	// CoopRetryExtendHorizon re-runs the search with progressively
	// larger horizons. The attempt i (0-based) uses
	// MaxSteps*(i+1)/(MaxRetries+1) as its horizon, so the last
	// attempt always uses MaxSteps. The strategy is fully deterministic:
	// identical inputs always produce identical plans.
	CoopRetryExtendHorizon
)

// CoopStatus is an outcome of a single unit's cooperative planning.
type CoopStatus int

const (
	// CoopOK means a collision-free timed path was constructed.
	CoopOK CoopStatus = iota

	// CoopStartConflict means the unit's start cell is already claimed
	// by another unit (two units can not share a start cell).
	CoopStartConflict

	// CoopGoalOccupied means the goal is permanently occupied,
	// e.g. another unit ends there or a failed unit is stuck on it.
	CoopGoalOccupied

	// CoopNoPath means the goal can not be reached from the start
	// on the static grid (ignoring other units) within MaxSteps,
	// or one of the endpoints is blocked/out of bounds.
	CoopNoPath

	// CoopHorizonExceeded means a static path exists, but no
	// collision-free schedule fits into the allowed horizon.
	CoopHorizonExceeded

	// CoopSearchLimit means the per-attempt expanded node cap
	// (MaxExpanded) was hit before a schedule was found.
	CoopSearchLimit
)

// String returns a human-readable status name.
func (s CoopStatus) String() string {
	switch s {
	case CoopOK:
		return "ok"
	case CoopStartConflict:
		return "start conflict"
	case CoopGoalOccupied:
		return "goal occupied"
	case CoopNoPath:
		return "no path"
	case CoopHorizonExceeded:
		return "horizon exceeded"
	case CoopSearchLimit:
		return "search limit reached"
	default:
		return "unknown"
	}
}

// CoopConfig is a NewCoopPlanner() function parameter.
type CoopConfig struct {
	// NumCols and NumRows are size hints, like in the other pathfinders.
	NumCols uint
	NumRows uint

	// MaxSteps is the hard cap on a plan's length in timesteps.
	// A unit that can't reach its goal in that many steps fails.
	// Zero selects a default of 64.
	MaxSteps int

	// MaxRetries limits how many additional attempts are made
	// according to RetryStrategy. Zero means a single attempt.
	MaxRetries int

	// RetryStrategy selects the re-planning behaviour, see its docs.
	RetryStrategy CoopRetryStrategy

	// MaxExpanded caps the number of expanded search nodes per attempt.
	// It bounds the work on hopeless inputs (sealed narrow corridors,
	// dense unit crowds). Zero selects a default of 50000.
	MaxExpanded int
}

// CoopUnit is a single cooperative planning request:
// a unit that needs to travel From -> To.
type CoopUnit struct {
	From GridCoord
	To   GridCoord
}

// TimedPath is a collision-free path annotated with timesteps.
//
// CellAt(t) is the cell occupied at timestep t. A unit moves (or waits)
// from CellAt(t) to CellAt(t+1) during transition t; a transition where
// both cells are equal is an in-place wait (StepAt reports DirNone).
//
// After the last timestep the unit stays on its goal indefinitely.
//
// A TimedPath is a read-only value; use the accessor methods to inspect it.
type TimedPath struct {
	cells []GridCoord
}

// Len returns the number of moves (timesteps) in the path.
// A zero-length path means the unit is already on its goal.
func (p TimedPath) Len() int {
	return len(p.cells) - 1
}

// Start returns the path's starting cell (position at timestep 0).
func (p TimedPath) Start() GridCoord {
	return p.cells[0]
}

// Goal returns the path's destination cell.
func (p TimedPath) Goal() GridCoord {
	return p.cells[len(p.cells)-1]
}

// CellAt returns the cell occupied at timestep t.
// Timesteps outside [0, Len] report the goal cell, as the unit
// stays there after arriving.
func (p TimedPath) CellAt(t int) GridCoord {
	if t < 0 || t >= len(p.cells) {
		return p.cells[len(p.cells)-1]
	}
	return p.cells[t]
}

// StepAt returns the move performed during transition t (from timestep t to t+1).
// A DirNone result means the unit waits in place. Requesting a transition
// past the path's length also yields DirNone.
func (p TimedPath) StepAt(t int) Direction {
	if t < 0 || t >= len(p.cells)-1 {
		return DirNone
	}
	return p.cells[t].DirTo(p.cells[t+1])
}

// CoopPlanResult is a per-unit outcome of CoopPlanner.BuildPlan.
type CoopPlanResult struct {
	// Status reports whether a plan was constructed and why not otherwise.
	Status CoopStatus

	// Path holds the timed schedule. It is only meaningful when Status is CoopOK.
	Path TimedPath

	// Attempts is the number of search attempts spent on this unit.
	Attempts int
}

// CoopPlanner plans collision-free timed paths for multiple units
// using prioritized planning with a space-time A* search.
//
// Units are planned in the given priority order: a unit sees all
// reservations of the previously planned units as hard constraints.
// Two conflict kinds are avoided:
//   - vertex conflict: two units occupying the same cell at the same timestep;
//   - edge (swap) conflict: two units exchanging adjacent cells in one transition.
//
// In-place waiting (DirNone) is a legal move, so a unit can yield
// to a higher-priority one.
//
// Like the other pathfinders, a CoopPlanner reuses its working buffers
// and should be created once and reused instead of being re-created per plan.
type CoopPlanner struct {
	maxSteps    int
	maxRetries  int
	strategy    CoopRetryStrategy
	maxExpanded int

	// Reservation tables, shared across all units of one BuildPlan call.
	//
	// vertex holds (cell, timestep) pairs occupied by units while moving.
	// latestVertex gives, per cell, the largest timestep present in vertex,
	// so a goal-hold check can reject future transit moves in O(1).
	// edges holds the directed moves, used to reject reverse swaps.
	// goalArrival holds cells occupied from a given tick onward: unit
	// goals (their arrival tick) and starts of failed units (tick 0).
	vertex       map[vertexRes]struct{}
	latestVertex map[uint32]int
	edges        map[edgeRes]struct{}
	goalArrival  map[uint32]int

	// Space-time A* scratch buffers.
	gScore map[stKey]int
	parent map[stKey]stParent
	heap   coopHeap

	// Static reachability BFS scratch buffers.
	bfsDist  map[uint32]int
	bfsQueue []GridCoord
}

// coopHeap is a min-heap over space-time A* nodes.
//
// It is intentionally separate from the package's shared minheap: that
// heap's sift-down stops on equal priorities, which is harmless for the
// single-agent searches that tolerate its ordering but can strand nodes
// in a strict space-time A*. This implementation restores the heap
// invariant on ties, so every queued node remains reachable.
type coopHeap []stNode

func (h *coopHeap) reset() { *h = (*h)[:0] }

func (h *coopHeap) push(n stNode) {
	*h = append(*h, n)
	elems := *h
	i := len(elems) - 1
	for i > 0 {
		parent := (i - 1) / 2
		if elems[parent].f <= elems[i].f {
			break
		}
		elems[parent], elems[i] = elems[i], elems[parent]
		i = parent
	}
}

func (h *coopHeap) pop() stNode {
	elems := *h
	n := len(elems)
	top := elems[0]
	last := elems[n-1]
	elems = elems[:n-1]
	if len(elems) > 0 {
		elems[0] = last
		i := 0
		for {
			left := 2*i + 1
			if left >= len(elems) {
				break
			}
			smallest := left
			if right := left + 1; right < len(elems) && elems[right].f < elems[left].f {
				smallest = right
			}
			if elems[i].f <= elems[smallest].f {
				break
			}
			elems[i], elems[smallest] = elems[smallest], elems[i]
			i = smallest
		}
	}
	*h = elems
	return top
}

func (h coopHeap) isEmpty() bool { return len(h) == 0 }

type vertexRes struct {
	t    int
	cell uint32
}

type edgeRes struct {
	t        int
	fromCell uint32
	toCell   uint32
}

type stKey struct {
	t    int
	cell uint32
}

type stParent struct {
	dir    Direction
	parent stKey
}

type stNode struct {
	key stKey
	g   int
	f   int
}

// NewCoopPlanner creates a ready-to-use CoopPlanner.
func NewCoopPlanner(config CoopConfig) *CoopPlanner {
	maxSteps := config.MaxSteps
	if maxSteps <= 0 {
		maxSteps = coopDefaultMaxSteps
	}
	maxExpanded := config.MaxExpanded
	if maxExpanded <= 0 {
		maxExpanded = coopDefaultMaxExpanded
	}
	maxRetries := config.MaxRetries
	if maxRetries < 0 {
		maxRetries = 0
	}

	return &CoopPlanner{
		maxSteps:    maxSteps,
		maxRetries:  maxRetries,
		strategy:    config.RetryStrategy,
		maxExpanded: maxExpanded,

		vertex:       make(map[vertexRes]struct{}),
		latestVertex: make(map[uint32]int),
		edges:        make(map[edgeRes]struct{}),
		goalArrival:  make(map[uint32]int),

		gScore: make(map[stKey]int),
		parent: make(map[stKey]stParent),

		bfsDist:  make(map[uint32]int),
		bfsQueue: make([]GridCoord, 0, 64),
	}
}

// BuildPlan constructs timed paths for the given units.
//
// The units slice order is the planning priority: earlier units have
// higher priority. The returned slice is aligned with the input slice,
// one CoopPlanResult per unit, and the function never reorders units.
//
// The grid and layer are only read; they are never modified.
func (p *CoopPlanner) BuildPlan(g *Grid, units []CoopUnit, l GridLayer) []CoopPlanResult {
	results := make([]CoopPlanResult, len(units))
	if len(units) == 0 {
		return results
	}

	p.resetReservations()

	// Pre-compute duplicate starts: the first unit on a cell claims it,
	// every later unit sharing the cell gets a start conflict.
	claimedStarts := make(map[uint32]int, len(units))
	for i, u := range units {
		key := PackCoord(u.From)
		if _, exists := claimedStarts[key]; !exists {
			claimedStarts[key] = i
		}
	}

	plannedGoals := make(map[uint32]struct{}, len(units))

	for i, u := range units {
		if owner, duplicated := claimedStarts[PackCoord(u.From)]; duplicated && owner != i {
			results[i] = CoopPlanResult{Status: CoopStartConflict, Attempts: 0}
			continue
		}

		status, path, attempts := p.planUnit(g, u, l, plannedGoals)
		results[i] = CoopPlanResult{
			Status:   status,
			Path:     path,
			Attempts: attempts,
		}

		if status == CoopOK {
			plannedGoals[PackCoord(u.To)] = struct{}{}
			p.reserve(path)
		} else {
			// The failed unit is stuck on its start for an unknown time,
			// so treat that cell as occupied from tick 0 onward.
			p.goalArrival[PackCoord(u.From)] = 0
		}
	}

	return results
}

func (p *CoopPlanner) resetReservations() {
	for k := range p.vertex {
		delete(p.vertex, k)
	}
	for k := range p.latestVertex {
		delete(p.latestVertex, k)
	}
	for k := range p.edges {
		delete(p.edges, k)
	}
	for k := range p.goalArrival {
		delete(p.goalArrival, k)
	}
}

func (p *CoopPlanner) planUnit(g *Grid, u CoopUnit, l GridLayer, plannedGoals map[uint32]struct{}) (CoopStatus, TimedPath, int) {
	from, to := u.From, u.To

	if !p.inBounds(g, from) || !p.inBounds(g, to) ||
		g.GetCellCost(from, l) == 0 || g.GetCellCost(to, l) == 0 {
		return CoopNoPath, TimedPath{}, 0
	}

	fromKey := PackCoord(from)
	toKey := PackCoord(to)

	if arrival, blocked := p.goalArrival[fromKey]; blocked && arrival == 0 {
		return CoopStartConflict, TimedPath{}, 0
	}
	// The current unit isn't planned yet, so any existing claim on its
	// goal cell comes from a previously planned unit.
	if _, occupied := plannedGoals[toKey]; occupied {
		return CoopGoalOccupied, TimedPath{}, 0
	}
	if _, occupied := p.goalArrival[toKey]; occupied {
		return CoopGoalOccupied, TimedPath{}, 0
	}

	// First, ignore the other units and prove the goal is reachable
	// at all on the static grid. This separates "no path exists" from
	// "a path exists but the crowd blocks it within the horizon".
	if _, reachable := p.staticDistance(g, from, to, l); !reachable {
		return CoopNoPath, TimedPath{}, 0
	}

	// Already standing on the goal: a zero-move plan. The occupancy checks
	// above guarantee no other unit claims this cell, so it is safe.
	if from == to {
		path := TimedPath{cells: []GridCoord{from}}
		return CoopOK, path, 1
	}

	attempts := 0
	lastStatus := CoopHorizonExceeded
	for _, horizon := range p.horizons() {
		attempts++
		status, path := p.spaceTimeAStar(g, from, to, l, horizon)
		if status == CoopOK {
			return CoopOK, path, attempts
		}
		lastStatus = status
	}
	return lastStatus, TimedPath{}, attempts
}

// horizons returns the search horizons for the configured retry strategy.
func (p *CoopPlanner) horizons() []int {
	attempts := p.maxRetries + 1
	if p.strategy == CoopRetryNone {
		return []int{p.maxSteps}
	}
	horizons := make([]int, attempts)
	for i := range horizons {
		horizons[i] = p.maxSteps * (i + 1) / attempts
	}
	return horizons
}

// staticDistance runs a plain BFS that ignores other units.
// It reports the shortest static distance and whether the goal is
// reachable at all. The result deliberately does not depend on
// MaxSteps: a goal that is merely beyond the horizon is still
// reachable, and the space-time search decides the horizon question.
func (p *CoopPlanner) staticDistance(g *Grid, from, to GridCoord, l GridLayer) (int, bool) {
	for k := range p.bfsDist {
		delete(p.bfsDist, k)
	}
	queue := p.bfsQueue[:0]
	defer func() { p.bfsQueue = queue[:0] }()

	startKey := PackCoord(from)
	goalKey := PackCoord(to)
	p.bfsDist[startKey] = 0
	queue = append(queue, from)

	for len(queue) > 0 {
		current := queue[0]
		queue = queue[1:]
		curKey := PackCoord(current)
		curDist := p.bfsDist[curKey]
		if current == to {
			return curDist, true
		}
		for _, offset := range &neighborOffsets {
			next := current.Add(offset)
			if !p.inBounds(g, next) || g.GetCellCost(next, l) == 0 {
				continue
			}
			nextKey := PackCoord(next)
			if _, seen := p.bfsDist[nextKey]; seen {
				continue
			}
			p.bfsDist[nextKey] = curDist + 1
			queue = append(queue, next)
		}
	}

	_, reachable := p.bfsDist[goalKey]
	return 0, reachable
}

// spaceTimeAStar runs an A* over (cell, timestep) states.
func (p *CoopPlanner) spaceTimeAStar(g *Grid, from, to GridCoord, l GridLayer, horizon int) (CoopStatus, TimedPath) {
	for k := range p.gScore {
		delete(p.gScore, k)
	}
	for k := range p.parent {
		delete(p.parent, k)
	}
	p.heap.reset()

	start := stKey{t: 0, cell: PackCoord(from)}
	goalKey := PackCoord(to)

	p.gScore[start] = 0
	p.heap.push(stNode{key: start, g: 0, f: from.Dist(to)})

	expanded := 0
	for !p.heap.isEmpty() {
		current := p.heap.pop()

		if knownG, ok := p.gScore[current.key]; !ok || knownG < current.g {
			// Stale lazy-deletion entry.
			continue
		}
		expanded++
		if expanded > p.maxExpanded {
			return CoopSearchLimit, TimedPath{}
		}

		// A state on the goal cell is a solution only if the cell stays
		// ours from this tick on; an earlier arrival while it is merely
		// vacant (a future unit goal) must not terminate the search.
		if current.key.cell == goalKey && p.holdsGoal(current.key.t, goalKey) {
			return CoopOK, p.reconstruct(from, current.key)
		}

		if current.key.t >= horizon {
			continue
		}

		nextT := current.key.t + 1
		currentCoord := UnpackCoord(current.key.cell)

		// Moves towards the four neighbours, in a fixed order so that
		// equal-cost ties are resolved deterministically.
		for dir, offset := range &neighborOffsets {
			nextCoord := currentCoord.Add(offset)
			if !p.inBounds(g, nextCoord) {
				continue
			}
			if g.GetCellCost(nextCoord, l) == 0 {
				continue
			}
			nextCell := PackCoord(nextCoord)
			if !p.cellFreeAt(nextCell, nextT) {
				continue
			}
			if !p.edgeFreeAt(current.key.t, current.key.cell, nextCell) {
				continue
			}
			// Every transition costs one timestep, including waits.
			// Using a unit step cost (instead of the tile weight) keeps
			// the Manhattan heuristic admissible on space-time states,
			// where waiting inflates the real cost without shrinking h.
			p.relax(stKey{t: nextT, cell: nextCell}, current.key, Direction(dir), current.g+1, to)
		}

		// In-place wait: always traversable, but the cell must stay ours.
		if p.cellFreeAt(current.key.cell, nextT) {
			p.relax(stKey{t: nextT, cell: current.key.cell}, current.key, DirNone, current.g+1, to)
		}
	}

	return CoopHorizonExceeded, TimedPath{}
}

func (p *CoopPlanner) relax(next, cur stKey, dir Direction, newG int, goal GridCoord) {
	if oldG, ok := p.gScore[next]; ok && oldG <= newG {
		return
	}
	p.gScore[next] = newG
	p.parent[next] = stParent{dir: dir, parent: cur}
	nextCoord := UnpackCoord(next.cell)
	f := newG + nextCoord.Dist(goal)
	p.heap.push(stNode{key: next, g: newG, f: f})
}

func (p *CoopPlanner) holdsGoal(t int, goalCell uint32) bool {
	if arrival, ok := p.goalArrival[goalCell]; ok && arrival <= t {
		return false
	}
	// A previously planned unit that still reaches this cell strictly
	// after t would collide with a unit parked here. A reservation at t
	// itself is already cleared by the time the new unit settles, and an
	// earlier one (e.g. another unit's start) is long gone.
	if latest, ok := p.latestVertex[goalCell]; ok && latest > t {
		return false
	}
	return true
}

func (p *CoopPlanner) cellFreeAt(cell uint32, t int) bool {
	if _, taken := p.vertex[vertexRes{t: t, cell: cell}]; taken {
		return false
	}
	// A claimed goal (or a stuck start) blocks from its arrival tick on.
	if arrival, claimed := p.goalArrival[cell]; claimed && arrival <= t {
		return false
	}
	return true
}

// edgeFreeAt reports whether moving fromCell->toCell in transition t
// is legal. A swap conflict means a previously planned unit performs
// the reverse move, toCell->fromCell, during that same transition.
func (p *CoopPlanner) edgeFreeAt(t int, fromCell, toCell uint32) bool {
	_, swapped := p.edges[edgeRes{
		t:        t,
		fromCell: toCell,
		toCell:   fromCell,
	}]
	return !swapped
}

func (p *CoopPlanner) reconstruct(from GridCoord, goal stKey) TimedPath {
	// Collect directions backwards, then walk the cells forwards.
	var dirs []Direction
	key := goal
	for key.t != 0 {
		par := p.parent[key]
		dirs = append(dirs, par.dir)
		key = par.parent
	}

	cells := make([]GridCoord, 0, goal.t+1)
	cur := from
	cells = append(cells, cur)
	for i := len(dirs) - 1; i >= 0; i-- {
		cur = cur.Move(dirs[i]) // Move(DirNone) keeps the coord.
		cells = append(cells, cur)
	}
	return TimedPath{cells: cells}
}

// reserve stores a successful path into the shared reservation tables.
func (p *CoopPlanner) reserve(path TimedPath) {
	arrival := path.Len()
	for t := 0; t < arrival; t++ {
		cell := PackCoord(path.cells[t])
		next := PackCoord(path.cells[t+1])
		p.vertex[vertexRes{t: t, cell: cell}] = struct{}{}
		if latest := p.latestVertex[cell]; latest < t {
			p.latestVertex[cell] = t
		}
		if cell != next {
			p.edges[edgeRes{t: t, fromCell: cell, toCell: next}] = struct{}{}
		}
	}

	// The goal is not added to the time-indexed vertex table: other units
	// may pass through the cell while it is still vacant. goalArrival
	// marks the tick from which the cell is occupied indefinitely; the
	// plan-level goal precheck rejects units whose own goal is claimed.
	p.goalArrival[PackCoord(path.cells[arrival])] = arrival
}

func (p *CoopPlanner) inBounds(g *Grid, c GridCoord) bool {
	return uint(c.X) < g.numCols && uint(c.Y) < g.numRows
}
