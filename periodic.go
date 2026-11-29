package pathing

// Door describes a periodically opening cell.
//
// A door cell can be entered only when the door is open.
// The door is open at the absolute times t where:
//
//	t % Period == OpenPhase % Period
//
// All times are measured in pathfinding steps. The start time of a
// search is provided by the caller, so a door schedule can be shared
// between multiple characters and searches.
type Door struct {
	// Period is the full open/close cycle length in time steps.
	// Values <= 0 make the door permanently closed.
	Period int

	// OpenPhase is the step inside the period when the door is open.
	// It's automatically normalized by Period, so values outside
	// the [0, Period) range are valid too.
	OpenPhase int
}

// OpenAt reports whether the door is open at the given absolute time.
func (d Door) OpenAt(t int) bool {
	if d.Period <= 0 {
		return false
	}
	return modInt(t, d.Period) == modInt(d.OpenPhase, d.Period)
}

// TimedStep is a single time step of a TimedBuildPathResult.
//
// Every step advances the time by exactly one. A step with
// Direction set to DirNone means that the character waited in place.
type TimedStep struct {
	// Coord is the character position after this step.
	Coord GridCoord

	// Direction is the movement direction of this step.
	// DirNone means the character has waited.
	Direction Direction

	// Time is the absolute arrival time after this step.
	Time int
}

// TimedBuildPathResult is a BuildPath() method return value
// of the PeriodicAStar pathfinder.
type TimedBuildPathResult struct {
	// Steps is a time-ordered route from the starting position.
	// The starting position itself is not included; the first step
	// happens at startTime+1. Waiting steps are included as DirNone steps.
	Steps []TimedStep

	// Finish is where the constructed route ends.
	// It's mostly needed in case of a partial result.
	Finish GridCoord

	// ArrivalTime is the absolute time when the route ends.
	// For a successful result, it's the earliest possible arrival time.
	// For a partial result, it's the time when Finish was reached.
	ArrivalTime int

	// Cost is the number of time steps in Steps.
	// It includes the waiting steps.
	Cost int

	// Whether this is a partial route result.
	// This happens if the destination can't be reached with the
	// given door schedules or if the search budget is exhausted.
	Partial bool
}

// PeriodicAStar is a time-aware A* variant that can find paths
// through periodically opening doors.
//
// Unlike AStar, it doesn't use the tile movement costs. Any passable
// cell costs exactly one time step. This makes it possible to compute
// the earliest arrival time for a character that may also wait in place.
//
// A cell with a Door is traversable only if its GridLayer cost is
// non-zero and the door is open at the arrival time. Ordinary cells
// keep the regular GridLayer blocking semantics.
//
// The search state includes the door phase, so the same cell can be
// visited at different times as long as the door configuration differs.
// If the combined door period is too large to be tracked exactly,
// the search falls back to absolute time states and is only limited
// by MaxStates.
//
// Once created, you should re-use it to build paths.
// Do not throw the instance away after building the path once.
type PeriodicAStar struct {
	frontier *minheap[timedSearchNode]

	// parents maps a concrete (coord, time) state to its predecessor.
	parents map[timedNodeKey]timedParent

	// visited maps a (coord, phase) state to see if it was expanded.
	// The phase distinguishes different door configurations.
	visited map[timedStateKey]struct{}

	// bestTime maps a (coord, phase) state to the smallest arrival time
	// discovered so far. It's used to merge different absolute times
	// that share the same door phase.
	bestTime map[timedStateKey]int

	maxStates int
}

// PeriodicAStarConfig is a NewPeriodicAStar() function parameter.
type PeriodicAStarConfig struct {
	// NumCols and NumRows are size hints for the PeriodicAStar constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	NumCols uint
	NumRows uint

	// MaxStates limits how many search states can be expanded.
	// It bounds the search when the door periods form a huge combined
	// cycle (or when the destination is unreachable).
	// If it's 0, defaultPeriodicMaxStates is used.
	MaxStates int
}

const (
	defaultPeriodicMaxStates = 1 << 16

	// periodicCycleLimit is the max combined door cycle that is tracked
	// with modulo phases. Above that, absolute time states are used.
	periodicCycleLimit = 1 << 20
)

type timedSearchNode struct {
	Coord GridCoord
	Time  int
}

type timedNodeKey struct {
	Coord GridCoord
	Time  int
}

type timedStateKey struct {
	Coord GridCoord
	Phase int
}

type timedParent struct {
	PrevCoord GridCoord
	Dir       Direction
}

// NewPeriodicAStar creates a ready-to-use PeriodicAStar object.
func NewPeriodicAStar(config PeriodicAStarConfig) *PeriodicAStar {
	maxStates := config.MaxStates
	if maxStates <= 0 {
		maxStates = defaultPeriodicMaxStates
	}

	sizeHint := 64
	if config.NumCols > 0 && config.NumRows > 0 {
		sizeHint = int(config.NumCols) * int(config.NumRows)
		if sizeHint > maxStates {
			sizeHint = maxStates
		}
		if sizeHint < 64 {
			sizeHint = 64
		}
	}

	return &PeriodicAStar{
		frontier:  newMinheap[timedSearchNode](32),
		parents:   make(map[timedNodeKey]timedParent, sizeHint),
		visited:   make(map[timedStateKey]struct{}, sizeHint),
		bestTime:  make(map[timedStateKey]int, sizeHint),
		maxStates: maxStates,
	}
}

// BuildPath attempts to find the earliest-arrival route between the two coordinates.
//
// The startTime is the absolute time of the character at the from coordinate.
// Every move (and every wait-in-place action) advances the time by one step.
// The doors map contains the door schedules; a nil or empty map means that
// there are no doors. The returned route is time-ordered and includes waits.
//
// If the destination can't be reached, a partial route to the closest
// reachable coordinate is returned (mirroring AStar's behavior).
func (a *PeriodicAStar) BuildPath(g *Grid, from, to GridCoord, l GridLayer, startTime int, doors map[GridCoord]Door) TimedBuildPathResult {
	var result TimedBuildPathResult
	result.Finish = from
	result.ArrivalTime = startTime
	if from == to {
		return result
	}

	cycle := periodicDoorCycle(doors)

	frontier := a.frontier
	frontier.Reset()
	for k := range a.parents {
		delete(a.parents, k)
	}
	for k := range a.visited {
		delete(a.visited, k)
	}
	for k := range a.bestTime {
		delete(a.bestTime, k)
	}

	startKey := timedNodeKey{Coord: from, Time: startTime}
	startState := timedStateKey{
		Coord: from,
		Phase: periodicPhase(startTime, cycle),
	}
	a.bestTime[startState] = startTime
	frontier.Push(startTime+from.Dist(to), timedSearchNode{Coord: from, Time: startTime})

	bestCoord := from
	bestTime := startTime
	bestDist := from.Dist(to)

	expansions := 0
	for !frontier.IsEmpty() {
		current := frontier.Pop()
		currentKey := timedNodeKey{Coord: current.Coord, Time: current.Time}

		stateKey := timedStateKey{
			Coord: current.Coord,
			Phase: periodicPhase(current.Time, cycle),
		}
		if _, ok := a.visited[stateKey]; ok {
			continue
		}
		a.visited[stateKey] = struct{}{}
		expansions++

		if current.Coord == to {
			result.Steps = a.constructTimedPath(startKey, currentKey)
			result.Finish = to
			result.ArrivalTime = current.Time
			result.Cost = len(result.Steps)
			return result
		}

		dist := current.Coord.Dist(to)
		if dist < bestDist || (dist == bestDist && current.Time < bestTime) {
			bestCoord = current.Coord
			bestTime = current.Time
			bestDist = dist
		}

		if expansions >= a.maxStates {
			break
		}

		nextTime := current.Time + 1

		for dir, offset := range &neighborOffsets {
			next := current.Coord.Add(offset)
			if !a.canEnter(g, next, l, doors, nextTime) {
				continue
			}
			a.relax(frontier, current, next, Direction(dir), nextTime, to, cycle)
		}

		// Waiting is always allowed. Even if the current cell is a door
		// that is closed at the next step, the character only needs the
		// door to be open when it enters the cell.
		a.relax(frontier, current, current.Coord, DirNone, nextTime, to, cycle)
	}

	bestKey := timedNodeKey{Coord: bestCoord, Time: bestTime}
	result.Steps = a.constructTimedPath(startKey, bestKey)
	result.Finish = bestCoord
	result.ArrivalTime = bestTime
	result.Cost = len(result.Steps)
	result.Partial = bestCoord != to
	return result
}

// relax updates the best known arrival time for the next state.
// States are keyed by (coord, door phase); an already expanded state
// is never relaxed again. Since the heuristic is consistent, the first
// expansion of a state is optimal, and a better time for the same phase
// always comes with a better priority.
func (a *PeriodicAStar) relax(frontier *minheap[timedSearchNode], current timedSearchNode, next GridCoord, dir Direction, t int, to GridCoord, cycle int) {
	stateKey := timedStateKey{
		Coord: next,
		Phase: periodicPhase(t, cycle),
	}
	oldTime, ok := a.bestTime[stateKey]
	if ok && oldTime <= t {
		return
	}
	if _, ok := a.visited[stateKey]; ok {
		return
	}

	a.bestTime[stateKey] = t
	nextKey := timedNodeKey{Coord: next, Time: t}
	a.parents[nextKey] = timedParent{
		PrevCoord: current.Coord,
		Dir:       dir,
	}
	frontier.Push(t+next.Dist(to), timedSearchNode{Coord: next, Time: t})
}

func (a *PeriodicAStar) canEnter(g *Grid, c GridCoord, l GridLayer, doors map[GridCoord]Door, t int) bool {
	if c.X < 0 || c.Y < 0 || c.X >= g.NumCols() || c.Y >= g.NumRows() {
		return false
	}
	if g.getCellCost(uint(c.X), uint(c.Y), l) == 0 {
		return false
	}
	if len(doors) != 0 {
		if door, ok := doors[c]; ok {
			return door.OpenAt(t)
		}
	}
	return true
}

// constructTimedPath reconstructs a route from the start state to the target.
// The predecessor chain always decreases the time by one, so it terminates
// at the start state even when the search has wrapped around a door period.
func (a *PeriodicAStar) constructTimedPath(start, target timedNodeKey) []TimedStep {
	cur := target
	n := 0
	for cur != start {
		parent, ok := a.parents[cur]
		if !ok {
			break
		}
		n++
		cur = timedNodeKey{Coord: parent.PrevCoord, Time: cur.Time - 1}
	}
	if n == 0 {
		return nil
	}

	steps := make([]TimedStep, n)
	cur = target
	for i := n - 1; i >= 0; i-- {
		parent := a.parents[cur]
		steps[i] = TimedStep{
			Coord:     cur.Coord,
			Direction: parent.Dir,
			Time:      cur.Time,
		}
		cur = timedNodeKey{Coord: parent.PrevCoord, Time: cur.Time - 1}
	}
	return steps
}

// periodicDoorCycle computes the LCM of all the door periods.
//
// The result is 0 if the combined cycle is too large. In that case,
// the search uses absolute time states instead of modulo phases.
func periodicDoorCycle(doors map[GridCoord]Door) int {
	cycle := int64(1)
	for _, d := range doors {
		if d.Period <= 0 {
			continue
		}
		period := int64(d.Period)
		g := gcdInt64(cycle, period)
		factor := period / g
		if cycle > int64(periodicCycleLimit)/factor {
			return 0
		}
		cycle *= factor
	}
	return int(cycle)
}

func periodicPhase(t, cycle int) int {
	if cycle == 0 {
		return t
	}
	return modInt(t, cycle)
}

func gcdInt64(a, b int64) int64 {
	for b != 0 {
		a, b = b, a%b
	}
	return a
}

// modInt returns a non-negative remainder for any x.
func modInt(x, m int) int {
	r := x % m
	if r < 0 {
		r += m
	}
	return r
}
