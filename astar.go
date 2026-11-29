package pathing

// AStar implements an A* search pathfinding algorithm.
// You must use NewAStar() function to obtain an instance of this type.
//
// AStar is a bit slower than GreedyBFS, but its results can be more optimal.
// It also supports a proper weight/cost based pathfinding.
//
// Once created, you should re-use it to build paths.
// Do not throw the instance away after building the path once.
type AStar struct {
	frontier *minheap[astarCoord]
	costmap  *coordMap
	pathmap  *coordMap

	// Turn-cost-aware variants of the costmap/pathmap above.
	// They keep a separate entry per incoming direction, so they
	// can distinguish same-cell states reached with a different heading.
	// Allocated lazily, only when BuildPathWithTurnCost is used.
	turnCostmap *coordMap
	turnPathmap *coordMap
}

// TurnCostConfig is a BuildPathWithTurnCost() method parameter.
//
// The turn cost is an additional price paid whenever the unit changes
// its movement direction between two consecutive steps. It can be used
// to model things like tanks that need some time to rotate in place.
type TurnCostConfig struct {
	// InitialDirection is the direction the unit is facing before
	// the first step. It has to be one of the four axial directions
	// (DirRight, DirDown, DirLeft or DirUp); DirNone is not valid.
	InitialDirection Direction

	// TurnCost is added to the path cost every time the next step
	// direction differs from the previous one (or from InitialDirection
	// for the very first step). It has to be a non-negative value.
	// A zero value disables the turn-based penalties, making the search
	// produce the same results as the regular BuildPath.
	TurnCost int
}

type AStarConfig struct {
	// NumCols and NumRows are size hints for the AStar constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	// If you keep them at 0, the max amount of the working space will be allocated.
	// It's like a size hint: the constructor may allocate a smaller working area
	// if the grids you're going operate on are small.
	NumCols uint
	NumRows uint
}

type astarCoord struct {
	Coord GridCoord
	// Dir is the heading of the unit at this state, i.e. the
	// movement direction that was used to arrive at Coord.
	// For the start state it equals the configured initial direction.
	// Only used by BuildPathWithTurnCost.
	Dir    Direction
	Weight int32
	Cost   int32
}

// NewAStar creates a ready-to-use AStar object.
func NewAStar(config AStarConfig) *AStar {
	if config.NumCols == 0 {
		config.NumCols = gridMapSide
	}
	if config.NumRows == 0 {
		config.NumRows = gridMapSide
	}

	coordMapCols := gridMapSide
	if int(config.NumCols) < coordMapCols {
		coordMapCols = int(config.NumCols)
	}
	coordMapRows := gridMapSide
	if int(config.NumRows) < coordMapRows {
		coordMapRows = int(config.NumRows)
	}

	astar := &AStar{
		frontier: newMinheap[astarCoord](32),
		pathmap:  newCoordMap(coordMapCols, coordMapRows),
		costmap:  newCoordMap(coordMapCols, coordMapRows),
	}

	return astar
}

// WalkCosts iterates over all reachable tiles, going from the given pos.
// It's like pathfinding, but in all directions, and without the need
// to actually build any paths - therefore it is much faster than building
// paths from pos to every coord in the area to calculate tile costs around the pos.
//
// The provided f callback is called for every such reachable tile, given
// the current coord and the cost associated with a path from pos to that coord.
// The function is not called for the pos itself.
// The return value of "true" means the value was found and the iteration
// will be stopped.
//
// There are many use cases for this, one being showing the reachable area
// for the given movement budget.
func (astar *AStar) WalkCosts(g *Grid, pos GridCoord, l GridLayer, maxCost int, f func(c GridCoord, cost int) bool) {
	// Almost identical to the BuildPath, with a few key differences.
	// It doesn't need a pathmap as paths are never reconstructed.
	// It can't stop as soon as it finds the solution, as it needs as many of them
	// as possible - but the user can stop the process by returning true,
	// so even with a large maxCost it should terminate easily.

	origin := findPathOrigin(pos)

	localStart := pos.Sub(origin)

	frontier := astar.frontier
	frontier.Reset()

	costmap := astar.costmap
	costmap.Reset()

	frontier.Push(0, astarCoord{Coord: localStart, Cost: 0})

	for !frontier.IsEmpty() {
		current := frontier.Pop()

		// Accept the tile path: the first pop wins, subsequent pops for the
		// same tile are stale duplicates produced by the lazy-deletion
		// approach and must be ignored.
		k := costmap.packCoord(current.Coord)
		if costmap.Contains(k) {
			continue
		}
		costmap.Set(k, uint32(current.Cost))

		// For now we have an explicit start coord check here,
		// but ideally this coord should be ignored as a side effect
		// of the algorithm (just need to figure out how).
		if current.Coord != localStart {
			if f(current.Coord.Add(origin), int(current.Cost)) {
				break
			}
		}

		for _, offset := range &neighborOffsets {
			next := current.Coord.Add(offset)

			cx := uint(next.X) + uint(origin.X)
			cy := uint(next.Y) + uint(origin.Y)
			if cx >= g.numCols || cy >= g.numRows {
				continue
			}

			nextCellCost := g.getCellCost(cx, cy, l)
			if nextCellCost == 0 {
				continue
			}

			newCost := int(current.Cost) + int(nextCellCost)
			if newCost > maxCost {
				continue
			}

			k := costmap.packCoord(next)
			if costmap.Contains(k) {
				continue
			}

			frontier.Push(newCost, astarCoord{Coord: next, Cost: int32(newCost)})
		}
	}
}

// BuildPath attempts to find a path between the two coordinates.
// It will use a provided Grid in combination with a GridLayer.
// The Grid is expected to store the tile tags and the GridLayer is
// used to interpret these tags.
func (astar *AStar) BuildPath(g *Grid, from, to GridCoord, l GridLayer) BuildPathResult {
	var result BuildPathResult
	if from == to {
		result.Finish = to
		return result
	}

	origin := findPathOrigin(from)

	localStart := from.Sub(origin)
	localGoal := to.Sub(origin)

	frontier := astar.frontier
	frontier.Reset()

	pathmap := astar.pathmap
	pathmap.Reset()

	costmap := astar.costmap
	costmap.Reset()

	frontier.Push(0, astarCoord{Coord: localStart})

	shortestDist := 0xffffffff
	var fallbackCoord GridCoord
	var fallbackCost int
	foundPath := false
	for !frontier.IsEmpty() {
		current := frontier.Pop()

		if current.Coord == localGoal {
			result.Steps = constructPath(localStart, localGoal, pathmap)
			result.Finish = to
			result.Cost = int(current.Cost)
			foundPath = true
			break
		}
		if current.Weight > gridPathMaxLen {
			break
		}

		dist := localGoal.Dist(current.Coord)
		if dist < shortestDist {
			shortestDist = dist
			fallbackCoord = current.Coord
			fallbackCost = int(current.Cost)
		}

		currentCost, _ := costmap.Get(costmap.packCoord(current.Coord))
		for dir, offset := range &neighborOffsets {
			next := current.Coord.Add(offset)
			cx := uint(next.X) + uint(origin.X)
			cy := uint(next.Y) + uint(origin.Y)
			if cx >= g.numCols || cy >= g.numRows {
				continue
			}
			nextCellCost := g.getCellCost(cx, cy, l)
			if nextCellCost == 0 {
				continue
			}
			newNextCost := currentCost + uint32(nextCellCost)
			k := costmap.packCoord(next)
			oldNextCost, ok := costmap.Get(k)
			if ok && newNextCost >= oldNextCost {
				continue
			}
			costmap.Set(k, newNextCost)
			priority := newNextCost + uint32(localGoal.Dist(next))
			nextWeighted := astarCoord{
				Coord:  next,
				Cost:   int32(newNextCost),
				Weight: int32(current.Weight + 1),
			}
			frontier.Push(int(priority), nextWeighted)
			pathmap.Set(k, uint32(dir))
		}
	}

	if !foundPath {
		result.Steps = constructPath(localStart, fallbackCoord, pathmap)
		result.Finish = fallbackCoord.Add(origin)
		result.Cost = fallbackCost
		result.Partial = true
	}

	return result
}

// BuildPathWithTurnCost is like BuildPath, but it also takes the unit
// facing direction and a turn cost into account.
//
// Every time the movement direction changes, the TurnCost is added
// to the resulting path cost on top of the regular GridLayer cell costs.
// The search state distinguishes between the same cell reached with
// a different incoming direction, so a unit never gets "charged" for
// a turn it did not actually make.
//
// With a TurnCost of 0 the result is identical to the regular BuildPath.
// An invalid InitialDirection or a negative TurnCost cause a panic.
func (astar *AStar) BuildPathWithTurnCost(g *Grid, from, to GridCoord, l GridLayer, config TurnCostConfig) BuildPathResult {
	if config.InitialDirection < DirRight || config.InitialDirection > DirUp {
		panic("pathing: InitialDirection must be one of DirRight, DirDown, DirLeft or DirUp")
	}
	if config.TurnCost < 0 {
		panic("pathing: TurnCost must be a non-negative value")
	}

	// With no turn penalties the extra state dimension is useless and
	// the classic search yields exactly the same costs and paths.
	// Delegating keeps the two code paths perfectly consistent.
	if config.TurnCost == 0 {
		return astar.BuildPath(g, from, to, l)
	}

	var result BuildPathResult
	if from == to {
		result.Finish = to
		return result
	}

	origin := findPathOrigin(from)

	localStart := from.Sub(origin)
	localGoal := to.Sub(origin)

	frontier := astar.frontier
	frontier.Reset()

	costmap, pathmap := astar.initTurnMaps()
	costmap.Reset()
	pathmap.Reset()

	frontier.Push(0, astarCoord{
		Coord: localStart,
		Dir:   config.InitialDirection,
	})

	shortestDist := 0xffffffff
	var fallbackState astarCoord
	var fallbackCost int
	foundPath := false
	for !frontier.IsEmpty() {
		current := frontier.Pop()

		if current.Coord == localGoal {
			result.Steps = constructTurnPath(localStart, current, pathmap)
			result.Finish = to
			result.Cost = int(current.Cost)
			foundPath = true
			break
		}
		if current.Weight > gridPathMaxLen {
			break
		}

		dist := localGoal.Dist(current.Coord)
		if dist < shortestDist {
			shortestDist = dist
			fallbackState = current
			fallbackCost = int(current.Cost)
		}

		currentCost, _ := costmap.Get(packTurnState(current.Coord, current.Dir, costmap.numCols))
		for dir, offset := range &neighborOffsets {
			nextDir := Direction(dir)
			next := current.Coord.Add(offset)
			cx := uint(next.X) + uint(origin.X)
			cy := uint(next.Y) + uint(origin.Y)
			if cx >= g.numCols || cy >= g.numRows {
				continue
			}
			nextCellCost := g.getCellCost(cx, cy, l)
			if nextCellCost == 0 {
				continue
			}
			newNextCost := int(currentCost) + int(nextCellCost)
			if nextDir != current.Dir {
				newNextCost += config.TurnCost
			}
			if newNextCost > 0x7fffffff {
				panic("pathing: turn-aware path cost exceeds the supported maximum")
			}

			k := packTurnState(next, nextDir, costmap.numCols)
			oldNextCost, ok := costmap.Get(k)
			if ok && uint32(newNextCost) >= oldNextCost {
				continue
			}
			costmap.Set(k, uint32(newNextCost))

			// Remember the heading this state was reached from, so
			// the path can be reconstructed back to the start.
			pathmap.Set(k, uint32(current.Dir))

			priority := newNextCost + localGoal.Dist(next)
			nextWeighted := astarCoord{
				Coord:  next,
				Dir:    nextDir,
				Cost:   int32(newNextCost),
				Weight: current.Weight + 1,
			}
			frontier.Push(priority, nextWeighted)
		}
	}

	if !foundPath {
		if fallbackState.Coord == localStart {
			result.Finish = from
			result.Cost = 0
			result.Partial = true
			return result
		}
		result.Steps = constructTurnPath(localStart, fallbackState, pathmap)
		result.Finish = fallbackState.Coord.Add(origin)
		result.Cost = fallbackCost
		result.Partial = true
	}

	return result
}

// initTurnMaps lazily creates the per-direction working maps.
// Every logical cell gets 4 slots (one per incoming direction), so
// the maps are 4 times wider than the regular AStar ones. Once
// allocated, the maps are re-used across BuildPathWithTurnCost calls.
func (astar *AStar) initTurnMaps() (*coordMap, *coordMap) {
	if astar.turnCostmap == nil {
		cols := astar.costmap.numCols
		rows := astar.costmap.numRows
		astar.turnCostmap = newCoordMap(cols*4, rows)
		astar.turnPathmap = newCoordMap(cols*4, rows)
	}
	return astar.turnCostmap, astar.turnPathmap
}

// packTurnState maps a (coord, incoming direction) pair into a key
// inside a coordMap whose width is 4 * numCols. The direction occupies
// one of the 4 sub-columns of the cell's column group.
func packTurnState(c GridCoord, dir Direction, numCols int) uint {
	return uint((c.Y*numCols + c.X*4) + int(dir))
}

// constructTurnPath rebuilds a GridPath from a goal/fallback state
// back to the local start. The pathmap entry for every state stores
// the heading of its predecessor state.
func constructTurnPath(from GridCoord, goal astarCoord, pathmap *coordMap) GridPath {
	var result GridPath
	pos := goal.Coord
	dir := goal.Dir
	for pos != from {
		result.push(dir)
		prevDirValue, _ := pathmap.Get(packTurnState(pos, dir, pathmap.numCols))
		prevDir := Direction(prevDirValue)
		pos = pos.reversedMove(dir)
		dir = prevDir
	}
	return result
}
