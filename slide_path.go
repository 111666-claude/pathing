package pathing

// SlideTiles is a bit set that marks which tile tags behave as slippery tiles.
//
// A tile tag is considered slippery if its bit is set:
//
//	slides := SlideTiles(1 << tileIce)
//
// MakeSlideTiles is a more convenient constructor.
//
// A tag that is marked as a slide tile still needs to be passable
// (its cost should be greater than 0), otherwise it's treated as a wall.
type SlideTiles uint8

// MakeSlideTiles creates a SlideTiles bit set from the given tile tags.
// Only the 2 lower bits of every tag are used, since a tile tag is 2 bits.
func MakeSlideTiles(tags ...uint8) SlideTiles {
	var result SlideTiles
	for _, tag := range tags {
		result |= 1 << (tag & 0b11)
	}
	return result
}

// Contains reports whether the given tile tag is marked as a slide tile.
func (s SlideTiles) Contains(tag uint8) bool {
	return s&(1<<(tag&0b11)) != 0
}

// SlidePathResult is a SlidePathfinder.BuildPath() method return value.
type SlidePathResult struct {
	// Stops is an ordered list of the cells where the character actually stops.
	// The starting cell is not included, so the last stop is the destination
	// when Found is true.
	//
	// Between two consecutive stops the character performs one uninterrupted
	// move (a normal step or a slide). A direction can only be changed at a stop.
	Stops []GridCoord

	// Visited contains every cell entered during the route, in order.
	// Slid-through cells are included. The starting cell is not included.
	Visited []GridCoord

	// Cost is a sum of the traversal costs of all visited cells.
	Cost int

	// Found reports whether a route to the destination exists.
	// A false value means that there is no solution; Stops and Visited are empty then.
	Found bool
}

// SlidePathfinder builds routes for grids that have slippery tiles.
// You must use NewSlidePathfinder() function to obtain an instance of this type.
//
// A normal cell uses the usual 4-neighborhood movement.
// When the character enters a cell that is marked as a slide tile,
// it continues to move in the same direction until:
//
//   - the next cell is a normal cell (the character stops on it);
//   - the next cell is blocked or lies outside the grid
//     (the character stops on the last traversed slide cell).
//
// There is no way to turn in the middle of a slide. A stop is the only place
// where the direction can be changed; this includes a stop that was caused
// by a wall or a map boundary.
//
// Once created, you should re-use it to build paths.
type SlidePathfinder struct {
	frontier *minheap[slideCoord]
	costmap  *coordMap
	pathmap  *coordMap
}

// SlidePathfinderConfig is a NewSlidePathfinder() function parameter.
type SlidePathfinderConfig struct {
	// NumCols and NumRows are size hints for the SlidePathfinder constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	// If you keep them at 0, the max amount of the working space will be allocated.
	NumCols uint
	NumRows uint
}

type slideCoord struct {
	Coord GridCoord
	Cost  int
}

// NewSlidePathfinder creates a ready-to-use SlidePathfinder object.
func NewSlidePathfinder(config SlidePathfinderConfig) *SlidePathfinder {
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

	return &SlidePathfinder{
		frontier: newMinheap[slideCoord](32),
		pathmap:  newCoordMap(coordMapCols, coordMapRows),
		costmap:  newCoordMap(coordMapCols, coordMapRows),
	}
}

// BuildPath attempts to find a route between the two coordinates for a grid
// that contains slippery tiles.
//
// The slides argument marks which tile tags are slippery.
// The GridLayer is used to interpret the tile tags as traversal costs.
//
// Every traversed cell contributes to the result cost, including all the
// slide cells that are passed through on the way.
//
// If the destination can't be reached, a no-solution result is returned
// (Found == false).
//
// Just like the other pathfinders of this library, the search area is bounded
// by the internal coordMap size (see SlidePathfinderConfig). A destination
// that is too far away from the start is reported as having no solution.
func (p *SlidePathfinder) BuildPath(g *Grid, from, to GridCoord, l GridLayer, slides SlideTiles) SlidePathResult {
	var result SlidePathResult

	if from == to {
		result.Found = true
		return result
	}
	if g.GetCellCost(to, l) == 0 {
		// The destination can't be entered.
		return result
	}

	frontier := p.frontier
	frontier.Reset()

	pathmap := p.pathmap
	pathmap.Reset()

	costmap := p.costmap
	costmap.Reset()

	origin := slidePathOrigin(from, to, costmap.numCols, costmap.numRows)
	localStart := from.Sub(origin)
	localGoal := to.Sub(origin)
	if !inCoordMapRange(localStart, costmap) || !inCoordMapRange(localGoal, costmap) {
		// The route is outside of the search window.
		return result
	}

	costmap.Set(costmap.packCoord(localStart), 0)
	frontier.Push(0, slideCoord{Coord: localStart})

	for !frontier.IsEmpty() {
		current := frontier.Pop()

		currentCost, ok := costmap.Get(costmap.packCoord(current.Coord))
		if !ok || int(currentCost) != current.Cost {
			// A stale frontier element.
			continue
		}

		if current.Coord == localGoal {
			stops, visited, routeCost, ok := reconstructSlideRoute(g, from, localStart, localGoal, pathmap, l, slides)
			if !ok {
				return SlidePathResult{}
			}
			result.Stops = stops
			result.Visited = visited
			result.Cost = routeCost
			result.Found = true
			return result
		}

		currentAbs := current.Coord.Add(origin)
		for dir := DirRight; dir <= DirUp; dir++ {
			stopAbs, moveCost, ok := slideStep(g, currentAbs, dir, l, slides, nil)
			if !ok {
				continue
			}
			stopLocal := stopAbs.Sub(origin)
			if !inCoordMapRange(stopLocal, costmap) {
				continue
			}
			newCost := current.Cost + moveCost
			k := costmap.packCoord(stopLocal)
			oldCost, seen := costmap.Get(k)
			if seen && uint32(newCost) >= oldCost {
				continue
			}
			costmap.Set(k, uint32(newCost))
			// The predecessor of a stop may be many cells away when the move
			// was a slide, so we also have to store the predecessor key.
			parentKey := costmap.packCoord(current.Coord)
			pathmap.Set(k, uint32(parentKey)<<2|uint32(dir))
			// Dijkstra: the priority is the accumulated cost only.
			// This guarantees that the first pop of a cell is its optimal cost.
			frontier.Push(newCost, slideCoord{Coord: stopLocal, Cost: newCost})
		}
	}

	return result
}

// slideStep performs a single move: a normal step or an uninterrupted slide.
//
// It returns the resulting stop position and the sum of the costs of all
// traversed cells. When visited is not nil, the traversed cells are appended to it.
//
// A move is not possible when the first cell is blocked.
func slideStep(g *Grid, from GridCoord, dir Direction, l GridLayer, slides SlideTiles, visited *[]GridCoord) (stop GridCoord, cost int, ok bool) {
	next := from.Move(dir)
	nextCost := g.GetCellCost(next, l)
	if nextCost == 0 {
		return from, 0, false
	}

	cost = int(nextCost)
	if visited != nil {
		*visited = append(*visited, next)
	}
	if !slides.Contains(g.GetCellTile(next)) {
		return next, cost, true
	}

	// The slide continues until a normal cell or an obstacle.
	cur := next
	for {
		candidate := cur.Move(dir)
		nextCost := g.GetCellCost(candidate, l)
		if nextCost == 0 {
			// A wall or a map boundary: stop on the last slide cell.
			return cur, cost, true
		}
		cost += int(nextCost)
		if visited != nil {
			*visited = append(*visited, candidate)
		}
		if !slides.Contains(g.GetCellTile(candidate)) {
			// The first normal cell stops the slide.
			return candidate, cost, true
		}
		cur = candidate
	}
}

// reconstructSlideRoute walks the path map backwards and then replays the
// route to collect all the stop points and all the visited cells.
func reconstructSlideRoute(g *Grid, from, localStart, localGoal GridCoord, pathmap *coordMap, l GridLayer, slides SlideTiles) (stops, visited []GridCoord, cost int, ok bool) {
	// The directions are collected from the destination towards the start.
	dirs := make([]Direction, 0, 16)
	pos := localGoal
	for pos != localStart {
		v, found := pathmap.Get(pathmap.packCoord(pos))
		if !found {
			return nil, nil, 0, false
		}
		dirs = append(dirs, Direction(v&0b11))
		parentKey := v >> 2
		pos = GridCoord{
			X: int(parentKey % uint32(pathmap.numCols)),
			Y: int(parentKey / uint32(pathmap.numCols)),
		}
	}

	stops = make([]GridCoord, 0, len(dirs))
	visited = make([]GridCoord, 0, len(dirs))
	cur := from
	for i := len(dirs) - 1; i >= 0; i-- {
		stop, moveCost, moved := slideStep(g, cur, dirs[i], l, slides, &visited)
		if !moved {
			return nil, nil, 0, false
		}
		cost += moveCost
		stops = append(stops, stop)
		cur = stop
	}
	return stops, visited, cost, true
}

// slidePathOrigin returns a search box origin that keeps both the start
// and the goal coordinates inside the coordMap bounds.
//
// The search area is bounded by the coordMap size, just like the
// GridPath length is bounded by gridPathMaxLen for the other algorithms.
func slidePathOrigin(from, to GridCoord, numCols, numRows int) GridCoord {
	var origin GridCoord

	// Make sure that the destination is inside the box.
	if to.X >= numCols {
		origin.X = to.X - numCols + 1
	}
	if to.Y >= numRows {
		origin.Y = to.Y - numRows + 1
	}

	// Make sure that the start is inside the box.
	if from.X-origin.X >= numCols {
		origin.X = from.X - numCols + 1
	}
	if from.Y-origin.Y >= numRows {
		origin.Y = from.Y - numRows + 1
	}

	// Do not go out of the grid bounds: negative local coordinates
	// can't be stored in the coordMap.
	if origin.X < 0 {
		origin.X = 0
	}
	if origin.Y < 0 {
		origin.Y = 0
	}

	return origin
}

func inCoordMapRange(c GridCoord, m *coordMap) bool {
	return c.X >= 0 && c.Y >= 0 && c.X < m.numCols && c.Y < m.numRows
}
