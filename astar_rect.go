package pathing

// rectFootprintCost reports the movement cost of a w*h cells rectangle
// whose top-left cell is at (x, y).
//
// A cost of 0 means the footprint can not be placed there:
// it either goes out of the grid bounds or covers at least one
// non-traversable cell (a blocked cell or a tile with a zero layer cost).
//
// Otherwise the returned value is the highest single-cell cost covered
// by the footprint, so a step into a new placement is charged with
// the most expensive cell the actor occupies after that step.
func (g *Grid) rectFootprintCost(x, y int, w, h uint, l GridLayer) uint8 {
	if x < 0 || y < 0 {
		return 0
	}

	x0 := uint(x)
	y0 := uint(y)
	x1 := x0 + w
	y1 := y0 + h

	// A uint overflow or crossing any of the grid edges means the
	// footprint leaves the map, which is an invalid placement.
	if x1 < x0 || y1 < y0 || x1 > g.numCols || y1 > g.numRows {
		return 0
	}

	var maxCost uint8

	for cy := y0; cy < y1; cy++ {
		for cx := x0; cx < x1; cx++ {
			cellCost := g.getCellCost(cx, cy, l)
			if cellCost == 0 {
				return 0
			}
			if cellCost > maxCost {
				maxCost = cellCost
			}
		}
	}

	return maxCost
}

// BuildPathRect is like BuildPath, but it finds a path for a rectangular
// actor that occupies w*h cells instead of a single cell.
//
// The from and to coordinates are the actor's anchor points: the top-left
// cell of its footprint. A footprint placement is only considered valid
// when every cell it covers is inside the grid and traversable on the
// given layer (see GridLayer for the cost rules, including the dynamic
// "blocked" bit).
//
// Each step moves the anchor by one cell towards one of the four
// directions. The step cost is the highest cell cost within the footprint
// at its new placement, so crossing an expensive tile with any part of
// the actor body is never free.
//
// The result values cover the following outcomes:
//
//   - A zero width or height yields a Partial result with an UnsetCoord
//     finish and no steps.
//   - A footprint that does not fit the grid or covers a non-traversable
//     cell at either from or to yields a Partial result with an UnsetCoord
//     finish and no steps.
//   - An unreachable destination yields a Partial result whose Finish is
//     the closest reachable anchor and whose Steps lead towards it.
//   - Otherwise a complete result is returned, with Finish equal to to.
//
// The search reuses the AStar working buffers and never rebuilds any
// per-step grid structures; the footprint is validated directly against
// the grid on every neighbor expansion, so dynamic grid updates (for
// example, SetCellIsBlocked) are respected.
//
// With w == 1 and h == 1 the search and the cost computation are identical
// to BuildPath. The only difference is how an invalid destination is
// reported: BuildPath falls back to a tile next to a blocked goal, while
// BuildPathRect returns an UnsetCoord finish, as it does for any footprint
// that can not be placed at the endpoint.
func (astar *AStar) BuildPathRect(g *Grid, from, to GridCoord, w, h uint, l GridLayer) BuildPathResult {
	var result BuildPathResult

	if w == 0 || h == 0 {
		result.Finish = UnsetCoord
		result.Partial = true
		return result
	}

	if g.rectFootprintCost(from.X, from.Y, w, h, l) == 0 {
		result.Finish = UnsetCoord
		result.Partial = true
		return result
	}

	if from == to {
		result.Finish = to
		return result
	}

	if g.rectFootprintCost(to.X, to.Y, w, h, l) == 0 {
		result.Finish = UnsetCoord
		result.Partial = true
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

		dist := localGoal.Dist(current.Coord)
		if dist == 0 {
			result.Steps = constructPath(localStart, localGoal, pathmap)
			result.Finish = to
			result.Cost = int(current.Cost)
			foundPath = true
			break
		}
		if current.Weight > gridPathMaxLen {
			break
		}

		if dist < shortestDist {
			shortestDist = dist
			fallbackCoord = current.Coord
			fallbackCost = int(current.Cost)
		}

		currentCost, _ := costmap.Get(costmap.packCoord(current.Coord))
		for dir, offset := range &neighborOffsets {
			next := current.Coord.Add(offset)

			nextWorldX := next.X + origin.X
			nextWorldY := next.Y + origin.Y
			nextCellCost := g.rectFootprintCost(nextWorldX, nextWorldY, w, h, l)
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
