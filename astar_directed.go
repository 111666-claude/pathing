package pathing

// BuildPathDirected is a directed movement variant of BuildPath.
//
// It works exactly like BuildPath except that every move must be allowed by
// the movement mask of the cell it leaves. A cell mask is declared with
// Grid.SetCellMoveMask. Cells without a declared mask can be left in all four
// axial directions, so a grid without any masks behaves exactly like it does
// for BuildPath.
//
// The rule is applied to the outgoing edge only. Moving from a cell A to its
// neighbour B requires that A allows that direction; it says nothing about
// the reverse B->A edge. That reverse edge is legal only if B's own mask
// allows it. This is what makes one-way cells (conveyor belts, arrows, etc.)
// work: entering a cell and leaving it in the same direction are independent
// decisions.
//
// The destination cell cost still comes from the GridLayer, and the search
// finds the lowest total cost path just like BuildPath does. The heuristic
// remains admissible because masks can only remove edges, never add them.
//
// The masks are read from the Grid for every query, so changing them between
// the queries takes effect immediately. Grid edges and non-traversable cells
// always block a move, even when a mask allows that direction.
//
// If you do not need directed movement, use BuildPath: it does not pay any
// cost for this feature.
func (astar *AStar) BuildPathDirected(g *Grid, from, to GridCoord, l GridLayer) BuildPathResult {
	if g.moveMasks == nil {
		// No cell has a movement mask declared, so the directed rules
		// are equivalent to the ordinary four-neighbour movement.
		// Delegate to keep the results and the performance identical.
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

		// The current cell is always in-bounds, except for the very first
		// iteration when the starting coordinate may be outside of the grid.
		// An out-of-bounds start is treated like an unmasked cell, matching
		// the BuildPath behaviour where it can still expand into the grid.
		curX := current.Coord.X + origin.X
		curY := current.Coord.Y + origin.Y
		moveMask := MoveAll
		if curX >= 0 && curY >= 0 && uint(curX) < g.numCols && uint(curY) < g.numRows {
			moveMask = g.getCellMoveMask(uint(curX), uint(curY))
		}

		for dir, offset := range &neighborOffsets {
			if moveMask&(MoveMask(1)<<uint(dir)) == 0 {
				// The cell does not allow leaving in this direction.
				continue
			}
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
