package pathing

import (
	"math"
	"strings"
)

// LongPathStatus is a LongPathResult field that explains how the search ended.
//
// The long path search is never ambiguous about its outcome: a reachable
// destination always yields LongPathFound, while running out of the search
// budget is reported separately from an unreachable destination.
type LongPathStatus int

const (
	// LongPathFound means that the destination was reached and the
	// LongPathResult.Steps holds a complete, cost-optimal start-to-destination route.
	LongPathFound LongPathStatus = iota

	// LongPathUnreachable means that the whole reachable area was explored
	// and the destination could not be reached from the start.
	// LongPathResult.Steps contains a best-effort partial route that gets
	// as close to the destination (by the Manhattan distance) as possible.
	LongPathUnreachable

	// LongPathBudgetExceeded means that the search stopped after MaxExpansions
	// node expansions without either reaching the destination or proving it
	// unreachable. This must never be interpreted as "no path exists".
	// LongPathResult.Steps contains a best-effort partial route built out of
	// the cells explored before the budget ran out.
	LongPathBudgetExceeded
)

// String returns a human-readable status name.
func (s LongPathStatus) String() string {
	switch s {
	case LongPathFound:
		return "found"
	case LongPathUnreachable:
		return "unreachable"
	case LongPathBudgetExceeded:
		return "budget_exceeded"
	default:
		return "unknown"
	}
}

// LongPath is a full route that is not limited by the compact GridPath size.
//
// Unlike GridPath, it stores the actual step directions in a slice,
// so a single route may contain more than gridPathMaxLen (56) steps.
//
// The path object has a value semantics and is essentially an iterator:
// you can copy it by a simple assignment and traverse it with HasNext/Next.
type LongPath struct {
	steps []Direction
	pos   int
}

// Len returns the path length in steps.
// It's not affected by the iterator state; the result is always
// a total path length regardless of the progress.
func (p *LongPath) Len() int {
	return len(p.steps)
}

// HasNext reports whether there are more steps inside this path.
// Use Next() to extract the next step if there are any.
func (p *LongPath) HasNext() bool {
	return p.pos < len(p.steps)
}

// Rewind resets the iterator and allows you to traverse it again.
func (p *LongPath) Rewind() {
	p.pos = 0
}

// Peek returns the next path step without advancing the iterator.
// It returns DirNone if the iterator is exhausted.
func (p *LongPath) Peek() Direction {
	if !p.HasNext() {
		return DirNone
	}
	return p.steps[p.pos]
}

// Next returns the next path step and advances the iterator.
// It returns DirNone if the iterator is exhausted.
func (p *LongPath) Next() Direction {
	if !p.HasNext() {
		return DirNone
	}
	d := p.steps[p.pos]
	p.pos++
	return d
}

// String returns a debug-print version of the path.
// It's not intended to be used as a fast path-to-string method.
func (p *LongPath) String() string {
	parts := make([]string, 0, len(p.steps))
	for _, d := range p.steps {
		parts = append(parts, d.String())
	}
	return "{" + strings.Join(parts, ",") + "}"
}

// LongPathResult is a BuildLongPath() method return value.
type LongPathResult struct {
	// Steps is the constructed route.
	// For LongPathFound it's a complete start-to-destination path
	// (potentially longer than the compact GridPath limit).
	// For the other statuses it's a best-effort partial route.
	Steps LongPath

	// Finish is where the constructed route ends.
	// It equals the requested destination for LongPathFound and points
	// at the closest explored cell for the other statuses.
	Finish GridCoord

	// Cost is the sum of the GridLayer cell costs along Steps.
	// For LongPathFound it's the global optimum: the minimum possible
	// total cost between the two coordinates.
	// It's computed directly from the global search scores, never by
	// summing independently built local segments.
	Cost int

	// Status explains how the search ended. See LongPathStatus docs.
	Status LongPathStatus
}

// LongAStarConfig is a NewLongAStar() function parameter.
type LongAStarConfig struct {
	// NumCols and NumRows are size hints for the constructor, matching the
	// grids this finder is going to operate on (see Grid.NumCols/NumRows).
	// The working storage grows automatically if a bigger grid is used,
	// so leaving these at 0 is perfectly valid.
	NumCols uint
	NumRows uint

	// MaxExpansions is an optional per-finder search budget: the maximum
	// number of (non-duplicate) cell expansions per BuildLongPath call.
	// Expanding the start cell counts as the first expansion.
	// A value of 0 means "no budget limit" — the search runs until it
	// either reaches the destination or exhausts every reachable cell.
	//
	// Hitting this budget yields LongPathBudgetExceeded, which is distinct
	// from LongPathUnreachable.
	MaxExpansions int
}

// LongAStar is a full-grid A* pathfinder.
//
// Unlike AStar, it does not constrain the search to a local window around
// the start, so it can build complete routes longer than gridPathMaxLen (56)
// steps and find globally cost-optimal detours instead of stitching partial
// local results together.
//
// It honors the same Grid/GridLayer four-neighbor cost semantics as the other
// finders: a layer cost of 0 blocks a cell and any other value is the cost
// paid to enter that cell.
//
// Once created, you should re-use it to build paths.
// Do not throw the instance away after building the path once.
type LongAStar struct {
	frontier *minheap[longAStarNode]
	cells    []longAStarCell
	cols     int
	rows     int
	gen      uint32

	maxExpansions int
}

type longAStarNode struct {
	index uint
	cost  int32
}

type longAStarCell struct {
	cost   int32
	parent Direction
	gen    uint32
}

// NewLongAStar creates a ready-to-use LongAStar object.
func NewLongAStar(config LongAStarConfig) *LongAStar {
	cols := int(config.NumCols)
	rows := int(config.NumRows)
	if cols < 0 {
		cols = 0
	}
	if rows < 0 {
		rows = 0
	}

	return &LongAStar{
		frontier:      newMinheap[longAStarNode](64),
		cells:         make([]longAStarCell, cols*rows),
		cols:          cols,
		rows:          rows,
		gen:           1,
		maxExpansions: config.MaxExpansions,
	}
}

func (astar *LongAStar) ensureCapacity(numCols, numRows uint) {
	needed := int(numCols) * int(numRows)
	if needed <= len(astar.cells) && astar.cols == int(numCols) {
		return
	}
	astar.cells = make([]longAStarCell, needed)
	astar.cols = int(numCols)
	astar.rows = int(numRows)
	astar.gen = 1
}

func (astar *LongAStar) nextGen() {
	if astar.gen == math.MaxUint32 {
		for i := range astar.cells {
			astar.cells[i] = longAStarCell{}
		}
		astar.gen = 1
		return
	}
	astar.gen++
}

// BuildLongPath attempts to find a complete path between the two coordinates
// using the provided Grid in combination with the GridLayer.
//
// The search spans the whole grid rather than a local window, therefore the
// returned route is not limited by the compact GridPath length and is globally
// cost-optimal whenever the destination is reachable.
//
// The result Status is always explicit: reachable, unreachable or
// budget-exhausted are three different outcomes.
func (astar *LongAStar) BuildLongPath(g *Grid, from, to GridCoord, l GridLayer) LongPathResult {
	var result LongPathResult

	cols := int(g.numCols)
	rows := int(g.numRows)
	if cols == 0 || rows == 0 {
		return result
	}
	if uint(from.X) >= g.numCols || uint(from.Y) >= g.numRows {
		result.Status = LongPathUnreachable
		return result
	}
	if uint(to.X) >= g.numCols || uint(to.Y) >= g.numRows {
		result.Status = LongPathUnreachable
		return result
	}

	astar.ensureCapacity(g.numCols, g.numRows)
	astar.nextGen()
	gen := astar.gen
	cells := astar.cells

	frontier := astar.frontier
	frontier.Reset()

	startIndex := uint(from.Y)*g.numCols + uint(from.X)
	goalIndex := uint(to.Y)*g.numCols + uint(to.X)

	if from == to {
		result.Finish = to
		result.Status = LongPathFound
		return result
	}

	cells[startIndex] = longAStarCell{cost: 0, parent: DirNone, gen: gen}
	frontier.Push(from.Dist(to), longAStarNode{index: startIndex, cost: 0})

	closestIndex := startIndex
	closestDist := from.Dist(to)
	closestCost := int32(0)

	expansions := 0
	status := LongPathUnreachable

	for !frontier.IsEmpty() {
		node := frontier.Pop()

		// A cell can be inserted into the frontier more than once with
		// different scores. Skip the stale entries.
		cell := cells[node.index]
		if cell.gen != gen || node.cost != cell.cost {
			continue
		}

		if node.index == goalIndex {
			status = LongPathFound
			break
		}

		if astar.maxExpansions > 0 && expansions >= astar.maxExpansions {
			status = LongPathBudgetExceeded
			break
		}
		expansions++

		curX := int(node.index % g.numCols)
		curY := int(node.index / g.numCols)

		dist := GridCoord{X: curX, Y: curY}.Dist(to)
		if dist < closestDist {
			closestDist = dist
			closestIndex = node.index
			closestCost = node.cost
		}

		for dir, offset := range &neighborOffsets {
			nextX := curX + offset.X
			nextY := curY + offset.Y
			if uint(nextX) >= g.numCols || uint(nextY) >= g.numRows {
				continue
			}
			nextCellCost := g.getCellCost(uint(nextX), uint(nextY), l)
			if nextCellCost == 0 {
				continue
			}

			nextIndex := uint(nextY)*g.numCols + uint(nextX)
			newCost := node.cost + int32(nextCellCost)

			nextCell := cells[nextIndex]
			if nextCell.gen == gen && newCost >= nextCell.cost {
				continue
			}

			cells[nextIndex] = longAStarCell{
				cost:   newCost,
				parent: Direction(dir),
				gen:    gen,
			}

			// The Manhattan distance is an admissible heuristic under the
			// four-neighbor movement, so the first goal expansion has the
			// globally minimum cost.
			priority := int(newCost) + GridCoord{X: nextX, Y: nextY}.Dist(to)
			frontier.Push(priority, longAStarNode{index: nextIndex, cost: newCost})
		}
	}

	switch status {
	case LongPathFound:
		result.Steps = astar.reconstructPath(goalIndex, startIndex, g.numCols, cells, gen, from.Dist(to))
		result.Finish = to
		result.Cost = int(cells[goalIndex].cost)
		result.Status = LongPathFound
	default:
		closestCoord := GridCoord{
			X: int(closestIndex % g.numCols),
			Y: int(closestIndex / g.numCols),
		}
		result.Steps = astar.reconstructPath(closestIndex, startIndex, g.numCols, cells, gen, from.Dist(closestCoord))
		result.Finish = closestCoord
		result.Cost = int(closestCost)
		result.Status = status
	}

	return result
}

// reconstructPath walks the parent chain from the target back to the start
// and returns the steps in the start-to-target order.
//
// stepHint is a lower bound on the number of steps (the Manhattan distance
// under 4-neighbor movement), used as an initial capacity so that routes
// without detours allocate exactly once.
//
// Every generation-marked cell except the start has a parent that leads
// towards the start, so the chain always terminates at startIndex.
func (astar *LongAStar) reconstructPath(targetIndex, startIndex, numCols uint, cells []longAStarCell, gen uint32, stepHint int) LongPath {
	if stepHint < 0 {
		stepHint = 0
	}
	steps := make([]Direction, 0, stepHint)

	cur := targetIndex
	for cur != startIndex {
		cell := cells[cur]
		if cell.gen != gen {
			break
		}
		dir := cell.parent
		steps = append(steps, dir)

		// Undo the move that the parent direction describes.
		x := int(cur % numCols)
		y := int(cur / numCols)
		prev := GridCoord{X: x, Y: y}.reversedMove(dir)
		cur = uint(prev.Y)*numCols + uint(prev.X)
	}

	// The chain was collected target-to-start; reverse it in place so the
	// caller iterates from the start towards the target.
	for i, j := 0, len(steps)-1; i < j; i, j = i+1, j-1 {
		steps[i], steps[j] = steps[j], steps[i]
	}

	return LongPath{steps: steps}
}
