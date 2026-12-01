# Search Memory Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Collect remembers what it has searched and where it saw balls, uses that, and the map shows it.

**Architecture:** `helpers/search_memory.py` is pure. `CollectWindow` feeds it while the car stands still and asks it where to go next.
`PathWindow.refresh` draws it.

**Spec:** docs/superpowers/specs/2026-12-02-search-memory-design.md

## Global Constraints

- Cells of 20 cm; wedge 55 degrees (the car's `fov`) and `look_range_cm` (120) deep; a ball is forgotten after 3 empty pictures from
  within 80 cm; a spot needs at least 6 unsearched cells; a remembered ball is approached from 70 cm, 20 degrees to one side, with 3 search turns.
- The memory is on by default, off with the tick box; it starts empty at each press of Collect.
- CRLF line endings. Commits on the branch `search-memory` only, no push, no merge.

## Review Focus

- A remembered ball that is not there must not keep the car searching for ever.
- Balls delivered into the goal area, balls left beside it and balls behind obstacles must not become remembered balls.
- Pictures taken while the car drives must not mark cells or make balls.
- With the memory off the old behaviour is unchanged.
- No stray files: tests never write into `Dashboard/calibration/`.

### Task 1: The memory (pure)
`helpers/search_memory.py`: `SearchMemory` with `look(pose, dims, places)`, `picked(place)`, `drop(ball)`, `nearest_ball(xy)`,
`view_spot(ball, from_xy)`, `next_spot(area, dims, from_xy)`, `coverage(area)`, `cells`, `balls`; tests `test_search_memory.py`.

### Task 2: Collect uses it
`CollectWindow`: the tick box and **Forget search**, `_remember`, `_next_target` (after an approach with no more balls and after a
delivery), the remembered-ball approach, status and log lines; `world.places()` for all balls of the newest picture;
`Approach.search_turns`; tests in `test_collect_window.py` and `test_search_memory_runs.py` (simulation).

### Task 3: The map
`PathWindow.refresh` draws the green cells and blue circles and a legend; tests.

### Task 4: The pending tests, random layouts, the full suite
The 13 tests of `docs/superpowers/pending-tests.md`, with the fixes they call for; many random layouts with balls and obstacles
(delivered, no contact, no leaving the area, no entering the goal, memory on against off); the whole suite.
