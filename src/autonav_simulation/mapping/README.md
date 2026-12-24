# How `cells_between` works (Bresenham's line)

This explains the `cells_between` function in `occupancy_grid.py`.

It answers one question: **which squares did the beam pass through before it
hit the wall?**

- **In:** the LiDAR's square and the wall's square.
- **Out:** the free squares between them, starting with the LiDAR's own square.

## The problem

A beam is a straight, slanted line, but the map only has whole squares. So we
walk one square at a time and stay as close to the line as we can.

## The example

The LiDAR is in square (2, 1) and the wall is in square (6, 4).
Squares are written as (column, row).

```text
row 4 |  .  .  .  .  .  .  W
row 3 |  .  .  .  .  o  o  .
row 2 |  .  .  .  o  .  .  .
row 1 |  .  .  L  .  .  .  .
row 0 |  .  .  .  .  .  .  .
      +---------------------
column   0  1  2  3  4  5  6

L = LiDAR (also returned as free)
o = free square the beam crossed
W = wall (not returned)
```

## Step 1: prepare the walk

| Variable | Value | Meaning |
|---|---|---|
| `column_distance` | 4 | Columns to go |
| `row_distance` | -3 | Rows to go: 3, stored as a minus so it pulls `error` down |
| `column_step` | 1 | 1 walks right, -1 walks left |
| `row_step` | 1 | 1 walks up, -1 walks down |
| `error` | 4 + (-3) = 1 | The starting balance |

## Step 2: understand `error`

`error` is a balance. It remembers which side of the line we are drifting to.

- Each column move **subtracts 3**.
- Each row move **adds 4**.

The two moves pull in opposite directions, so the walk stays near the line.

## Step 3: walk until we reach the wall

Each loop does three things:

1. Save the square we are in.
2. First `if`: should we move one column? Yes if `doubled_error >= -3`.
3. Second `if`: should we move one row? Yes if `doubled_error <= 4`.

If both answers are yes, we move diagonally.

| Loop | Save | `error` | `doubled_error` | Move a column? | Move a row? | New `error` | Now at |
|---|---|---|---|---|---|---|---|
| 1 | (2, 1) | 1 | 2 | Yes | Yes | 1 - 3 + 4 = 2 | (3, 2) |
| 2 | (3, 2) | 2 | 4 | Yes | Yes | 2 - 3 + 4 = 3 | (4, 3) |
| 3 | (4, 3) | 3 | 6 | Yes | No, 6 is more than 4 | 3 - 3 = 0 | (5, 3) |
| 4 | (5, 3) | 0 | 0 | Yes | Yes | 0 - 3 + 4 = 1 | (6, 4) |

In loop 3 we are slightly above the line, so we only go right.

After loop 4 we are at the wall, so the loop stops.

## Step 4: the result

```python
[(2, 1), (3, 2), (4, 3), (5, 3)]
```

These are the free squares. The wall square is left out because `add_scan`
counts it as a hit.

## Why `2 * error`?

The real question is "are we more than half a square off the line?" Doubling
avoids the half, so the code only needs whole numbers.

## Good to know

The function picks the squares **closest** to the line, not every square the
line touches. A diagonal step can skip a corner that the beam just touches.
That is fine for this map.

## Check yourself

The wall is straight ahead: from (2, 1) to (6, 1). Which squares are returned?

<details>
<summary>Show the answer</summary>

`(2, 1), (3, 1), (4, 1), (5, 1)`

The row never changes, so every loop only moves one column.

</details>

## Try it

Run this from the `mapping` folder, then change the numbers:

```bash
python3 -c "from occupancy_grid import cells_between; print(cells_between((2, 1), (6, 4)))"
```
