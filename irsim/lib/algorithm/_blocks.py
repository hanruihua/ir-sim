"""Bounded slices shared by ray casting and batched collision queries."""


def blocks(n_rows: int, row_size: int, limit: int):
    """Fit whole rows in the element budget, with at least one row per slice."""
    size = max(1, limit // max(1, row_size))
    return (slice(start, min(start + size, n_rows)) for start in range(0, n_rows, size))


def pair_blocks(n_rows: int, n_items: int, limit: int):
    """Tile both axes when a single row exceeds the budget."""
    for rows in blocks(n_rows, n_items, limit):
        for items in blocks(n_items, rows.stop - rows.start, limit):
            yield rows, items
