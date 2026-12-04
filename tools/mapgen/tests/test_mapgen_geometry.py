import pytest

from mapgen.geometry import clip_ring_to_box, signed_area

BOX = (0.0, 0.0, 10.0, 10.0)


def square(x0, y0, x1, y1):
    """A counter-clockwise rectangle."""
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def test_ring_inside_the_box_is_unchanged():
    ring = square(2, 2, 5, 5)
    assert clip_ring_to_box(ring, BOX) == [ring]


def test_ring_outside_the_box_is_dropped():
    assert clip_ring_to_box(square(20, 20, 30, 30), BOX) == []
    # Touching the edge from outside is still outside.
    assert clip_ring_to_box(square(10, 2, 15, 5), BOX) == []


def test_ring_crossing_one_side_is_cut_at_that_side():
    parts = clip_ring_to_box(square(5, 2, 50, 4), BOX)
    assert len(parts) == 1
    assert max(x for x, _ in parts[0]) == 10.0
    assert signed_area(parts[0]) == pytest.approx(5 * 2)


def test_ring_bigger_than_the_box_becomes_the_box():
    parts = clip_ring_to_box(square(-100, -100, 100, 100), BOX)
    assert len(parts) == 1
    assert sorted(parts[0]) == sorted(square(0, 0, 10, 10))


def test_upside_down_u_whose_bar_is_outside_splits_in_two():
    # An upside-down U. Its bar is above the box top (y 10), so only the
    # two legs reach into the box. They must come back as two pieces.
    u_shape = [(1, 20), (9, 20), (9, 5), (7, 5), (7, 15), (3, 15), (3, 5), (1, 5)]
    assert signed_area(u_shape) < 0  # this list is clockwise: flip it
    u_shape.reverse()
    parts = clip_ring_to_box(u_shape, BOX)
    assert len(parts) == 2
    for part in parts:
        assert signed_area(part) == pytest.approx(2 * 5)  # each arm: 2 m by 5 m


def test_u_shape_cut_across_its_arms_stays_one_piece():
    # A U opening up, cut at y 10 across both arms: still one U.
    u_shape = [(1, 1), (9, 1), (9, 20), (7, 20), (7, 3), (3, 3), (3, 20), (1, 20)]
    assert signed_area(u_shape) > 0
    parts = clip_ring_to_box(u_shape, BOX)
    assert len(parts) == 1
    assert signed_area(parts[0]) == pytest.approx(8 * 2 + 2 * 7 * 2)


@pytest.mark.parametrize("dx, dy", [(-5, 0), (5, 0), (0, -5), (0, 5), (-5, -5), (5, 5)])
def test_every_side_cuts_and_keeps_the_ring_ccw(dx, dy):
    parts = clip_ring_to_box(square(2 + dx, 2 + dy, 8 + dx, 8 + dy), BOX)
    assert len(parts) == 1
    assert signed_area(parts[0]) > 0
    for x, y in parts[0]:
        assert 0.0 <= x <= 10.0 and 0.0 <= y <= 10.0
