from sentinel_c2.city_demo import blocked, crossed, site_from_world


def test_line_of_sight_through_buildings():
    boxes = [[10, -5, 20, 5, 30]]
    assert blocked((0, 0, 10), (30, 0, 10), boxes)
    assert not blocked((0, 0, 40), (30, 0, 40), boxes)  # over the roof
    assert not blocked((0, 10, 10), (30, 10, 10), boxes)  # beside it
    assert crossed((0, 0, 10), (60, 0, 10), boxes + [[40, -5, 50, 5, 30]]) == 2


def test_site_from_world():
    w = {"origin": [36.19, 44.0], "cruise_alt_m": 14, "nodes": [{"id": 1, "e": 10, "n": 20, "height_m": 3}],
         "post": {"id": "post-1", "e": 0, "n": 0, "height_m": 4}}
    s = site_from_world(w)
    assert s["drone_alt_m"] == 14 and s["nodes"][0]["id"] == 1 and s["cameras"][0]["id"] == "post-1"
