def calculate_targets(origin, offsets):
    x0, y0 = origin

    return [
        (x0 - dx, y0 - dy)
        for dx, dy in offsets
    ]
