"""Shared black work-surface region for observation and alignment."""

def black_workplane_region(rgb):
    """Largest dark neutral surface, including enclosed object-sized holes."""
    width, height = rgb.size
    dark = {(x, y) for y in range(height) for x in range(width)
            if (lambda r, g, b: max(r, g, b) <= 130 and max(r,g,b)-min(r,g,b) <= 45)
            (*rgb.getpixel((x, y)))}
    largest = set()
    while dark:
        part = [dark.pop()]
        for x, y in part:
            for pt in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if pt in dark:
                    dark.remove(pt)
                    part.append(pt)
        if len(part) > len(largest):
            largest = set(part)
    if len(largest) < width*height*.25:
        raise ValueError("검은 작업면 영역을 확인하지 못했어요. 조명과 작업면을 확인하세요.")
    # A bright object can have a narrow connection to the exterior, especially
    # near the image bottom. Bridge object-sized gaps supported by mat on both
    # sides before flood filling, rather than relying on a perfectly closed rim.
    supported = set(largest)
    rows = [[] for _ in range(height)]
    for x,y in largest:
        rows[y].append(x)
    for y, columns in enumerate(rows):
        columns.sort()
        for left,right in zip(columns,columns[1:]):
            if 1 < right-left <= 211:
                supported.update((x,y) for x in range(left+1,right))
    outside = {(x,y) for y in range(height) for x in range(width)
               if (x in (0,width-1) or y == 0) and (x,y) not in supported}
    queue = list(outside)
    for x,y in queue:
        for px,py in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
            if (0 <= px < width and 0 <= py < height
                    and (px,py) not in supported and (px,py) not in outside):
                outside.add((px,py))
                queue.append((px,py))
    return {(x,y) for y in range(height) for x in range(width) if (x,y) not in outside}


def box_on_workplane(row, region):
    """Require the box center and most of its sampled interior on the mat."""
    import math
    x1, y1, x2, y2 = map(float, row[:4])
    if not all(map(math.isfinite, (x1,y1,x2,y2))) or x2 <= x1 or y2 <= y1:
        return False
    if (int((x1+x2)/2),int((y1+y2)/2)) not in region:
        return False
    hits = sum((int(x1+(x2-x1)*(i+.5)/7), int(y1+(y2-y1)*(j+.5)/7)) in region
               for i in range(7) for j in range(7))
    return hits >= 30
