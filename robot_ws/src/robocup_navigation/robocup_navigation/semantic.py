"""Map-bound room polygons and timestamped object positions."""
import math
import numpy as np
from .depth_filter import image_xyz_samples, rotation_matrix


def _point(value):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError("区域顶点需要两个地图坐标")
    if any(isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x) for x in value):
        raise ValueError("区域坐标必须是有限数值")
    return [float(x) for x in value]


def _cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def _distance_segment(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def validate_rooms(rooms):
    if not isinstance(rooms, list) or not 0 <= len(rooms) <= 32:
        raise ValueError("请标注1至32个房间或公共区域")
    result, names = [], set()
    for room in rooms:
        name = room.get("name") if isinstance(room, dict) else None
        vertices = room.get("vertices") if isinstance(room, dict) else None
        if not isinstance(name, str) or not name.strip() or len(name) > 40 or any(ord(c)<32 for c in name):
            raise ValueError("区域需要有效名称")
        name = name.strip()
        if name in names:
            raise ValueError("区域名称重复")
        if not isinstance(vertices, list) or not 3 <= len(vertices) <= 64:
            raise ValueError("每个区域需要3至64个顶点")
        vertices = [_point(v) for v in vertices]
        if len({tuple(v) for v in vertices}) != len(vertices):
            raise ValueError("区域顶点重复")
        area = abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(vertices, vertices[1:]+vertices[:1])))/2
        if area < .02:
            raise ValueError("区域面积过小")
        edges = list(zip(vertices, vertices[1:]+vertices[:1]))
        for i, (a,b) in enumerate(edges):
            for j, (c,d) in enumerate(edges):
                if j <= i+1 or (i == 0 and j == len(edges)-1):
                    continue
                if (_cross(a,b,c)*_cross(a,b,d) <= 0 and
                        _cross(c,d,a)*_cross(c,d,b) <= 0 and
                        max(min(a[0],b[0]),min(c[0],d[0])) <= min(max(a[0],b[0]),max(c[0],d[0])) and
                        max(min(a[1],b[1]),min(c[1],d[1])) <= min(max(a[1],b[1]),max(c[1],d[1]))):
                    raise ValueError("区域边界不能相交")
        names.add(name)
        result.append({"name": name, "vertices": vertices})
    return result


def room_at(rooms, position, margin=.12):
    """Overlaps and boundary uncertainty remain unassigned."""
    x, y = _point(position)
    matches = []
    for room in rooms:
        points = room["vertices"]
        edges = list(zip(points, points[1:]+points[:1]))
        if min(_distance_segment((x,y),a,b) for a,b in edges) <= margin:
            return None
        inside = False
        for a,b in edges:
            if (a[1] > y) != (b[1] > y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
                inside = not inside
        if inside:
            matches.append(room["name"])
    return matches[0] if len(matches) == 1 else None


def locate_boxes(points_depth, boxes, color_k, color_d, color_from_depth,
                 base_from_depth, map_from_depth, minimum_height=.015, diagnostics=None):
    """Project depth into RGB; retain 3D map coordinates from the depth frame.

    All transforms belong to the paired camera timestamps. A robot pose at
    speech time is never an input to this function.
    """
    points = np.asarray(points_depth, dtype=float).reshape(-1,3)
    summary={"input_points":len(points),"minimum_height":minimum_height}
    def finish(reason, **values):
        if diagnostics is not None:
            diagnostics.append({**summary,**values,"reason":reason})
    def transformed(values, tf):
        t, q = tf
        return values @ rotation_matrix(q).T + np.asarray(t)
    valid = np.isfinite(points).all(axis=1) & (points[:,2]>.25) & (points[:,2]<4.)
    points = points[valid]
    summary["range_points"]=len(points)
    if not len(points):
        for _ in boxes:finish("no_valid_depth")
        return [None for _ in boxes]
    base = transformed(points, base_from_depth)
    color = transformed(points, color_from_depth)
    keep = (base[:,2]>=minimum_height) & (base[:,2]<2.) & (color[:,2]>.1)
    summary["height_points"]=int(np.count_nonzero(keep))
    # Keep pre-height coordinates for diagnostics of each supplied image box.
    unfiltered_color=color if diagnostics is not None else None
    unfiltered_base=base
    unfiltered_depth=points if diagnostics is not None else None
    points, color = points[keep], color[keep]
    if not len(points) and diagnostics is None:
        return [None for _ in boxes]
    k = np.asarray(color_k,dtype=float).reshape(3,3)
    distortion = np.asarray(color_d,dtype=float).ravel()
    if (not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0
            or len(distortion) not in (0,4,5) or not np.isfinite(distortion).all()):
        raise ValueError("RGB内参或畸变模型无效")
    coeff = np.zeros(5)
    coeff[:len(distortion)] = distortion
    def project(values):
        x,y = values[:,0]/values[:,2],values[:,1]/values[:,2]
        r2 = x*x+y*y
        radial = 1+coeff[0]*r2+coeff[1]*r2*r2+coeff[4]*r2*r2*r2
        xd = x*radial+2*coeff[2]*x*y+coeff[3]*(r2+2*x*x)
        yd = y*radial+coeff[2]*(r2+2*y*y)+2*coeff[3]*x*y
        return np.column_stack((k[0,0]*xd+k[0,1]*yd+k[0,2],
                                k[1,0]*xd+k[1,1]*yd+k[1,2]))
    pixels=project(color)
    pre_pixels=project(unfiltered_color) if diagnostics is not None else None
    result = []
    for box in boxes:
        x1,y1,x2,y2 = map(float,box)
        if not all(math.isfinite(v) for v in (x1,y1,x2,y2)) or x2<=x1 or y2<=y1:
            finish("invalid_box")
            result.append(None)
            continue
        # The central area and floor rejection reduce background contamination.
        dx,dy = .12*(x2-x1), .12*(y2-y1)
        hit = ((pixels[:,0]>=x1+dx)&(pixels[:,0]<=x2-dx)&
               (pixels[:,1]>=y1+dy)&(pixels[:,1]<=y2-dy))
        subset = points[hit]
        detail={"roi_points_after_height":len(subset)}
        if pre_pixels is not None:
            pre_hit=((pre_pixels[:,0]>=x1+dx)&(pre_pixels[:,0]<=x2-dx)&
                     (pre_pixels[:,1]>=y1+dy)&(pre_pixels[:,1]<=y2-dy)&
                     (unfiltered_color[:,2]>.1))
            detail["roi_points_before_height"]=int(np.count_nonzero(pre_hit))
            heights=unfiltered_base[pre_hit,2]
            depths=unfiltered_depth[pre_hit,2]
            detail["roi_depth_quantiles"]=(np.quantile(depths,[.1,.5,.9]).tolist() if len(depths) else None)
            detail["roi_height_quantiles"]=(np.quantile(heights,[.1,.5,.9]).tolist() if len(heights) else None)
        if len(subset)<6:
            finish("insufficient_roi_depth",**detail)
            result.append(None)
            continue
        # Select the nearest coherent depth cluster, retaining robust spread.
        anchor = np.quantile(subset[:,2], .2)
        subset = subset[np.abs(subset[:,2]-anchor)<.08]
        detail["cluster_points"]=len(subset)
        if len(subset)<6:
            finish("insufficient_cluster",**detail)
            result.append(None)
            continue
        center = np.median(subset,axis=0)
        spread = float(np.quantile(np.linalg.norm(subset-center,axis=1),.8))
        detail["spread"]=spread
        if spread>.15:
            finish("depth_too_spread",**detail)
            result.append(None)
            continue
        position = transformed(center[None,:], map_from_depth)[0]
        finish("ok",**detail)
        result.append({"x":float(position[0]),"y":float(position[1]),"z":float(position[2]),
                       "uncertainty":max(.03,spread),"depth_points":len(subset)})
    return result
