#!/usr/bin/env python3
"""Konversi file OpenStreetMap (.osm) menjadi Gazebo Harmonic SDF world.

Tata jalan & trotoar area kampus Politeknik Negeri Batam:
1. Jalan di depan Gedung Utama dibuat simetris terhadap sumbu tengah Gedung Utama (x = 22.1).
2. Seluruh segmen jalan tersambung mulus dengan silinder sambungan di tikungan & persimpangan.
3. Trotoar (tinggi 14 cm, lebar 1.5 m) dibuat kontinyu sepanjang kurva jalan dan
   ujung-ujung trotoar di sudut/tikungan otomatis disambung menyatu selama tidak memotong jalan.
"""

import math
import os
import xml.etree.ElementTree as ET


def point_to_seg_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-9:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def point_in_poly(px, py, poly):
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / ((yj - yi) + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def oriented_bbox(points):
    if len(points) < 3:
        return None
    best = None
    for i in range(len(points) - 1):
        dx = points[i + 1][0] - points[i][0]
        dy = points[i + 1][1] - points[i][1]
        if dx * dx + dy * dy < 1e-6:
            continue
        ang = math.atan2(dy, dx)
        ca, sa = math.cos(-ang), math.sin(-ang)
        xs = [p[0] * ca - p[1] * sa for p in points]
        ys = [p[0] * sa + p[1] * ca for p in points]
        lx = max(xs) - min(xs)
        ly = max(ys) - min(ys)
        area = lx * ly
        if best is None or area < best[0]:
            rcx = (max(xs) + min(xs)) / 2.0
            rcy = (max(ys) + min(ys)) / 2.0
            cx = rcx * math.cos(ang) - rcy * math.sin(ang)
            cy = rcx * math.sin(ang) + rcy * math.cos(ang)
            best = (area, cx, cy, max(lx, 0.5), max(ly, 0.5), ang)
    return best[1:] if best else None


def box_el(name, cx, cy, cz, sx, sy, sz, yaw, rgb, collision=True):
    r, g, b = rgb
    pose = f"{cx:.2f} {cy:.2f} {cz:.3f} 0 0 {yaw:.4f}"
    out = []
    if collision:
        out.append(
            f'        <collision name="c_{name}"><pose>{pose}</pose>'
            f'<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>'
            f'</collision>\n'
        )
    out.append(
        f'        <visual name="v_{name}"><pose>{pose}</pose>'
        f'<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>'
        f'<material><ambient>{r*0.75:.2f} {g*0.75:.2f} {b*0.75:.2f} 1</ambient>'
        f'<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>'
        f'</visual>\n'
    )
    return "".join(out)


def cyl_el(name, cx, cy, cz, radius, length, rgb, collision=True):
    r, g, b = rgb
    pose = f"{cx:.2f} {cy:.2f} {cz:.3f} 0 0 0"
    out = []
    if collision:
        out.append(
            f'        <collision name="c_{name}"><pose>{pose}</pose>'
            f'<geometry><cylinder><radius>{radius:.2f}</radius><length>{length:.3f}</length></cylinder></geometry>'
            f'</collision>\n'
        )
    out.append(
        f'        <visual name="v_{name}"><pose>{pose}</pose>'
        f'<geometry><cylinder><radius>{radius:.2f}</radius><length>{length:.3f}</length></cylinder></geometry>'
        f'<material><ambient>{r*0.75:.2f} {g*0.75:.2f} {b*0.75:.2f} 1</ambient>'
        f'<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>'
        f'</visual>\n'
    )
    return "".join(out)


def lamp_el(name, x, y):
    return (
        f'        <collision name="c_lp_{name}"><pose>{x:.2f} {y:.2f} 1.6 0 0 0</pose>'
        f'<geometry><cylinder><radius>0.07</radius><length>3.2</length></cylinder></geometry></collision>\n'
        f'        <visual name="v_lp_{name}"><pose>{x:.2f} {y:.2f} 1.6 0 0 0</pose>'
        f'<geometry><cylinder><radius>0.07</radius><length>3.2</length></cylinder></geometry>'
        f'<material><diffuse>0.32 0.34 0.38 1</diffuse></material></visual>\n'
        f'        <visual name="v_lph_{name}"><pose>{x:.2f} {y:.2f} 3.25 0 0 0</pose>'
        f'<geometry><box><size>0.35 0.18 0.08</size></box></geometry>'
        f'<material><diffuse>0.92 0.90 0.70 1</diffuse></material></visual>\n'
    )


def tree_el(name, x, y):
    return (
        f'        <collision name="c_tr_{name}"><pose>{x:.2f} {y:.2f} 0.9 0 0 0</pose>'
        f'<geometry><cylinder><radius>0.16</radius><length>1.8</length></cylinder></geometry></collision>\n'
        f'        <visual name="v_tr_{name}"><pose>{x:.2f} {y:.2f} 0.9 0 0 0</pose>'
        f'<geometry><cylinder><radius>0.16</radius><length>1.8</length></cylinder></geometry>'
        f'<material><diffuse>0.42 0.28 0.16 1</diffuse></material></visual>\n'
        f'        <visual name="v_lf_{name}"><pose>{x:.2f} {y:.2f} 2.4 0 0 0</pose>'
        f'<geometry><sphere><radius>0.95</radius></sphere></geometry>'
        f'<material><diffuse>0.18 0.48 0.18 1</diffuse></material></visual>\n'
    )


def resample_polyline(pts, step=1.5):
    """Subdivide polyline menjadi titik-titik berjarak seragam sambil mempertahankan node belokan."""
    out = [pts[0]]
    for i in range(len(pts) - 1):
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        d = math.hypot(x2 - x1, y2 - y1)
        if d < 0.2:
            continue
        n = max(1, int(math.ceil(d / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return out


def ray_intersection(p1, d1, p2, d2):
    """Hitung titik potong 2 garis (p1 + t*d1) dan (p2 + u*d2), None jika sejajar."""
    det = d1[0] * (-d2[1]) - d1[1] * (-d2[0])
    if abs(det) < 1e-4:
        return None
    rhs_x = p2[0] - p1[0]
    rhs_y = p2[1] - p1[1]
    t = (rhs_x * (-d2[1]) - rhs_y * (-d2[0])) / det
    return (p1[0] + t * d1[0], p1[1] + t * d1[1])


def override_gedung_utama_plaza(wid, pts):
    """Buat jalan di depan Gedung Utama simetris terhadap sumbu x = 22.1."""
    x_sym = 22.1
    y_main = 9.5
    left_pt = (x_sym - 31.1, y_main)   # (-9.0, 9.5)
    right_pt = (x_sym + 31.1, y_main)  # (53.2, 9.5)
    top_l = (x_sym - 5.2, 30.6)        # (16.9, 30.6)
    top_r = (x_sym + 5.2, 30.6)        # (27.3, 30.6)

    if wid == "772371554":
        return [pts[0], pts[1], pts[2], left_pt]
    if wid == "72085496":
        return [right_pt, (96.5, 9.35), (100.02, 9.38), pts[-1]]
    if wid == "1231298104":
        return [left_pt, (x_sym, y_main), right_pt]
    if wid == "613761217":
        # Kurva U simetris berbentuk semi-elips tepat di depan Gedung Utama (turun sampai y = -11.5)
        n_arc = 22
        arc = []
        for i in range(n_arc + 1):
            u = -1.0 + 2.0 * i / n_arc  # -1 .. +1
            px = x_sym + u * 31.1
            py = y_main - 21.0 * math.cos(0.5 * math.pi * u)
            arc.append((px, py))
        return arc
    if wid == "1231298096":
        return [left_pt, top_l]
    if wid == "1231298097":
        return [top_r, right_pt]
    if wid == "1231298095":
        return [top_r, top_l]
    if wid == "733827895":
        # Sambung mulus dari top_l (16.9, 30.6) ke jalur utara eksisting
        return [top_l, (20.5, 58.0)] + pts[1:]
    if wid == "733827896":
        # Sambung mulus dari jalur utara eksisting ke top_r (27.3, 30.6)
        return pts[:-1] + [(31.5, 58.0), top_r]
    return pts


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    osm_path = os.path.join(pkg_dir, "map.osm")
    out_path = os.path.join(pkg_dir, "worlds", "campus_polibatam.sdf")

    tree = ET.parse(osm_path)
    root = tree.getroot()
    bounds = root.find("bounds").attrib
    clat = (float(bounds["minlat"]) + float(bounds["maxlat"])) / 2.0
    clon = (float(bounds["minlon"]) + float(bounds["maxlon"])) / 2.0

    def to_xy(lat, lon):
        return (
            (lon - clon) * 111320.0 * math.cos(math.radians(clat)),
            (lat - clat) * 110540.0,
        )

    nodes = {
        n.attrib["id"]: to_xy(float(n.attrib["lat"]), float(n.attrib["lon"]))
        for n in root.findall("node")
    }

    buildings_polys = []
    parking_polys = []
    areas_xml = []
    buildings_xml = []

    all_road_segs = []   # (way_id, seg_id, x1, y1, x2, y2, w, h, col, has_sw)
    campus_ways = []     # (way_id, pts, w)
    road_joints = {}     # (round(x,2), round(y,2)) -> (x, y, max_w, max_h, col)

    idx = 0
    way_idx = 0
    for way in root.findall("way"):
        way_idx += 1
        osm_wid = way.attrib.get("id", str(way_idx))
        tags = {t.attrib["k"]: t.attrib["v"] for t in way.findall("tag")}
        pts = [nodes[nd.attrib["ref"]] for nd in way.findall("nd") if nd.attrib["ref"] in nodes]
        if len(pts) < 2:
            continue

        # 1. Gedung Kampus
        if "building" in tags and len(pts) >= 3:
            obb = oriented_bbox(pts)
            if obb:
                cx, cy, sx, sy, yaw = obb
                if abs(cx) < 240 and abs(cy) < 200:
                    buildings_polys.append(pts)
                    levels = float(tags.get("building:levels", "2"))
                    height = max(4.0, levels * 3.5)
                    name_low = tags.get("name", "").lower()
                    color = (0.84, 0.80, 0.72) if "utama" in name_low else (0.72, 0.68, 0.62)
                    idx += 1
                    buildings_xml.append(
                        box_el(f"bld_{idx}", cx, cy, height / 2.0, sx, sy, height, yaw, color, collision=True)
                    )
            continue

        # 2. Parkiran / Taman / Lapangan
        lu = tags.get("landuse") or tags.get("leisure") or tags.get("amenity")
        hw = tags.get("highway")
        if (lu in ("parking", "motorcycle_parking", "park", "garden", "pitch") or hw == "services") and len(pts) >= 3:
            obb = oriented_bbox(pts)
            if obb:
                cx, cy, sx, sy, yaw = obb
                if abs(cx) < 240 and abs(cy) < 200 and sx < 180 and sy < 180:
                    idx += 1
                    is_parking = ("parking" in (lu or "")) or (hw == "services")
                    if is_parking:
                        if hw == "services":
                            parking_polys.append(pts)
                        color = (0.28, 0.28, 0.31)
                        z_h = 0.010
                    else:
                        color = (0.20, 0.50, 0.20)
                        z_h = 0.004
                    areas_xml.append(
                        box_el(f"area_{idx}", cx, cy, z_h / 2.0, sx, sy, z_h, yaw, color, collision=False)
                    )
            continue

        # 3. Jalan Raya, Jalan Kampus, & Jalur Pejalan Kaki
        if hw:
            pts = override_gedung_utama_plaza(osm_wid, pts)

            if hw in ("trunk", "secondary"):
                w, h, col, sw = 10.5, 0.012, (0.14, 0.14, 0.16), False
            elif hw == "trunk_link":
                w, h, col, sw = 6.5, 0.014, (0.15, 0.15, 0.17), False
            elif hw == "service":
                w, h, col, sw = 5.4, 0.018, (0.21, 0.21, 0.24), True
            elif hw == "footway":
                w, h, col, sw = 1.8, 0.038, (0.62, 0.62, 0.58), False
            else:
                continue

            filtered_pts = [pts[0]]
            for p in pts[1:]:
                if math.hypot(p[0] - filtered_pts[-1][0], p[1] - filtered_pts[-1][1]) >= 0.35:
                    filtered_pts.append(p)
            if len(filtered_pts) < 2:
                continue

            if sw:
                campus_ways.append((way_idx, filtered_pts, w))

            for i in range(len(filtered_pts) - 1):
                x1, y1 = filtered_pts[i]
                x2, y2 = filtered_pts[i + 1]
                if max(abs(x1), abs(x2)) > 245 or max(abs(y1), abs(y2)) > 205:
                    continue
                all_road_segs.append((way_idx, i, x1, y1, x2, y2, w, h, col, sw))

                for vx, vy in ((x1, y1), (x2, y2)):
                    key = (round(vx, 2), round(vy, 2))
                    prev = road_joints.get(key)
                    if prev is None or h > prev[3]:
                        road_joints[key] = (vx, vy, w, h, col)

    # Render seluruh segmen jalan + sambungan silinder halus di tikungan/simpang
    roads_xml = []
    markings_xml = []
    for _, _, x1, y1, x2, y2, w, h, col, has_sw in all_road_segs:
        mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        seg_len = math.hypot(x2 - x1, y2 - y1)
        yaw = math.atan2(y2 - y1, x2 - x1)
        idx += 1
        roads_xml.append(
            box_el(f"rd_{idx}", mx, my, h / 2.0, seg_len, w, h, yaw, col, collision=False)
        )
        if has_sw and seg_len >= 7.0:
            tx, ty = (x2 - x1) / seg_len, (y2 - y1) / seg_len
            d = 3.5
            while d < seg_len - 3.0:
                kx, ky = x1 + tx * d, y1 + ty * d
                idx += 1
                markings_xml.append(
                    box_el(f"mk_{idx}", kx, ky, h + 0.001, 1.8, 0.12, 0.002, yaw, (0.88, 0.88, 0.88), collision=False)
                )
                d += 6.0

    for vx, vy, w, h, col in road_joints.values():
        idx += 1
        roads_xml.append(
            cyl_el(f"rj_{idx}", vx, vy, h / 2.0, w / 2.0, h, col, collision=False)
        )

    # Render Trotoar Kontinyu & Menyatu Antar-Sudut
    curb_w = 1.5
    curb_h = 0.14   # Tinggi trotoar realistis 14 cm (terdeteksi lewat Grid/MaxGroundHeight di RTAB-Map)
    curb_color = (0.68, 0.67, 0.62)
    sidewalks_xml = []
    props_xml = []
    prop_positions = []

    def is_valid_curb_point(px, py, cur_wid=None):
        if abs(px) > 235 or abs(py) > 195:
            return False
        for r_wid, _, rx1, ry1, rx2, ry2, rw, _, _, _ in all_road_segs:
            d = point_to_seg_dist(px, py, rx1, ry1, rx2, ry2)
            # Jarak minimum pusat trotoar (lebar 1.5m -> r=0.75m) ke tengah aspal (r=rw/2):
            # - Jalan lain / sudut simpang: tepat di tepi aspal (rw/2 + 0.73) agar sudut 90/45 deg bisa menyatu
            # - Jalan induk sendiri: beri toleransi 0.15m untuk belokan halus
            min_clear = (rw / 2.0 + curb_w / 2.0 - 0.15) if (r_wid == cur_wid) else (rw / 2.0 + curb_w / 2.0 - 0.02)
            if d < min_clear:
                return False
        for poly in parking_polys:
            if point_in_poly(px, py, poly):
                return False
        for poly in buildings_polys:
            if point_in_poly(px, py, poly):
                return False
        return True

    def is_valid_curb_line(p1, p2):
        dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        n_chk = max(3, int(math.ceil(dist / 0.8)))
        for s in range(n_chk + 1):
            t = s / n_chk
            qx = p1[0] + t * (p2[0] - p1[0])
            qy = p1[1] + t * (p2[1] - p1[1])
            if not is_valid_curb_point(qx, qy, cur_wid=None):
                return False
        return True

    def emit_curb_polyline(pts_list, side_sign=1.0, add_props=True):
        nonlocal idx
        if len(pts_list) < 2:
            return
        # Gabungkan titik-titik yang segaris (deviasi < 5 cm) agar SDF ringan & tidak pecah-pecah
        simplified = [pts_list[0]]
        for i in range(1, len(pts_list) - 1):
            ax, ay = simplified[-1]
            bx, by = pts_list[i]
            cx, cy = pts_list[i + 1]
            if math.hypot(bx - ax, by - ay) < 0.25:
                continue
            if point_to_seg_dist(bx, by, ax, ay, cx, cy) < 0.05:
                continue
            simplified.append((bx, by))
        if math.hypot(pts_list[-1][0] - simplified[-1][0], pts_list[-1][1] - simplified[-1][1]) >= 0.2:
            simplified.append(pts_list[-1])
        if len(simplified) < 2:
            return

        for i in range(len(simplified) - 1):
            x1, y1 = simplified[i]
            x2, y2 = simplified[i + 1]
            seg_l = math.hypot(x2 - x1, y2 - y1)
            if seg_l < 0.2:
                continue
            bx, by = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            yaw = math.atan2(y2 - y1, x2 - x1)
            idx += 1
            sidewalks_xml.append(
                box_el(f"sw_{idx}", bx, by, curb_h / 2.0, seg_l, curb_w, curb_h, yaw, curb_color, collision=True)
            )
            # Sambungan silinder di setiap vertex agar sudut kurva menyatu mulus
            idx += 1
            sidewalks_xml.append(
                cyl_el(f"swc_{idx}", x1, y1, curb_h / 2.0, curb_w / 2.0, curb_h, curb_color, collision=True)
            )
            if i == len(simplified) - 2:
                idx += 1
                sidewalks_xml.append(
                    cyl_el(f"swc_{idx}", x2, y2, curb_h / 2.0, curb_w / 2.0, curb_h, curb_color, collision=True)
                )

            if add_props and seg_l >= 1.2:
                nx_e, ny_e = -math.sin(yaw), math.cos(yaw)
                px = bx + nx_e * (curb_w * 0.25) * side_sign
                py = by + ny_e * (curb_w * 0.25) * side_sign
                if is_valid_curb_point(px, py) and all(math.hypot(px - qx, py - qy) > 15.0 for qx, qy in prop_positions):
                    prop_positions.append((px, py))
                    idx += 1
                    if len(prop_positions) % 2 == 1:
                        props_xml.append(lamp_el(f"p_{idx}", px, py))
                    else:
                        props_xml.append(tree_el(f"p_{idx}", px, py))

    exposed_endpoints = []  # (x, y, out_dx, out_dy) untuk menyambung trotoar antar-jalan di sudut

    for cur_wid, raw_pts, w in campus_ways:
        pts = resample_polyline(raw_pts, step=1.4)
        n_pts = len(pts)
        if n_pts < 2:
            continue
        curb_off = w / 2.0 + curb_w / 2.0 + 0.05  # 3.50 m dari tengah jalan

        # Hitung normal vertex halus sepanjang seluruh jalan (bukan per segmen)
        v_normals = []
        for i in range(n_pts):
            nx_sum, ny_sum = 0.0, 0.0
            if i > 0:
                dx, dy = pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]
                L = math.hypot(dx, dy)
                if L > 1e-6:
                    nx_sum += -dy / L
                    ny_sum += dx / L
            if i + 1 < n_pts:
                dx, dy = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
                L = math.hypot(dx, dy)
                if L > 1e-6:
                    nx_sum += -dy / L
                    ny_sum += dx / L
            L_n = math.hypot(nx_sum, ny_sum)
            v_normals.append((nx_sum / L_n, ny_sum / L_n) if L_n > 1e-6 else (0.0, 1.0))

        for side in (1.0, -1.0):
            offset_pts = [
                (pts[i][0] + v_normals[i][0] * curb_off * side, pts[i][1] + v_normals[i][1] * curb_off * side)
                for i in range(n_pts)
            ]
            valid_v = [is_valid_curb_point(px, py, cur_wid) for (px, py) in offset_pts]

            # Kumpulkan run vertex valid kontinyu sepanjang kurva jalan
            i = 0
            while i < n_pts:
                if not valid_v[i]:
                    i += 1
                    continue
                j = i
                while j + 1 < n_pts and valid_v[j + 1]:
                    j += 1
                run_pts = offset_pts[i:j + 1]
                run_len = sum(
                    math.hypot(run_pts[k + 1][0] - run_pts[k][0], run_pts[k + 1][1] - run_pts[k][1])
                    for k in range(len(run_pts) - 1)
                )
                if len(run_pts) >= 2 and run_len >= 2.2:
                    emit_curb_polyline(run_pts, side_sign=side, add_props=True)
                    # Simpan kedua ujung terbuka untuk disambungkan dengan trotoar jalan lain di sudut
                    dx_s = run_pts[0][0] - run_pts[1][0]
                    dy_s = run_pts[0][1] - run_pts[1][1]
                    Ls = math.hypot(dx_s, dy_s)
                    if Ls > 1e-6:
                        exposed_endpoints.append((run_pts[0][0], run_pts[0][1], dx_s / Ls, dy_s / Ls))

                    dx_e = run_pts[-1][0] - run_pts[-2][0]
                    dy_e = run_pts[-1][1] - run_pts[-2][1]
                    Le = math.hypot(dx_e, dy_e)
                    if Le > 1e-6:
                        exposed_endpoints.append((run_pts[-1][0], run_pts[-1][1], dx_e / Le, dy_e / Le))
                i = j + 1

    # Sambungkan ujung-ujung trotoar yang bertetangga di sudut/tikungan (tanpa memotong jalan!)
    pairs = []
    n_ep = len(exposed_endpoints)
    for a in range(n_ep):
        ax, ay, adx, ady = exposed_endpoints[a]
        for b in range(a + 1, n_ep):
            bx, by, bdx, bdy = exposed_endpoints[b]
            d = math.hypot(bx - ax, by - ay)
            if 0.05 <= d <= 10.0:
                pairs.append((d, a, b))
    pairs.sort()

    connected_ep = set()
    corner_count = 0
    for d, a, b in pairs:
        if a in connected_ep or b in connected_ep:
            continue
        ax, ay, adx, ady = exposed_endpoints[a]
        bx, by, bdx, bdy = exposed_endpoints[b]

        # Cek titik potong siku sudut untuk tikungan L/V yang rapi
        corner = ray_intersection((ax, ay), (adx, ady), (bx, by), (bdx, bdy))
        if corner is not None:
            cx, cy = corner
            dc1 = math.hypot(cx - ax, cy - ay)
            dc2 = math.hypot(cx - bx, cy - by)
            dot1 = (cx - ax) * adx + (cy - ay) * ady
            dot2 = (cx - bx) * bdx + (cy - by) * bdy
            if 0.1 <= dc1 <= 8.0 and 0.1 <= dc2 <= 8.0 and dot1 > 0 and dot2 > 0:
                if is_valid_curb_line((ax, ay), (cx, cy)) and is_valid_curb_line((cx, cy), (bx, by)):
                    emit_curb_polyline([(ax, ay), (cx, cy), (bx, by)], add_props=False)
                    connected_ep.add(a)
                    connected_ep.add(b)
                    corner_count += 1
                    continue

        # Jika hampir lurus/sejajar, sambungkan langsung apabila bebas dari jalan
        if is_valid_curb_line((ax, ay), (bx, by)):
            emit_curb_polyline([(ax, ay), (bx, by)], add_props=False)
            connected_ep.add(a)
            connected_ep.add(b)
            corner_count += 1

    sdf_header = """<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="campus_polibatam">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.70 0.70 0.75 1.0</ambient>
      <background>0.55 0.75 0.95 1.0</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 40 0 0 0</pose>
      <diffuse>0.95 0.92 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry>
          <material>
            <ambient>0.24 0.38 0.19 1</ambient>
            <diffuse>0.28 0.45 0.22 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name="campus_environment">
      <static>true</static>
      <link name="campus_link">
"""
    sdf_footer = """      </link>
    </model>

    <!-- Box rintangan uji obstacle avoidance di lajur kiri jalan masuk (16.8 m di depan start) -->
    <model name="obstacle_test_box">
      <static>true</static>
      <pose>33.10 58.00 0.368 0 0 -1.72</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>0.85 0.85 0.70</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>0.85 0.85 0.70</size></box></geometry>
          <material>
            <ambient>0.75 0.25 0.05 1</ambient>
            <diffuse>0.95 0.35 0.08 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
"""

    all_xml = areas_xml + roads_xml + markings_xml + sidewalks_xml + buildings_xml + props_xml
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(sdf_header)
        f.writelines(all_xml)
        f.write(sdf_footer)

    print(
        f"Generated {out_path}:\n"
        f"  areas={len(areas_xml)}, roads={len(roads_xml)}, markings={len(markings_xml)}, "
        f"sidewalks={len(sidewalks_xml)} (corners_joined={corner_count}), "
        f"buildings={len(buildings_xml)}, props={len(props_xml)}"
    )


if __name__ == "__main__":
    main()
