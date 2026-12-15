#!/usr/bin/env python3
"""Generate graf rute GeoJSON (menempel trotoar + penyeberangan tegak lurus)
dari peta kampus OpenStreetMap (.osm) untuk Nav2 Route Server (nav2_route).

Secara default koordinat ditransformasikan ke frame `map` relatif terhadap
titik spawn awal simulasi (x=34.5, y=74.8, yaw=-1.72).
"""

import argparse
import json
import math
import os
import xml.etree.ElementTree as ET


def world_to_map(xw, yw, ox, oy, oyaw):
    dx = xw - ox
    dy = yw - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    return round(dx * c + dy * s, 3), round(-dx * s + dy * c, 3)


def override_gedung_utama_plaza(wid, pts):
    """Samakan persis geometri plaza depan Gedung Utama dengan osm_to_sdf.py."""
    x_sym = 22.1
    y_main = 9.5
    left_pt = (x_sym - 31.1, y_main)
    right_pt = (x_sym + 31.1, y_main)
    top_l = (x_sym - 5.2, 30.6)
    top_r = (x_sym + 5.2, 30.6)

    if wid == "772371554":
        return [pts[0], pts[1], pts[2], left_pt]
    if wid == "72085496":
        return [right_pt, (96.5, 9.35), (100.02, 9.38), pts[-1]]
    if wid == "1231298104":
        return [left_pt, (x_sym, y_main), right_pt]
    if wid == "613761217":
        n_arc = 14
        arc = []
        for i in range(n_arc + 1):
            u = -1.0 + 2.0 * i / n_arc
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
        return [top_l, (20.5, 58.0)] + pts[1:]
    if wid == "733827896":
        return pts[:-1] + [(31.5, 58.0), top_r]
    return pts


def subdivide_polyline(pts, max_seg_len=16.0):
    out = [pts[0]]
    for i in range(len(pts) - 1):
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        d = math.hypot(x2 - x1, y2 - y1)
        if d < 1.0:
            continue
        n = max(1, int(math.ceil(d / max_seg_len)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return out


def main():
    parser = argparse.ArgumentParser(description="Generate campus_route.geojson for nav2_route")
    default_osm = os.path.normpath(
        os.path.join(os.path.dirname(__file__), "../../robot_patrol_sim/map.osm")
    )
    default_out = os.path.normpath(
        os.path.join(os.path.dirname(__file__), "../config/campus_route.geojson")
    )
    parser.add_argument("--osm", default=default_osm, help="Path file map.osm")
    parser.add_argument("--out", default=default_out, help="Path output .geojson")
    parser.add_argument("--origin-x", type=float, default=34.5, help="Spawn X Gazebo")
    parser.add_argument("--origin-y", type=float, default=74.8, help="Spawn Y Gazebo")
    parser.add_argument("--origin-yaw", type=float, default=-1.72, help="Spawn Yaw Gazebo (rad)")
    parser.add_argument("--lane-offset", type=float, default=1.70, help="Offset jalur dari tengah jalan (m)")
    args = parser.parse_args()

    tree = ET.parse(args.osm)
    root = tree.getroot()
    b = root.find("bounds").attrib
    clat = (float(b["minlat"]) + float(b["maxlat"])) / 2.0
    clon = (float(b["minlon"]) + float(b["maxlon"])) / 2.0

    def to_xy(lat, lon):
        return (
            (lon - clon) * 111320.0 * math.cos(math.radians(clat)),
            (lat - clat) * 110540.0,
        )

    osm_nodes = {
        n.attrib["id"]: to_xy(float(n.attrib["lat"]), float(n.attrib["lon"]))
        for n in root.findall("node")
    }

    from collections import defaultdict, deque

    graph_nodes = []      # (id, xw, yw)
    node_coords = {}      # id -> (xw, yw)
    node_ways = defaultdict(set)  # id -> set(way_idx)
    graph_edges = []      # (eid, start_id, end_id, is_crossing)
    next_nid = 1
    next_eid = 1000

    def add_node(xw, yw, wid_idx, merge_radius=1.5):
        nonlocal next_nid
        for nid, nx, ny in graph_nodes:
            if math.hypot(xw - nx, yw - ny) <= merge_radius:
                node_ways[nid].add(wid_idx)
                return nid
        nid = next_nid
        next_nid += 1
        graph_nodes.append((nid, xw, yw))
        node_coords[nid] = (xw, yw)
        node_ways[nid].add(wid_idx)
        return nid

    def add_edge(u, v, bidirectional=True, is_crossing=False):
        nonlocal next_eid
        if u == v:
            return
        for _, eu, ev, _ in graph_edges:
            if eu == u and ev == v:
                break
        else:
            graph_edges.append((next_eid, u, v, is_crossing))
            next_eid += 1
        if bidirectional:
            for _, eu, ev, _ in graph_edges:
                if eu == v and ev == u:
                    break
            else:
                graph_edges.append((next_eid, v, u, is_crossing))
                next_eid += 1

    # Kumpulkan seluruh jalan service kampus dalam batas world
    for way_idx, way in enumerate(root.findall("way")):
        tags = {t.attrib["k"]: t.attrib["v"] for t in way.findall("tag")}
        if tags.get("highway") != "service":
            continue
        wid = way.attrib.get("id", "")
        raw_pts = [osm_nodes[nd.attrib["ref"]] for nd in way.findall("nd") if nd.attrib["ref"] in osm_nodes]
        if len(raw_pts) < 2:
            continue
        pts = override_gedung_utama_plaza(wid, raw_pts)
        pts = [p for p in pts if abs(p[0]) <= 210 and abs(p[1]) <= 170]
        if len(pts) < 2:
            continue
        pts = subdivide_polyline(pts, max_seg_len=6.0)
        n_pts = len(pts)

        # Hitung normal vertex halus
        v_normals = []
        for i in range(n_pts):
            nx_s, ny_s = 0.0, 0.0
            if i > 0:
                dx, dy = pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]
                L = math.hypot(dx, dy)
                if L > 1e-6:
                    nx_s += -dy / L
                    ny_s += dx / L
            if i + 1 < n_pts:
                dx, dy = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
                L = math.hypot(dx, dy)
                if L > 1e-6:
                    nx_s += -dy / L
                    ny_s += dx / L
            Ln = math.hypot(nx_s, ny_s)
            v_normals.append((nx_s / Ln, ny_s / Ln) if Ln > 1e-6 else (0.0, 1.0))

        left_ids = []
        right_ids = []
        for i in range(n_pts):
            lx = pts[i][0] + v_normals[i][0] * args.lane_offset
            ly = pts[i][1] + v_normals[i][1] * args.lane_offset
            rx = pts[i][0] - v_normals[i][0] * args.lane_offset
            ry = pts[i][1] - v_normals[i][1] * args.lane_offset
            left_ids.append(add_node(lx, ly, way_idx))
            right_ids.append(add_node(rx, ry, way_idx))

        # Sambungkan lajur kiri (menempel trotoar kiri) dan lajur kanan (menempel trotoar kanan)
        for i in range(n_pts - 1):
            add_edge(left_ids[i], left_ids[i + 1], bidirectional=True, is_crossing=False)
            add_edge(right_ids[i], right_ids[i + 1], bidirectional=True, is_crossing=False)

        # Tambahkan penyeberangan tegak lurus hanya di ujung ruas & per ~30 m
        cross_step = max(1, int(round(30.0 / 6.0)))
        for ci in range(n_pts):
            if ci in (0, n_pts - 1) or (n_pts >= 6 and ci % cross_step == 0):
                add_edge(left_ids[ci], right_ids[ci], bidirectional=True, is_crossing=True)

    # Sambungkan node dari jalan BERBEDA di persimpangan (radius 4.2 m) tanpa menyeberangi jalan yang sama
    for i in range(len(graph_nodes)):
        id_a, ax, ay = graph_nodes[i]
        for j in range(i + 1, len(graph_nodes)):
            id_b, bx, by = graph_nodes[j]
            if not node_ways[id_a].isdisjoint(node_ways[id_b]):
                continue
            d = math.hypot(bx - ax, by - ay)
            if d <= 4.2:
                add_edge(id_a, id_b, bidirectional=True, is_crossing=False)

    # Saring hanya komponen graf yang terhubung dari titik spawn agar graf bersih
    adj = defaultdict(list)
    for _, u, v, _ in graph_edges:
        adj[u].append(v)
    start_nid = min(
        graph_nodes,
        key=lambda item: math.hypot(item[1] - args.origin_x, item[2] - args.origin_y),
    )[0]
    reachable = {start_nid}
    q = deque([start_nid])
    while q:
        cur = q.popleft()
        for nb in adj[cur]:
            if nb not in reachable:
                reachable.add(nb)
                q.append(nb)

    graph_nodes = [n for n in graph_nodes if n[0] in reachable]
    graph_edges = [e for e in graph_edges if e[1] in reachable and e[2] in reachable]

    # Susun GeoJSON FeatureCollection untuk nav2_route::GeoJsonGraphFileLoader
    features = []
    for nid, xw, yw in graph_nodes:
        xm, ym = world_to_map(xw, yw, args.origin_x, args.origin_y, args.origin_yaw)
        features.append({
            "type": "Feature",
            "geometry": {"type": "Point", "coordinates": [xm, ym]},
            "properties": {"id": nid},
        })

    for eid, u, v, is_cross in graph_edges:
        ux, uy = node_coords[u]
        vx, vy = node_coords[v]
        uxm, uym = world_to_map(ux, uy, args.origin_x, args.origin_y, args.origin_yaw)
        vxm, vym = world_to_map(vx, vy, args.origin_x, args.origin_y, args.origin_yaw)
        props = {
            "id": eid,
            "startid": u,
            "endid": v,
        }
        # Beri penalti sedikit & batas kecepatan lebih pelan pada segmen penyeberangan
        if is_cross:
            props["cost"] = 6.0
            props["speed_limit"] = 0.35
        features.append({
            "type": "Feature",
            "geometry": {
                "type": "LineString",
                "coordinates": [[uxm, uym], [vxm, vym]],
            },
            "properties": props,
        })

    geojson = {
        "type": "FeatureCollection",
        "features": features,
    }

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(geojson, f, indent=2)

    print(
        f"Generated {args.out}: {len(graph_nodes)} nodes, {len(graph_edges)} directed edges "
        f"(origin=({args.origin_x}, {args.origin_y}, {args.origin_yaw}))"
    )


if __name__ == "__main__":
    main()
