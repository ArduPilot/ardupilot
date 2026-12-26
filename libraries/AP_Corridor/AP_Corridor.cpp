/*
  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#include "AP_Corridor_config.h"

#if AP_CORRIDOR_ENABLED

#include "AP_Corridor.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/crc.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

AP_Corridor *AP_Corridor::_singleton;

AP_Corridor::AP_Corridor()
{
    if (_singleton != nullptr) {
        AP_HAL::panic("Corridor must be singleton");
    }
    _singleton = this;
}

// index of the node with the given ID, or UINT16_MAX if there is none
uint16_t AP_Corridor::node_index(const Node *nodes, uint16_t num_nodes, uint16_t id)
{
    for (uint16_t i=0; i<num_nodes; i++) {
        if (nodes[i].id == id) {
            return i;
        }
    }
    return UINT16_MAX;
}

// replace the stored graph with a copy of a validated plan
bool AP_Corridor::set_graph(const Item *items, uint16_t count)
{
    uint16_t new_num_nodes = 0;
    for (uint16_t i=0; i<count; i++) {
        if (!items[i].is_edge) {
            new_num_nodes++;
        }
    }
    const uint16_t new_num_edges = count - new_num_nodes;

    uint16_t *new_first_link = NEW_NOTHROW uint16_t[new_num_nodes+1];
    Node *new_nodes = nullptr;
    Edge *new_edges = nullptr;
    Link *new_links = nullptr;
    if (new_num_nodes != 0) {
        new_nodes = NEW_NOTHROW Node[new_num_nodes];
    }
    if (new_num_edges != 0) {
        new_edges = NEW_NOTHROW Edge[new_num_edges];
        new_links = NEW_NOTHROW Link[new_num_edges];
    }
    if (new_first_link == nullptr ||
        (new_num_nodes != 0 && new_nodes == nullptr) ||
        (new_num_edges != 0 && (new_edges == nullptr || new_links == nullptr))) {
        delete[] new_first_link;
        delete[] new_nodes;
        delete[] new_edges;
        delete[] new_links;
        return false;
    }

    uint16_t n = 0;
    uint16_t e = 0;
    for (uint16_t i=0; i<count; i++) {
        if (items[i].is_edge) {
            new_edges[e++] = items[i].edge;
        } else {
            new_nodes[n++] = items[i].node;
        }
    }

    // edges may be in any order, so group them by source node for
    // routing: count the edges out of each node, then place each edge
    // after those out of earlier nodes
    for (uint16_t i=0; i<=new_num_nodes; i++) {
        new_first_link[i] = 0;
    }
    for (uint16_t i=0; i<new_num_edges; i++) {
        new_first_link[node_index(new_nodes, new_num_nodes, new_edges[i].from) + 1]++;
    }
    for (uint16_t i=0; i<new_num_nodes; i++) {
        new_first_link[i+1] += new_first_link[i];
    }
    for (uint16_t i=0; i<new_num_edges; i++) {
        // new_first_link[from] counts the edges out of from placed so
        // far, and ends up as the index of the first edge out of from+1
        const uint16_t from = node_index(new_nodes, new_num_nodes, new_edges[i].from);
        new_links[new_first_link[from]++] = Link {
            edge: i,
            to: node_index(new_nodes, new_num_nodes, new_edges[i].to),
        };
    }
    for (uint16_t i=new_num_nodes; i>0; i--) {
        new_first_link[i] = new_first_link[i-1];
    }
    new_first_link[0] = 0;

    clear();
    _nodes = new_nodes;
    _edges = new_edges;
    _links = new_links;
    _first_link = new_first_link;
    _num_nodes = new_num_nodes;
    _num_edges = new_num_edges;
    _graph_id = calc_graph_id();
    _no_route = false;
    status_changed();

    return true;
}

// remove the stored graph
void AP_Corridor::clear()
{
    delete[] _nodes;
    delete[] _edges;
    delete[] _links;
    delete[] _first_link;
    _nodes = nullptr;
    _edges = nullptr;
    _links = nullptr;
    _first_link = nullptr;
    _num_nodes = 0;
    _num_edges = 0;
    _graph_id = 0;
    _no_route = false;
    status_changed();
}

// a CRC of the graph's items, never 0
uint32_t AP_Corridor::calc_graph_id() const
{
    uint32_t crc = 0;
    for (uint16_t i=0; i<_num_nodes; i++) {
        const Node &n = _nodes[i];
        const uint8_t type = uint8_t(n.type);
        crc = crc_crc32(crc, (const uint8_t *)&n.id, sizeof(n.id));
        crc = crc_crc32(crc, &type, sizeof(type));
        crc = crc_crc32(crc, (const uint8_t *)&n.lat, sizeof(n.lat));
        crc = crc_crc32(crc, (const uint8_t *)&n.lng, sizeof(n.lng));
        crc = crc_crc32(crc, (const uint8_t *)&n.alt_cm, sizeof(n.alt_cm));
        crc = crc_crc32(crc, (const uint8_t *)&n.radius_m, sizeof(n.radius_m));
        crc = crc_crc32(crc, (const uint8_t *)&n.half_height_m, sizeof(n.half_height_m));
    }
    for (uint16_t i=0; i<_num_edges; i++) {
        const Edge &e = _edges[i];
        crc = crc_crc32(crc, (const uint8_t *)&e.from, sizeof(e.from));
        crc = crc_crc32(crc, (const uint8_t *)&e.to, sizeof(e.to));
        crc = crc_crc32(crc, (const uint8_t *)&e.cost, sizeof(e.cost));
        crc = crc_crc32(crc, (const uint8_t *)&e.half_width_m, sizeof(e.half_width_m));
        crc = crc_crc32(crc, (const uint8_t *)&e.half_height_m, sizeof(e.half_height_m));
    }
    return crc != 0 ? crc : 1;
}

bool AP_Corridor::get_node(uint16_t index, Node &node) const
{
    if (index >= _num_nodes) {
        return false;
    }
    node = _nodes[index];
    return true;
}

bool AP_Corridor::get_edge(uint16_t index, Edge &edge) const
{
    if (index >= _num_edges) {
        return false;
    }
    edge = _edges[index];
    return true;
}

bool AP_Corridor::get_item(uint16_t seq, Item &item) const
{
    if (seq < _num_nodes) {
        item.is_edge = false;
        item.node = _nodes[seq];
        return true;
    }
    item.is_edge = true;
    return get_edge(seq - _num_nodes, item.edge);
}

// weight of an edge for routing: its cost, else its 3D length
float AP_Corridor::edge_weight(uint16_t from, uint16_t to, const Edge &edge) const
{
    if (is_positive(edge.cost)) {
        return edge.cost;
    }
    const Node &a = _nodes[from];
    const Node &b = _nodes[to];
    const float horizontal = a.location().get_distance(b.location());
    const float vertical = (b.alt_cm - a.alt_cm) * 0.01f;
    return norm(horizontal, vertical);
}

// the point of segment a-b closest to the origin
static Vector3f closest_point_to_origin(const Vector3f &a, const Vector3f &b)
{
    const Vector3f ab = b - a;
    const float length_sq = ab.length_squared();
    if (!is_positive(length_sq)) {
        return a;
    }
    const float t = constrain_float(-(a * ab) / length_sq, 0, 1);
    return a + ab * t;
}

Vector3f AP_Corridor::node_offset_NEU(const Location &loc, uint16_t node) const
{
    const Node &n = _nodes[node];
    const Vector2f ne = loc.get_distance_NE(n.location());
    float loc_alt_cm = 0;
    Location loc_abs = loc;
    if (loc_abs.change_alt_frame(Location::AltFrame::ABSOLUTE)) {
        loc_alt_cm = loc_abs.alt;
    }
    return Vector3f{ne.x, ne.y, (n.alt_cm - loc_alt_cm) * 0.01f};
}

bool AP_Corridor::plan_route(const Location &loc, Route &route) const
{
    route = {};
    if (_num_nodes == 0) {
        return false;
    }

    // find how far the graph is from loc: the closest point of any
    // edge, or any node (which may have no edges)
    float entry_distance = FLT_MAX;
    for (uint16_t i=0; i<_num_nodes; i++) {
        entry_distance = MIN(entry_distance, node_offset_NEU(loc, i).length());
    }
    for (uint16_t from=0; from<_num_nodes; from++) {
        const Vector3f a = node_offset_NEU(loc, from);
        for (uint16_t i=_first_link[from]; i<_first_link[from+1]; i++) {
            const Vector3f b = node_offset_NEU(loc, _links[i].to);
            entry_distance = MIN(entry_distance, closest_point_to_origin(a, b).length());
        }
    }

    // every way of joining the graph about that close is a starting
    // point for the search.  A node can be started from directly; an
    // edge is joined part way along, costing the rest of the edge to
    // reach its destination node.  A corridor flown both ways is two
    // edges, so this lets the search choose the direction.
    const float entry_tolerance_m = 1.0;
    float *dist = NEW_NOTHROW float[_num_nodes];
    uint16_t *prev = NEW_NOTHROW uint16_t[_num_nodes];
    bool *done = NEW_NOTHROW bool[_num_nodes];
    // the link the route joins the graph on to reach each node, or
    // UINT16_MAX where it starts at a node
    uint16_t *entry_edge = NEW_NOTHROW uint16_t[_num_nodes];
    if (dist == nullptr || prev == nullptr || done == nullptr || entry_edge == nullptr) {
        delete[] dist;
        delete[] prev;
        delete[] done;
        delete[] entry_edge;
        return false;
    }
    for (uint16_t i=0; i<_num_nodes; i++) {
        dist[i] = FLT_MAX;
        prev[i] = UINT16_MAX;
        entry_edge[i] = UINT16_MAX;
    }
    for (uint16_t i=0; i<_num_nodes; i++) {
        if (node_offset_NEU(loc, i).length() <= entry_distance + entry_tolerance_m) {
            dist[i] = 0;
        }
    }
    for (uint16_t from=0; from<_num_nodes; from++) {
        const Vector3f a = node_offset_NEU(loc, from);
        for (uint16_t i=_first_link[from]; i<_first_link[from+1]; i++) {
            const Link &link = _links[i];
            const Vector3f b = node_offset_NEU(loc, link.to);
            const Vector3f p = closest_point_to_origin(a, b);
            if (p.length() > entry_distance + entry_tolerance_m) {
                continue;
            }
            const float length = (b - a).length();
            const float remaining = is_positive(length) ? (b - p).length() / length : 0;
            const float d = edge_weight(from, link.to, _edges[link.edge]) * remaining;
            if (d < dist[link.to]) {
                dist[link.to] = d;
                entry_edge[link.to] = i;
            }
        }
    }

    // Dijkstra
    while (true) {
        uint16_t u = UINT16_MAX;
        for (uint16_t i=0; i<_num_nodes; i++) {
            if (!done[i] && dist[i] < FLT_MAX && (u == UINT16_MAX || dist[i] < dist[u])) {
                u = i;
            }
        }
        if (u == UINT16_MAX) {
            break;
        }
        done[u] = true;
        for (uint16_t i=_first_link[u]; i<_first_link[u+1]; i++) {
            const Link &link = _links[i];
            const float d = dist[u] + edge_weight(u, link.to, _edges[link.edge]);
            if (d < dist[link.to]) {
                dist[link.to] = d;
                prev[link.to] = u;
                entry_edge[link.to] = entry_edge[u];
            }
        }
    }

    // choose the landing site: the cheapest nest, else the cheapest
    // divert site, else the cheapest ditch site
    uint16_t site = UINT16_MAX;
    for (const NodeType type : { NodeType::NEST, NodeType::DIVERT_SITE, NodeType::DITCH_SITE }) {
        for (uint16_t i=0; i<_num_nodes; i++) {
            if (_nodes[i].type != type || !(dist[i] < FLT_MAX)) {
                continue;
            }
            if (site == UINT16_MAX || dist[i] < dist[site]) {
                site = i;
            }
        }
        if (site != UINT16_MAX) {
            break;
        }
    }

    bool ret = false;
    if (site != UINT16_MAX) {
        // count the nodes on the path, back from the site
        uint16_t count = 0;
        uint16_t first = site;
        for (uint16_t n=site; n!=UINT16_MAX; n=prev[n]) {
            count++;
            first = n;
        }
        // the route joins at a point part way along an edge unless
        // that point is the edge's destination
        Location entry;
        bool have_entry = false;
        const uint16_t join_link = entry_edge[first];
        if (join_link != UINT16_MAX) {
            // first is the destination of the link
            const Edge &e = _edges[_links[join_link].edge];
            const Vector3f a = node_offset_NEU(loc, node_index(_nodes, _num_nodes, e.from));
            const Vector3f b = node_offset_NEU(loc, first);
            const Vector3f p = closest_point_to_origin(a, b);
            if ((b - p).length() > entry_tolerance_m) {
                entry = loc;
                if (entry.change_alt_frame(Location::AltFrame::ABSOLUTE)) {
                    entry.offset(p.x, p.y);
                    entry.alt += p.z * 100;
                    have_entry = true;
                }
            }
        }

        const uint16_t num_points = count + (have_entry ? 1 : 0);
        route.points = NEW_NOTHROW Location[num_points];
        route.node_ids = NEW_NOTHROW uint16_t[num_points];
        if (route.points != nullptr && route.node_ids != nullptr) {
            uint16_t i = num_points;
            for (uint16_t n=site; n!=UINT16_MAX; n=prev[n]) {
                i--;
                route.points[i] = _nodes[n].location();
                route.node_ids[i] = _nodes[n].id;
            }
            if (have_entry) {
                route.points[0] = entry;
                route.node_ids[0] = 0;
            }
            route.num_points = num_points;
            route.site = _nodes[site].id;
            route.site_type = _nodes[site].type;
            route.cost = dist[site];
            route.entry_distance_m = entry_distance;
            ret = true;
        } else {
            free_route(route);
        }
    }

    delete[] dist;
    delete[] prev;
    delete[] done;
    delete[] entry_edge;
    return ret;
}

// free the arrays of a route from plan_route
void AP_Corridor::free_route(Route &route)
{
    delete[] route.points;
    delete[] route.node_ids;
    route = {};
}

// record the route the vehicle is following, for CORRIDOR_STATUS
void AP_Corridor::set_active_route(const Route *route, uint16_t target)
{
    if (route == _active_route && target == _route_target) {
        return;
    }
    _active_route = route;
    _route_target = target;
    if (route != nullptr) {
        _no_route = false;
    }
    status_changed();
}

// record that no route could be found, for CORRIDOR_STATUS
void AP_Corridor::set_no_route()
{
    _active_route = nullptr;
    _no_route = true;
    status_changed();
}

// send CORRIDOR_STATUS on every link now
void AP_Corridor::status_changed() const
{
#if HAL_GCS_ENABLED
    gcs().send_message(MSG_CORRIDOR_STATUS);
#endif
}

#if HAL_GCS_ENABLED
// send CORRIDOR_STATUS on chan
void AP_Corridor::send_status(mavlink_channel_t chan)
{
    if (_no_route && !hal.util->get_soft_armed()) {
        _no_route = false;
    }

    MAV_CORRIDOR_STATE state;
    uint16_t destination = 0;
    uint16_t previous = 0;
    uint16_t route_ids[32] {};
    if (_active_route != nullptr) {
        const Route &route = *_active_route;
        state = _route_target == 0 ? MAV_CORRIDOR_STATE_JOINING : MAV_CORRIDOR_STATE_FOLLOWING;
        destination = route.site;
        if (_route_target > 0) {
            previous = route.node_ids[_route_target-1];
        }
        // the entry point is not a node, so is not listed
        uint8_t count = 0;
        for (uint16_t i=_route_target; i<route.num_points && count<ARRAY_SIZE(route_ids); i++) {
            if (route.node_ids[i] != 0) {
                route_ids[count++] = route.node_ids[i];
            }
        }
    } else if (_no_route) {
        state = MAV_CORRIDOR_STATE_NO_ROUTE;
    } else if (_num_nodes == 0) {
        state = MAV_CORRIDOR_STATE_NO_GRAPH;
    } else {
        state = MAV_CORRIDOR_STATE_IDLE;
    }

    mavlink_msg_corridor_status_send(
        chan,
        _graph_id,
        destination,
        previous,
        state,
        route_ids);
}
#endif  // HAL_GCS_ENABLED

namespace AP {

AP_Corridor *corridor()
{
    return AP_Corridor::get_singleton();
}

};

#endif  // AP_CORRIDOR_ENABLED
