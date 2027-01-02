/*
  AP_Corridor - storage for a flight corridor graph

  A corridor graph is a set of nodes (3D points, some of which are
  landing sites) connected by directed edges (approved flight
  segments).  Nodes have IDs, which edges use to refer to them.  Each
  node is an upright cylinder around its location and each edge a
  box-section tube around the segment between its two nodes.

  The graph is transferred using the mission protocol with
  MAV_MISSION_TYPE_CORRIDOR; see MissionItemProtocol_Corridor.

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
#pragma once

#include "AP_Corridor_config.h"

#if AP_CORRIDOR_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <GCS_MAVLink/GCS_config.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

class AP_Corridor
{
public:
    AP_Corridor();

    CLASS_NO_COPY(AP_Corridor);

    static AP_Corridor *get_singleton() { return _singleton; }

    // values match MAV_CORRIDOR_NODE_TYPE
    enum class NodeType : uint8_t {
        WAYPOINT = 0,
        NEST = 1,
        DIVERT_SITE = 2,
        DITCH_SITE = 3,
    };

    struct Node {
        int32_t lat;        // degE7
        int32_t lng;        // degE7
        int32_t alt_cm;     // AMSL
        float radius_m;     // horizontal radius, 0 if unspecified
        float half_height_m;  // vertical half-height, 0 if unspecified
        uint16_t id;        // unique within the graph, never 0
        NodeType type;

        Location location() const {
            return Location{lat, lng, alt_cm, Location::AltFrame::ABSOLUTE};
        }
    };

    struct Edge {
        uint16_t from;      // node ID
        uint16_t to;        // node ID
        float cost;         // 0 means use the distance between the nodes
        float half_width_m;   // horizontal half-width, 0 if unspecified
        float half_height_m;  // vertical half-height, 0 if unspecified
    };

    // one item of a graph in upload order; nodes precede edges, which
    // refer to them by ID
    struct Item {
        bool is_edge;
        union {
            Node node;
            Edge edge;
        };
    };

    // replace the stored graph with a copy of items, which must
    // already have been validated: node IDs are unique and every edge
    // refers to two different nodes.  Returns false (leaving the
    // stored graph unchanged) if memory could not be allocated
    bool set_graph(const Item *items, uint16_t count) WARN_IF_UNUSED;

    // remove the stored graph
    void clear();

    uint16_t num_nodes() const { return _num_nodes; }
    uint16_t num_edges() const { return _num_edges; }
    uint16_t num_items() const { return _num_nodes + _num_edges; }
    uint16_t max_items() const { return AP_CORRIDOR_MAX_ITEMS; }

    bool get_node(uint16_t index, Node &node) const WARN_IF_UNUSED;
    bool get_edge(uint16_t index, Edge &edge) const WARN_IF_UNUSED;

    // get an item by its upload sequence number
    bool get_item(uint16_t seq, Item &item) const WARN_IF_UNUSED;

    // a route from a location to a landing site along the graph
    struct Route {
        Location *points;       // entry point (if not a node), then nodes
        uint16_t *node_ids;     // node ID of each point, 0 for the entry point
        uint16_t num_points;
        uint16_t site;          // node ID of the landing site
        NodeType site_type;
        float entry_distance_m; // from the location to the first point
        float cost;             // route weight from the first point
    };

    // plan a route from loc onto the graph and along it to a landing
    // site.  The vehicle joins the graph at the closest point of the
    // nearest edge (or node), then takes the cheapest path to a nest;
    // failing that, to a divert site; failing that, to a ditch site.
    // Ties go to the node uploaded first.  The route's arrays are
    // allocated here and must be freed with free_route().  Returns
    // false if no landing site can be reached.
    bool plan_route(const Location &loc, Route &route) const WARN_IF_UNUSED;
    static void free_route(Route &route);

    // the route the vehicle is following, for CORRIDOR_STATUS: it is
    // flying to route->points[target], and target is
    // route->num_points once it has reached the end.  route must stay
    // valid until this is next called; nullptr means the vehicle is
    // not following a route
    void set_active_route(const Route *route, uint16_t target);

    // a route was requested but none could be found.  This is reported
    // until a route is followed, the graph changes or the vehicle
    // disarms
    void set_no_route();

    // identifies the stored graph, changing when it changes; 0 if
    // there is no graph
    uint32_t graph_id() const { return _graph_id; }

#if HAL_GCS_ENABLED
    void send_status(mavlink_channel_t chan);
#endif

private:
    static AP_Corridor *_singleton;

    // nodes and edges in upload order
    Node *_nodes;
    Edge *_edges;
    uint16_t _num_nodes;
    uint16_t _num_edges;

    // the edges out of each node, for routing: the edges out of node
    // n are _links[_first_link[n]] up to _links[_first_link[n+1]]
    struct Link {
        uint16_t edge;      // index into _edges
        uint16_t to;        // index of the destination node
    };
    Link *_links;
    uint16_t *_first_link;

    // index of the node with the given ID, or UINT16_MAX if there is none
    static uint16_t node_index(const Node *nodes, uint16_t num_nodes, uint16_t id);

    uint32_t _graph_id;
    uint32_t calc_graph_id() const;

    const Route *_active_route;
    uint16_t _route_target;
    bool _no_route;

    // send CORRIDOR_STATUS now, as it has changed
    void status_changed() const;

    // weight of an edge between two nodes (by index) for routing: its
    // cost if it has one, otherwise the 3D distance between its nodes
    float edge_weight(uint16_t from, uint16_t to, const Edge &edge) const;

    // position of node relative to loc, metres north/east/up
    Vector3f node_offset_NEU(const Location &loc, uint16_t node) const;
};

namespace AP {
    AP_Corridor *corridor();
};

#endif  // AP_CORRIDOR_ENABLED
