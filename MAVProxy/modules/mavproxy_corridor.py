'''
flight corridor graph handling via MissionItemProtocol

A corridor graph (MAV_MISSION_TYPE_CORRIDOR,
https://github.com/mavlink/mavlink/issues/2646, definitions from
mavlink/mavlink#2628) is a set of nodes, each an upright cylinder around
a point, connected by directed edges, each a box-section tube around the
segment between two nodes.  Nodes have IDs, which edges use to refer to
them.  All nodes are uploaded before all edges.

The vehicle reports the graph it holds and the route it is flying along
it in CORRIDOR_STATUS: a change of graph on the vehicle is fetched, and
the route is drawn on the map.

AP_FLAKE8_CLEAN
'''

import time

from pymavlink import mavutil
from pymavlink import mavwp

from MAVProxy.modules.lib import mission_item_protocol
from MAVProxy.modules.lib import mp_settings
from MAVProxy.modules.lib import mp_util

if mp_util.has_wxpython:
    from MAVProxy.modules.lib.mp_menu import MPMenuCallTextDialog
    from MAVProxy.modules.lib.mp_menu import MPMenuItem
    from MAVProxy.modules.lib.mp_menu import MPMenuSubMenu

# values of MAV_CORRIDOR_NODE_TYPE, which an old pymavlink may not have
NODE_TYPES = {
    'waypoint': 0,
    'nest': 1,
    'divert': 2,
    'ditch': 3,
}
NODE_TYPE_NAMES = {v: k for (k, v) in NODE_TYPES.items()}

# map colours (RGB) by node type
NODE_COLOURS = {
    0: (80, 160, 255),    # waypoint
    1: (0, 255, 0),       # nest
    2: (255, 220, 0),     # divert site
    3: (255, 60, 60),     # ditch site
}
EDGE_COLOUR = (0, 200, 255)
ROUTE_COLOUR = (255, 0, 255)

# nodes and edges with no size are drawn this big on the map
MIN_DRAW_RADIUS = 2.0

# edge params 5 and 6 are not declared, so hold the value of an unused
# integer param
UNUSED_INT_PARAM = 2**31 - 1

MAP_LAYER = 'Corridor'

# a graph request with no MISSION_COUNT in reply after this long (in
# seconds) is sent again
FETCH_RETRY = 3.0


def corridor_supported():
    '''true if pymavlink knows about corridor graphs'''
    return getattr(mavutil.mavlink, 'MAV_MISSION_TYPE_CORRIDOR', None) is not None


class MissionItemProtocol_Corridor(mavwp.MissionItemProtocol):
    '''loader for corridor graph items'''

    def mav_mission_type(self):
        return mavutil.mavlink.MAV_MISSION_TYPE_CORRIDOR

    def is_location_command(self, cmd):
        return cmd == mavutil.mavlink.MAV_CMD_NAV_CORRIDOR_NODE


class Node(object):
    def __init__(self, node_id, lat, lon, amsl, radius, half_height, node_type):
        self.id = node_id
        self.lat = lat
        self.lon = lon
        self.amsl = amsl
        self.radius = radius
        self.half_height = half_height
        self.type = node_type


class Edge(object):
    '''an edge between two nodes, given by their IDs'''
    def __init__(self, node_from, node_to, cost, half_width, half_height):
        self.node_from = node_from
        self.node_to = node_to
        self.cost = cost
        self.half_width = half_width
        self.half_height = half_height


class VehicleCorridor(object):
    '''what is known of one vehicle's graph'''
    def __init__(self):
        # from the vehicle's last CORRIDOR_STATUS
        self.status = None
        self.corridor_id = None
        # the local copy is a complete copy of the vehicle's graph,
        # whose corridor_id is local_id (None if the vehicle does not
        # send CORRIDOR_STATUS)
        self.synced = False
        self.local_id = None
        # an upload of ours was accepted: the next CORRIDOR_STATUS gives
        # the graph's ID
        self.adopt = False
        # the corridor_id when the graph was last requested
        self.fetch_id = None


class CorridorModule(mission_item_protocol.MissionItemProtocolModule):

    def __init__(self, mpstate):
        '''initialise module'''
        self.corridor_settings = mp_settings.MPSettings([
            # altitude above home for new nodes
            ('alt', float, 50.0),
            # sizes of new nodes and edges
            ('noderadius', float, 20.0),
            ('nodeheight', float, 10.0),
            ('edgewidth', float, 15.0),
            ('edgeheight', float, 10.0),
            # add and change edges in both directions at once
            ('bidirectional', bool, True),
            # drawn points this close to a node join it
            ('snap', float, 30.0),
        ])
        super().__init__(
            mpstate,
            "corridor",
            "flight corridor graph management",
            public=True)
        self.add_completion_function('(CORRIDORSETTING)',
                                     self.corridor_settings.completion)
        self.edge_start = None
        self.moving_node = None
        # the vehicle a move or drawing on the map was started for
        self.map_edit_target = None
        self.unloaded = False
        self.map_drawn_change = None
        self.route_drawn = True
        self.route_drawn_target = None
        # by system ID
        self.vehicles = {}
        # when the graph was last requested, and whether its
        # MISSION_COUNT is still awaited
        self.fetch_time = 0
        self.awaiting_count = False

    def command_name(self):
        '''command-line command name'''
        return "corridor"

    @staticmethod
    def loader_class():
        return MissionItemProtocol_Corridor

    def mav_mission_type(self):
        return mavutil.mavlink.MAV_MISSION_TYPE_CORRIDOR

    def itemstype(self):
        '''returns description of items in the plural'''
        return 'corridor items'

    def itemtype(self):
        '''returns description of item'''
        return 'corridor item'

    def index_from_0(self):
        '''items are numbered from 0; nodes are identified by ID'''
        return True

    def mission_ftp_name(self):
        return None

    # ------------------------------------------------------------------ graph
    def graph(self):
        '''return (nodes, edges) from the held items'''
        nodes = []
        edges = []
        for i in range(self.wploader.count()):
            w = self.wploader.item(i)
            if w.command == mavutil.mavlink.MAV_CMD_NAV_CORRIDOR_NODE:
                (lat, lon) = (w.x, w.y)
                if w.get_type() == 'MISSION_ITEM_INT':
                    (lat, lon) = (lat * 1.0e-7, lon * 1.0e-7)
                nodes.append(Node(int(w.param2), lat, lon, w.z, w.param3, w.param4, int(w.param1)))
            elif w.command == mavutil.mavlink.MAV_CMD_NAV_CORRIDOR_EDGE:
                edges.append(Edge(int(w.param1), int(w.param2), w.param3, w.param4, w.z))
        return (nodes, edges)

    @staticmethod
    def node_indexes(nodes):
        '''map from node ID to index into nodes'''
        return {n.id: i for (i, n) in enumerate(nodes)}

    def corridor_graph(self):
        '''the graph for other modules to draw, as ([(lat, lon, amsl,
        radius, half_height, type, id)], [(from, to, half_width,
        half_height)]), with edges' nodes given as indexes into the
        nodes'''
        (nodes, edges) = self.graph()
        index = self.node_indexes(nodes)
        return ([(n.lat, n.lon, n.amsl, n.radius, n.half_height, n.type, n.id) for n in nodes],
                [(index[e.node_from], index[e.node_to], e.half_width, e.half_height)
                 for e in edges if e.node_from in index and e.node_to in index])

    def node_item(self, node):
        return mavutil.mavlink.MAVLink_mission_item_message(
            self.target_system,
            self.target_component,
            0,    # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_NAV_CORRIDOR_NODE,
            0,    # current
            0,    # autocontinue
            node.type,
            node.id,
            node.radius,
            node.half_height,
            node.lat,
            node.lon,
            node.amsl,
            self.mav_mission_type(),
        )

    def edge_item(self, edge):
        return mavutil.mavlink.MAVLink_mission_item_message(
            self.target_system,
            self.target_component,
            0,    # seq
            mavutil.mavlink.MAV_FRAME_MISSION,
            mavutil.mavlink.MAV_CMD_NAV_CORRIDOR_EDGE,
            0,    # current
            0,    # autocontinue
            edge.node_from,
            edge.node_to,
            edge.cost,
            edge.half_width,
            UNUSED_INT_PARAM,
            UNUSED_INT_PARAM,
            edge.half_height,
            self.mav_mission_type(),
        )

    def vehicle(self, sysid=None):
        '''what is known of a vehicle's graph, by default the target's'''
        if sysid is None:
            sysid = self.target_system
        if sysid not in self.vehicles:
            self.vehicles[sysid] = VehicleCorridor()
        return self.vehicles[sysid]

    def editable(self):
        '''true if the local copy is a complete copy of the vehicle's
        graph, so that an edit to it can be uploaded'''
        if self.wp_op is not None:
            print("corridor: still downloading the vehicle's graph")
            return False
        v = self.vehicle()
        if v.synced:
            return True
        if v.status is None:
            print("corridor: the vehicle's graph is not known; use 'corridor list' first")
        else:
            print("corridor: waiting for the vehicle's graph to download")
        return False

    @staticmethod
    def graph_problem(nodes, edges):
        '''the reason the vehicle would refuse a graph, or None'''
        if len(nodes) > 0 and not any(n.type in (NODE_TYPES['nest'], NODE_TYPES['divert']) for n in nodes):
            return "a graph needs a nest or divert site"
        costed = [e.cost > 0 for e in edges]
        if any(costed) and not all(costed):
            return ("either every edge has a cost or none does; "
                    "use 'corridor addedge FROM TO HALF_WIDTH HALF_HEIGHT COST'")
        return None

    def set_graph(self, nodes, edges):
        '''replace the held items with nodes and edges, in upload order,
        and send them to the vehicle.  Nothing changes if the local copy
        is incomplete or the vehicle would refuse the graph'''
        if not self.editable():
            return False
        # one edge per (from, to) between existing nodes, sorted by
        # from (which is not required, but is tidy):
        ids = set(n.id for n in nodes)
        unique = {}
        for e in edges:
            if e.node_from == e.node_to or e.node_from not in ids or e.node_to not in ids:
                continue
            unique[(e.node_from, e.node_to)] = e
        edges = [unique[k] for k in sorted(unique.keys())]
        problem = self.graph_problem(nodes, edges)
        if problem is not None:
            print("corridor: %s" % problem)
            return False

        self.wploader.target_system = self.target_system
        self.wploader.target_component = self.target_component
        self.wploader.clear()
        for n in nodes:
            self.wploader.add(self.node_item(n))
        for e in edges:
            self.wploader.add(self.edge_item(e))
        self.wploader.expected_count = self.wploader.count()
        self.wploader.last_change = time.time()
        self.send_all_items()
        return True

    def find_edges(self, edges, node_from, node_to):
        '''edges between node_from and node_to (in both directions if
        bidirectional is set)'''
        ret = []
        for e in edges:
            if e.node_from == node_from and e.node_to == node_to:
                ret.append(e)
            elif (self.corridor_settings.bidirectional and
                  e.node_from == node_to and e.node_to == node_from):
                ret.append(e)
        return ret

    @staticmethod
    def new_node_id(nodes):
        '''an ID for a new node: one more than the largest, else the
        smallest free one'''
        ids = set(n.id for n in nodes)
        if len(ids) == 0:
            return 1
        if max(ids) < 65535:
            return max(ids) + 1
        return min(set(range(1, 65536)) - ids)

    def nearest_node(self, nodes, latlon, max_distance=None):
        '''index of the node nearest latlon, or None'''
        best = None
        best_distance = None
        for (i, n) in enumerate(nodes):
            distance = mp_util.gps_distance(latlon[0], latlon[1], n.lat, n.lon)
            if max_distance is not None and distance > max(max_distance, n.radius):
                continue
            if best_distance is None or distance < best_distance:
                best = i
                best_distance = distance
        return best

    def home_amsl(self):
        '''altitude of home, AMSL, or None if not known'''
        if self.master is not None:
            home = self.master.messages.get('HOME_POSITION', None)
            if home is not None:
                return home.altitude * 1.0e-3
        try:
            home = self.module('wp').get_home()
        except Exception:
            home = None
        if home is not None and home.frame == mavutil.mavlink.MAV_FRAME_GLOBAL:
            return home.z
        return None

    def amsl_from_args(self, args, index):
        '''an altitude above home from args[index] or the alt setting,
        converted to AMSL'''
        alt = self.corridor_settings.alt
        if len(args) > index:
            alt = float(args[index])
        home = self.home_amsl()
        if home is None:
            print("corridor: home altitude not known")
            return None
        return home + alt

    def parse_node_type(self, name):
        try:
            return NODE_TYPES[name.lower()]
        except KeyError:
            pass
        try:
            value = int(name)
        except ValueError:
            value = None
        if value not in NODE_TYPE_NAMES:
            print("corridor: node type must be one of %s" % "|".join(NODE_TYPES.keys()))
            return None
        return value

    def parse_node_index(self, nodes, arg):
        '''index into nodes of the node whose ID is arg, or None'''
        try:
            node_id = int(arg)
        except ValueError:
            node_id = None
        index = self.node_indexes(nodes)
        if node_id not in index:
            print("corridor: no node with ID %s" % arg)
            return None
        return index[node_id]

    def parse_node_id(self, nodes, arg):
        '''the ID of an existing node from arg, or None'''
        idx = self.parse_node_index(nodes, arg)
        if idx is None:
            return None
        return nodes[idx].id

    def click_location(self):
        latlon = self.mpstate.click_location
        if latlon is None:
            print("corridor: no map click position available")
        return latlon

    # --------------------------------------------------------------- commands
    @staticmethod
    def float_arg(args, index, default):
        '''args[index] as a float, else default'''
        if len(args) > index:
            return float(args[index])
        return default

    def cmd_add(self, args):
        '''add a node at the last map click position'''
        if len(args) < 1:
            print("usage: corridor add <%s> [ALT] [RADIUS] [HALF_HEIGHT]" % "|".join(NODE_TYPES.keys()))
            return
        node_type = self.parse_node_type(args[0])
        if node_type is None:
            return
        latlon = self.click_location()
        if latlon is None:
            return
        amsl = self.amsl_from_args(args, 1)
        if amsl is None:
            return
        radius = self.float_arg(args, 2, self.corridor_settings.noderadius)
        half_height = self.float_arg(args, 3, self.corridor_settings.nodeheight)
        (nodes, edges) = self.graph()
        node_id = self.new_node_id(nodes)
        nodes.append(Node(node_id, latlon[0], latlon[1], amsl, radius, half_height, node_type))
        print("corridor: adding %s node %u" % (NODE_TYPE_NAMES[node_type], node_id))
        self.set_graph(nodes, edges)

    def add_edges(self, edges, node_from, node_to, half_width, half_height, cost=0):
        '''add an edge between two node IDs, and its reverse if
        bidirectional is set'''
        edges.append(Edge(node_from, node_to, cost, half_width, half_height))
        if self.corridor_settings.bidirectional:
            edges.append(Edge(node_to, node_from, cost, half_width, half_height))

    def cmd_addedge(self, args):
        '''add an edge between two nodes'''
        if len(args) < 2:
            print("usage: corridor addedge FROM TO [HALF_WIDTH] [HALF_HEIGHT] [COST]")
            return
        (nodes, edges) = self.graph()
        node_from = self.parse_node_id(nodes, args[0])
        node_to = self.parse_node_id(nodes, args[1])
        if node_from is None or node_to is None:
            return
        if node_from == node_to:
            print("corridor: an edge must join two different nodes")
            return
        half_width = self.float_arg(args, 2, self.corridor_settings.edgewidth)
        half_height = self.float_arg(args, 3, self.corridor_settings.edgeheight)
        cost = self.float_arg(args, 4, 0)
        self.add_edges(edges, node_from, node_to, half_width, half_height, cost)
        self.set_graph(nodes, edges)

    def cmd_edgefrom(self, args):
        '''note the node an edge started on the map starts from'''
        (nodes, edges) = self.graph()
        if len(args) != 1:
            print("usage: corridor edgefrom NODE")
            return
        self.edge_start = self.parse_node_id(nodes, args[0])
        if self.edge_start is not None:
            print("corridor: edge from node %u; choose 'End edge here' on another node" % self.edge_start)

    def cmd_edgeto(self, args):
        '''add an edge from the node chosen with edgefrom'''
        if len(args) != 1:
            print("usage: corridor edgeto NODE")
            return
        if self.edge_start is None:
            print("corridor: choose 'Start edge here' on a node first")
            return
        self.cmd_addedge([str(self.edge_start), args[0]])
        self.edge_start = None

    def edges_from_args(self, edges, args):
        '''the edge(s) between the node IDs args[0] and args[1], or None'''
        try:
            found = self.find_edges(edges, int(args[0]), int(args[1]))
        except ValueError:
            found = []
        if len(found) == 0:
            print("corridor: no edge from %s to %s" % (args[0], args[1]))
            return None
        return found

    def cmd_removeedge(self, args):
        '''remove the edge(s) between two nodes'''
        if len(args) != 2:
            print("usage: corridor removeedge FROM TO")
            return
        (nodes, edges) = self.graph()
        doomed = self.edges_from_args(edges, args)
        if doomed is None:
            return
        self.set_graph(nodes, [e for e in edges if e not in doomed])

    def cmd_removenode(self, args):
        '''remove a node and the edges which use it; other nodes keep
        their IDs'''
        if len(args) != 1:
            print("usage: corridor removenode NODE")
            return
        (nodes, edges) = self.graph()
        idx = self.parse_node_index(nodes, args[0])
        if idx is None:
            return
        node_id = nodes[idx].id
        del nodes[idx]
        self.edge_start = None
        self.set_graph(nodes, [e for e in edges if node_id not in (e.node_from, e.node_to)])

    def cmd_movenode(self, args):
        '''move a node to the last map click position'''
        if len(args) != 1:
            print("usage: corridor movenode NODE")
            return
        (nodes, edges) = self.graph()
        idx = self.parse_node_index(nodes, args[0])
        if idx is None:
            return
        latlon = self.click_location()
        if latlon is None:
            return
        (nodes[idx].lat, nodes[idx].lon) = latlon
        self.set_graph(nodes, edges)

    def cmd_startmove(self, args):
        '''move a node to the next point clicked on the map'''
        (nodes, edges) = self.graph()
        if len(args) != 1:
            print("usage: corridor startmove NODE")
            return
        node_id = self.parse_node_id(nodes, args[0])
        if node_id is None:
            return
        if 'draw_lines' not in self.mpstate.map_functions:
            print("corridor: no map loaded")
            return
        self.moving_node = node_id
        self.map_edit_target = self.target_system
        print("corridor: left-click the new position of node %u, then right-click" % node_id)
        self.mpstate.map_functions['draw_lines'](self.move_draw_callback)

    def map_edit_still_wanted(self):
        '''false if the module was unloaded or the vehicle changed while
        a move or drawing on the map was in progress'''
        target = self.map_edit_target
        self.map_edit_target = None
        if self.unloaded:
            return False
        if target != self.target_system:
            print("corridor: the vehicle changed; edit cancelled")
            return False
        return True

    def move_draw_callback(self, points):
        node_id = self.moving_node
        self.moving_node = None
        if not self.map_edit_still_wanted():
            return
        if node_id is None or len(points) == 0:
            return
        self.mpstate.click(points[-1])
        self.cmd_movenode([str(node_id)])

    def cmd_nodetype(self, args):
        if len(args) != 2:
            print("usage: corridor nodetype NODE <%s>" % "|".join(NODE_TYPES.keys()))
            return
        (nodes, edges) = self.graph()
        idx = self.parse_node_index(nodes, args[0])
        node_type = self.parse_node_type(args[1])
        if idx is None or node_type is None:
            return
        nodes[idx].type = node_type
        self.set_graph(nodes, edges)

    def cmd_nodesize(self, args):
        '''set a node's radius and (optionally) half-height'''
        if len(args) not in (2, 3):
            print("usage: corridor nodesize NODE RADIUS [HALF_HEIGHT]")
            return
        (nodes, edges) = self.graph()
        idx = self.parse_node_index(nodes, args[0])
        if idx is None:
            return
        nodes[idx].radius = float(args[1])
        nodes[idx].half_height = self.float_arg(args, 2, nodes[idx].half_height)
        self.set_graph(nodes, edges)

    def cmd_nodealt(self, args):
        '''set a node's altitude above home'''
        if len(args) != 2:
            print("usage: corridor nodealt NODE ALT")
            return
        (nodes, edges) = self.graph()
        idx = self.parse_node_index(nodes, args[0])
        if idx is None:
            return
        amsl = self.amsl_from_args(args, 1)
        if amsl is None:
            return
        nodes[idx].amsl = amsl
        self.set_graph(nodes, edges)

    def cmd_edgesize(self, args):
        '''set an edge's half-width and (optionally) half-height'''
        if len(args) not in (3, 4):
            print("usage: corridor edgesize FROM TO HALF_WIDTH [HALF_HEIGHT]")
            return
        (nodes, edges) = self.graph()
        changed = self.edges_from_args(edges, args)
        if changed is None:
            return
        for e in changed:
            e.half_width = float(args[2])
            e.half_height = self.float_arg(args, 3, e.half_height)
        self.set_graph(nodes, edges)

    def cmd_draw(self, args):
        '''draw a corridor on the map: each point clicked is a node,
        joined to the one before by an edge.  Points clicked near an
        existing node use it'''
        if 'draw_lines' not in self.mpstate.map_functions:
            print("corridor: no map loaded")
            return
        if self.home_amsl() is None:
            print("corridor: home altitude not known")
            return
        self.map_edit_target = self.target_system
        print("corridor: left-click the corridor's nodes, then right-click to finish")
        self.mpstate.map_functions['draw_lines'](self.draw_callback, colour=EDGE_COLOUR)

    def draw_callback(self, points):
        if not self.map_edit_still_wanted():
            return
        if len(points) == 0:
            return
        (nodes, edges) = self.graph()
        settings = self.corridor_settings
        amsl = self.home_amsl() + settings.alt
        # a graph needs a landing site, so without one the first new
        # node is a nest
        need_site = not any(n.type in (NODE_TYPES['nest'], NODE_TYPES['divert']) for n in nodes)
        previous = None
        for latlon in points:
            idx = self.nearest_node(nodes, latlon, max_distance=settings.snap)
            if idx is None:
                node_type = NODE_TYPES['nest'] if need_site else NODE_TYPES['waypoint']
                nodes.append(Node(self.new_node_id(nodes), latlon[0], latlon[1], amsl,
                                  settings.noderadius, settings.nodeheight, node_type))
                idx = len(nodes) - 1
                if need_site:
                    print("corridor: node %u is a nest, as the graph needs a landing site" % nodes[idx].id)
                    need_site = False
            node_id = nodes[idx].id
            if previous is not None and previous != node_id:
                self.add_edges(edges, previous, node_id, settings.edgewidth, settings.edgeheight)
            previous = node_id
        self.set_graph(nodes, edges)

    def cmd_example(self, args):
        '''create the example graph from the RFC, with volumes, around
        the last map click position'''
        if self.wploader.count() > 0:
            print("corridor: the example would replace the graph; use 'corridor clear' first")
            return
        latlon = self.click_location()
        if latlon is None:
            return
        home = self.home_amsl()
        if home is None:
            print("corridor: home altitude not known")
            return
        (lat, lon) = latlon

        def node(node_id, north, east, alt, radius, half_height, node_type):
            (nlat, nlon) = mp_util.gps_offset(lat, lon, east, north)
            return Node(node_id, nlat, nlon, home + alt, radius, half_height, NODE_TYPES[node_type])

        nodes = [
            node(1, 0, 0, 30, 15, 10, 'nest'),
            node(2, 400, 0, 50, 25, 10, 'waypoint'),
            node(3, 400, 500, 50, 25, 10, 'waypoint'),
            node(4, 0, 500, 30, 15, 10, 'divert'),
        ]
        edges = []
        self.add_edges(edges, 1, 2, 15, 10)
        self.add_edges(edges, 2, 3, 20, 8)
        edges.append(Edge(3, 4, 0, 15, 10))
        self.set_graph(nodes, edges)

    def cmd_show_graph(self, args):
        '''print the graph'''
        (nodes, edges) = self.graph()
        home = self.home_amsl()
        for n in nodes:
            rel = ""
            if home is not None:
                rel = " (%.1fm above home)" % (n.amsl - home)
            print("node %u: %s %.7f %.7f %.1fm AMSL%s radius=%.1fm half-height=%.1fm" % (
                n.id, NODE_TYPE_NAMES.get(n.type, str(n.type)), n.lat, n.lon, n.amsl, rel,
                n.radius, n.half_height))
        for e in edges:
            cost = "distance" if e.cost == 0 else "%.2f" % e.cost
            print("edge %u->%u: cost=%s half-width=%.1fm half-height=%.1fm" % (
                e.node_from, e.node_to, cost, e.half_width, e.half_height))

    def cmd_status(self, args):
        '''print the vehicle's last CORRIDOR_STATUS'''
        status = self.vehicle().status
        if status is None:
            print("corridor: no CORRIDOR_STATUS received")
            return
        print("corridor: %s" % self.status_text(status))

    def cmd_set(self, args):
        self.corridor_settings.command(args)

    def cmd_remove(self, args):
        self.cmd_removenode(args)

    def commands(self):
        '''returns map from command name to handling function'''
        ret = super().commands()
        node_types = "<" + "|".join(NODE_TYPES.keys()) + ">"
        ret.update({
            'add': (self.cmd_add, [node_types]),
            'addedge': self.cmd_addedge,
            'draw': self.cmd_draw,
            'edgefrom': self.cmd_edgefrom,
            'edgesize': self.cmd_edgesize,
            'edgeto': self.cmd_edgeto,
            'example': self.cmd_example,
            'graph': self.cmd_show_graph,
            'movenode': self.cmd_movenode,
            'nodealt': self.cmd_nodealt,
            'nodesize': self.cmd_nodesize,
            'nodetype': (self.cmd_nodetype, ["(NODE)", node_types]),
            'remove': self.cmd_remove,
            'removeedge': self.cmd_removeedge,
            'removenode': self.cmd_removenode,
            'set': (self.cmd_set, ["(CORRIDORSETTING)"]),
            'startmove': self.cmd_startmove,
            'status': self.cmd_status,
        })
        # these work on items by number, which does not suit a graph
        for name in ('ftp', 'ftpload'):
            ret.pop(name, None)
        return ret

    # ------------------------------------------------------------------- mavlink
    @staticmethod
    def status_text(m):
        '''CORRIDOR_STATUS as text'''
        state = mavutil.mavlink.enums['MAV_CORRIDOR_STATE'].get(m.state, None)
        name = state.name.replace('MAV_CORRIDOR_STATE_', '') if state is not None else str(m.state)
        ret = name
        if m.destination_node != 0:
            ret += " to node %u" % m.destination_node
            route = [n for n in m.route if n != 0]
            if len(route) > 0:
                ret += " via %s" % " ".join(str(n) for n in route)
            if m.previous_node != 0:
                ret += " (passed %u)" % m.previous_node
        return ret

    def handle_corridor_status(self, m):
        '''note a vehicle's graph and route.  The local copy is cleared
        when the vehicle has no graph, and fetched again (from idle_task)
        when the vehicle's graph changes other than by our own upload'''
        sysid = m.get_srcSystem()
        v = self.vehicle(sysid)
        if sysid == self.target_system:
            if v.status is None or self.status_text(m) != self.status_text(v.status):
                print("corridor: %s" % self.status_text(m))
                self.route_drawn = False
        v.status = m
        v.corridor_id = m.corridor_id
        if v.adopt:
            # the first status after our accepted upload or clear
            v.adopt = False
            v.synced = True
            v.local_id = m.corridor_id
            return
        if v.synced and m.corridor_id == v.local_id:
            return
        if m.corridor_id == 0:
            loader = self.wploader_by_sysid.get(sysid, None)
            if loader is not None and loader.count() > 0:
                print("corridor: the vehicle no longer has a graph")
                loader.clear()
                loader.expected_count = 0
                loader.last_change = time.time()
            v.synced = True
            v.local_id = 0
            return
        if v.synced:
            print("corridor: the vehicle's graph has changed")
        v.synced = False

    def request_list_send(self):
        '''request the graph, starting the download afresh'''
        self.wp_received = {}
        self.fetch_time = time.time()
        self.awaiting_count = True
        v = self.vehicle()
        v.fetch_id = v.corridor_id
        super().request_list_send()

    def download_complete(self):
        '''the local copy now holds the graph as it was when requested'''
        v = self.vehicle()
        v.local_id = v.fetch_id
        v.synced = (v.fetch_id == v.corridor_id)
        self.wploader.last_change = time.time()

    def mavlink_packet(self, m):
        mtype = m.get_type()
        if mtype == 'CORRIDOR_STATUS':
            self.handle_corridor_status(m)
            return
        if mtype in ('MISSION_COUNT', 'MISSION_ITEM', 'MISSION_ITEM_INT', 'MISSION_ACK'):
            if getattr(m, 'mission_type', 0) != self.mav_mission_type():
                # the base class takes a MISSION_ITEM of any mission type
                return
        if mtype == 'MISSION_ACK':
            if (m.target_system == self.settings.source_system and
                    m.target_component == self.settings.source_component):
                result = mavutil.mavlink.enums['MAV_MISSION_RESULT'].get(m.type, None)
                name = result.name if result is not None else str(m.type)
                print("corridor: %s" % name)
                v = self.vehicle(m.get_srcSystem())
                if m.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    v.adopt = True
                else:
                    # the vehicle kept its graph, which the local copy
                    # no longer matches
                    print("corridor: fetching the vehicle's graph again")
                    v.synced = False
        downloading = self.wp_op is not None
        if mtype == 'MISSION_COUNT' and downloading:
            self.awaiting_count = False
        super().mavlink_packet(m)
        if mtype == 'MISSION_COUNT' and downloading and m.count == 0:
            # the base class waits for items which never come
            self.wp_op = None
            self.loading_waypoints = False
        if downloading and self.wp_op is None:
            self.download_complete()

    def idle_task_fetch(self):
        '''fetch the target's graph if the local copy does not match it,
        and request it again if the request or its reply was lost'''
        if self.master is None or self.unloaded:
            return
        v = self.vehicle()
        now = time.time()
        if self.wp_op is not None:
            if self.awaiting_count and now - self.fetch_time > FETCH_RETRY:
                self.request_list_send()
            return
        if v.status is None or v.synced or v.adopt or self.loading_waypoints:
            return
        if now - self.fetch_time > FETCH_RETRY:
            print("corridor: fetching the vehicle's graph")
            self.fetch()

    # ----------------------------------------------------------------------- map
    def gui_menu_items(self):
        ret = super().gui_menu_items()
        ret = [x for x in ret if x.name not in ('FTP', 'Undo')]
        add_items = [
            MPMenuItem(
                name.capitalize(), name.capitalize(), '# corridor add %s ' % name,
                handler=MPMenuCallTextDialog(
                    title='Node altitude above home (m)',
                    default=self.corridor_settings.alt))
            for name in NODE_TYPES.keys()
        ]
        ret.extend([
            MPMenuSubMenu('Add Node', items=add_items),
            MPMenuItem('Draw', 'Draw', '# corridor draw'),
            MPMenuItem('Example', 'Example', '# corridor example'),
            MPMenuItem('Graph', 'Graph', '# corridor graph'),
        ])
        return ret

    def node_popup(self, node_id):
        '''popup menu for a node on the map'''
        type_items = [MPMenuItem(name.capitalize(), name.capitalize(),
                                 '# corridor nodetype %u %s' % (node_id, name))
                      for name in NODE_TYPES.keys()]
        return MPMenuSubMenu('Popup', items=[
            MPMenuItem('Node %u' % node_id, 'Node %u' % node_id, '# corridor graph'),
            MPMenuSubMenu('Set Type', items=type_items),
            MPMenuItem('Set Size', 'Set Size', '# corridor nodesize %u ' % node_id,
                       handler=MPMenuCallTextDialog(title='Node radius and half-height (m)',
                                                    default='%.0f %.0f' % (self.corridor_settings.noderadius,
                                                                           self.corridor_settings.nodeheight))),
            MPMenuItem('Set Altitude', 'Set Altitude', '# corridor nodealt %u ' % node_id,
                       handler=MPMenuCallTextDialog(title='Node altitude above home (m)',
                                                    default=self.corridor_settings.alt)),
            MPMenuItem('Move Node', 'Move Node', '# corridor startmove %u' % node_id),
            MPMenuItem('Start Edge Here', 'Start Edge Here', '# corridor edgefrom %u' % node_id),
            MPMenuItem('End Edge Here', 'End Edge Here', '# corridor edgeto %u' % node_id),
            MPMenuItem('Remove Node', 'Remove Node', '# corridor removenode %u' % node_id),
        ])

    def edge_popup(self, edge):
        '''popup menu for an edge on the map'''
        desc = '%u-%u' % (edge.node_from, edge.node_to)
        return MPMenuSubMenu('Popup', items=[
            MPMenuItem('Edge %s' % desc, 'Edge %s' % desc, '# corridor graph'),
            MPMenuItem('Set Size', 'Set Size',
                       '# corridor edgesize %u %u ' % (edge.node_from, edge.node_to),
                       handler=MPMenuCallTextDialog(title='Edge half-width and half-height (m)',
                                                    default='%.0f %.0f' % (self.corridor_settings.edgewidth,
                                                                           self.corridor_settings.edgeheight))),
            MPMenuItem('Remove Edge', 'Remove Edge',
                       '# corridor removeedge %u %u' % (edge.node_from, edge.node_to)),
        ])

    @staticmethod
    def edge_outline(a, b, half_width):
        '''the corridor around a->b on the ground: a rectangle extending
        half_width to either side, as a list of (lat, lon)'''
        bearing = mp_util.gps_bearing(a.lat, a.lon, b.lat, b.lon)
        points = [
            mp_util.gps_newpos(a.lat, a.lon, bearing - 90, half_width),
            mp_util.gps_newpos(b.lat, b.lon, bearing - 90, half_width),
            mp_util.gps_newpos(b.lat, b.lon, bearing + 90, half_width),
            mp_util.gps_newpos(a.lat, a.lon, bearing + 90, half_width),
        ]
        points.append(points[0])
        return points

    def draw_on_map(self, map_module):
        '''draw the graph on the 2D map'''
        from MAVProxy.modules.mavproxy_map import mp_slipmap
        slipmap = map_module.map
        slipmap.add_object(mp_slipmap.SlipClearLayer(MAP_LAYER))
        (nodes, edges) = self.graph()
        index = self.node_indexes(nodes)

        # an edge and its reverse are drawn once, as one corridor; a
        # one-way edge has an arrow
        drawn = set()
        for e in edges:
            if e.node_from not in index or e.node_to not in index:
                continue
            key = tuple(sorted((e.node_from, e.node_to)))
            if key in drawn:
                continue
            drawn.add(key)
            (a, b) = (nodes[index[e.node_from]], nodes[index[e.node_to]])
            one_way = not any(r.node_from == e.node_to and r.node_to == e.node_from for r in edges)
            popup = self.edge_popup(e)
            half_width = max(e.half_width, MIN_DRAW_RADIUS)
            slipmap.add_object(mp_slipmap.SlipPolygon(
                'corridor edge %u-%u' % key,
                self.edge_outline(a, b, half_width),
                layer=MAP_LAYER,
                linewidth=2,
                colour=EDGE_COLOUR,
                popup_menu=popup,
                showcircles=False,
                fill_alpha=0.15,
            ))
            # SlipPolygon is only clicked at its vertices, so the
            # centreline has one at its middle for the edge's menu
            middle = ((a.lat + b.lat) * 0.5, (a.lon + b.lon) * 0.5)
            slipmap.add_object(mp_slipmap.SlipPolygon(
                'corridor centreline %u-%u' % key,
                [(a.lat, a.lon), middle, (b.lat, b.lon)],
                layer=MAP_LAYER,
                linewidth=1,
                colour=EDGE_COLOUR,
                arrow=one_way,
                popup_menu=popup,
                showcircles=False,
            ))

        # nodes stacked above one another share one label, lowest first
        home = self.home_amsl()
        labels = {}
        for n in nodes:
            colour = NODE_COLOURS.get(n.type, (255, 255, 255))
            slipmap.add_object(mp_slipmap.SlipCircle(
                'corridor node %u' % n.id,
                MAP_LAYER,
                (n.lat, n.lon),
                max(n.radius, MIN_DRAW_RADIUS),
                colour,
                linewidth=2,
                popup_menu=self.node_popup(n.id),
            ))
            label = '%u %s' % (n.id, NODE_TYPE_NAMES.get(n.type, '?'))
            if home is not None:
                label += ' %.0fm' % (n.amsl - home)
            labels.setdefault((n.lat, n.lon), []).append((n.amsl, label, colour, n.id))
        for ((lat, lon), stack) in labels.items():
            stack.sort()
            slipmap.add_object(mp_slipmap.SlipLabel(
                'corridor label %u' % stack[0][3],
                (lat, lon),
                ' / '.join(x[1] for x in stack),
                MAP_LAYER,
                stack[0][2],
            ))
        self.route_drawn = False

    def draw_route(self, map_module):
        '''draw the route the vehicle reports it is flying, from the
        node it last passed through those still to come'''
        from MAVProxy.modules.mavproxy_map import mp_slipmap
        slipmap = map_module.map
        points = []
        m = self.vehicle().status
        if m is not None and m.destination_node != 0:
            (nodes, edges) = self.graph()
            index = self.node_indexes(nodes)
            route = [m.previous_node] + [n for n in m.route if n != 0]
            # previous_node is 0 while joining the graph; any other node
            # not in the local copy means it is out of date, and the
            # route is not drawn until it has been fetched
            if all(n in index for n in route[1:]):
                points = [(nodes[index[n]].lat, nodes[index[n]].lon) for n in route if n in index]
        if len(points) < 2:
            slipmap.add_object(mp_slipmap.SlipRemoveObject('corridor route'))
            return
        slipmap.add_object(mp_slipmap.SlipPolygon(
            'corridor route',
            points,
            layer=MAP_LAYER,
            linewidth=4,
            colour=ROUTE_COLOUR,
            showcircles=False,
        ))

    def idle_task(self):
        super().idle_task()
        self.idle_task_fetch()
        if self.route_drawn_target != self.target_system:
            self.route_drawn_target = self.target_system
            self.route_drawn = False
        map_module = self.module('map')
        if map_module is None or getattr(map_module, 'map', None) is None:
            self.map_drawn_change = None
            return
        if self.map_drawn_change != self.last_change():
            self.map_drawn_change = self.last_change()
            self.draw_on_map(map_module)
        if not self.route_drawn:
            self.route_drawn = True
            self.draw_route(map_module)

    def unload(self):
        self.unloaded = True
        map_module = self.module('map')
        if map_module is not None and getattr(map_module, 'map', None) is not None:
            from MAVProxy.modules.mavproxy_map import mp_slipmap
            map_module.map.add_object(mp_slipmap.SlipClearLayer(MAP_LAYER))
        super().unload()


def init(mpstate):
    '''initialise module'''
    if not corridor_supported():
        print("corridor: pymavlink does not support MAV_MISSION_TYPE_CORRIDOR")
        return None
    return CorridorModule(mpstate)
