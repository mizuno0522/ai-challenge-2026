from typing import List, Optional
import logging
import numpy as np
import numpy.ma as ma
import math
import copy
from multi_purpose_mpc_ros.core.map import Map, Obstacle
from multi_purpose_mpc_ros.core.utils import wrap_to_pi
from skimage.draw import line_aa
from scipy import sparse
import osqp
import itertools

# Colors
DRIVABLE_AREA = '#BDC3C7'
WAYPOINTS = '#D0D3D4'
PATH_CONSTRAINTS = '#F5B041'
OBSTACLE = '#2E4053'


def calculate_area(vertices):
    """
    Calculate the area of a quadrilateral given its four vertices using the Shoelace formula.
    The vertices should be a list of tuples [(x1, y1), (x2, y2), (x3, y3), (x4, y4)] representing
    the coordinates of the quadrilateral's four vertices in order.

    Args:
        vertices (list): List of tuples with the coordinates of the quadrilateral's vertices.

    Returns:
        float: Area of the quadrilateral.
    """
    if len(vertices) != 4:
        raise ValueError("There must be exactly 4 vertices for a quadrilateral.")

    # Unpack the vertices into x and y coordinates
    x1, y1 = vertices[0]
    x2, y2 = vertices[1]
    x3, y3 = vertices[2]
    x4, y4 = vertices[3]

    # Apply the Shoelace formula
    area = 0.5 * abs(
        x1*y2 + x2*y3 + x3*y4 + x4*y1 -
        (y1*x2 + y2*x3 + y3*x4 + y4*x1)
    )

    return area

def calculate_angle(p1, p2, p3):
    dx12 = p2[0] - p1[0]
    dx23 = p3[0] - p2[0]
    # 垂直線 (Δx==0) では傾きが定義できない。スムージングをスキップさせるため
    # 「ほぼ直線」を意味する 0.0 を返す (呼び出し元の |angle| < ANGLE_TH 分岐)。
    if dx12 == 0.0 or dx23 == 0.0:
        return 0.0
    m1 = (p2[1] - p1[1]) / dx12
    m2 = (p3[1] - p2[1]) / dx23

    denom = 1.0 + m1 * m2
    if denom == 0.0:
        return math.pi / 2.0
    tan_theta = (m1 - m2) / denom
    theta = math.atan(tan_theta)
    return theta

def calculate_intersection(p1, p2, p3, p4):
    dx12 = p2[0] - p1[0]
    dx34 = p4[0] - p3[0]
    # 垂直線 (Δx==0) を含む場合は交点を一般式で求められない。
    # 呼び出し元の None ガードで安全側にスムージングを諦める。
    if dx12 == 0.0 or dx34 == 0.0:
        return None
    m1 = (p2[1] - p1[1]) / dx12
    b1 = p1[1] - m1 * p1[0]

    m2 = (p4[1] - p3[1]) / dx34
    b2 = p3[1] - m2 * p3[0]

    if m1 == m2:
        return None

    x_intersection = (b2 - b1) / (m1 - m2)
    y_intersection = m1 * x_intersection + b1

    return (x_intersection, y_intersection)

############
# Waypoint #
############

class Waypoint:
    def __init__(self, x, y, psi, kappa):
        """
        Waypoint object containing x, y location in global coordinate system,
        orientation of waypoint psi and local curvature kappa. Waypoint further
        contains an associated reference velocity computed by the speed profile
        and a path width specified by upper and lower bounds.
        :param x: x position in global coordinate system | [m]
        :param y: y position in global coordinate system | [m]
        :param psi: orientation of waypoint | [rad]
        :param kappa: local curvature | [1 / m]
        """
        self.x = x
        self.y = y
        self.psi = psi
        self.kappa = kappa

        # Reference velocity at this waypoint according to speed profile
        self.v_ref = None

        # Information about drivable area at waypoint
        # upper and lower bound of drivable area orthogonal to
        # waypoint orientation.
        # Upper bound: free drivable area to the left of center-line in m
        # Lower bound: free drivable area to the right of center-line in m
        self.lb = None
        self.ub = None
        self.lb_sm = None
        self.ub_sm = None
        self.static_border_cells = None
        self.dynamic_border_cells = None

    def __sub__(self, other):
        """
        Overload subtract operator. Difference of two waypoints is equal to
        their euclidean distance.
        :param other: subtrahend
        :return: euclidean distance between two waypoints
        """
        return ((self.x - other.x)**2 + (self.y - other.y)**2)**0.5


##################
# Reference Path #
##################


class BorderCells:
    def __init__(self):
        self.current_wp_id = None
        self.static_upper_bounds = []
        self.static_lower_bounds = []
        self.dynamic_upper_bounds = []
        self.dynamic_lower_bounds = []

class ReferencePath:
    # subtract_obstacles() が「通れる」とみなす隙間の最小幅[m]。
    # 余裕を引いたあとの値なので、これは車体中心が動ける幅であって車幅ではない。
    # 旧レイキャスト実装の min_segment_length と同じ値にしてある。
    MIN_GAP_WIDTH = 0.1
    # 【帯を捨てて一番広い隙間へ逃げる閾値[m]・2026-08-08】
    # 帯の中の隙間がこれを下回ったら、帯を無視して最も広い隙間を採る。
    # 車体は全幅 1.30m（vehicle_info: 1.12+0.09+0.09）なので、それを下回る隙間は
    # そもそも通れない。通れる幅があるうちは帯を尊重して速度の利得を残す。
    BAND_ESCAPE_WIDTH = 1.30
    # 【他車に完全に塞がれたときコリドーを1点へ潰すか・2026-08-08】
    # True が従来動作（前へ出るなと伝える＝止まる）。False は壁だけを守って通る。
    # 優先順位を整理した結果 False を既定にした:
    #   壁   … 物理的に通れない。当たれば壁ペナルティに加えて停止・脱出のコストも払う
    #   他車 … 接触ペナルティ(実測 10.2秒/件)は払うが、擦りながらでも前へは進める
    # 従来はこれが逆で、他車を絶対不可の硬い制約にして停止していた。止まると復帰に
    # 15秒かかる（[[stopping_costs_15_seconds]]）ので、待つ側が高くつく。
    COLLAPSE_WHEN_FULLY_BLOCKED = False

    def __init__(self, map, wp_x, wp_y, resolution, smoothing_distance,
                 max_width, circular, width_source=None):
        """
        Reference Path object. Create a reference trajectory from specified
        corner points with given resolution. Smoothing around corners can be
        applied. Waypoints represent center-line of the path with specified
        maximum width to both sides.
        :param map: map object on which path will be placed
        :param wp_x: x coordinates of corner points in global coordinates
        :param wp_y: y coordinates of corner points in global coordinates
        :param resolution: resolution of the path in m/wp
        :param smoothing_distance: number of waypoints used for smoothing the
        path by averaging neighborhood of waypoints
        :param max_width: maximum width of path to both sides in m
        :param circular: True if path circular
        :param width_source: an already-measured ReferencePath to take corridor bounds
        from, instead of re-running the (expensive) occupancy-grid raycast. Use for
        repeated rebuilds during a run: the walls do not move, so the bounds only need
        shifting by this path's lateral displacement from the measured one.
        """

        self.org_wp_x = wp_x
        self.org_wp_y = wp_y

        # Precision
        self.eps = 1e-12

        # Map
        self.map = map

        # Resolution of the path
        self.resolution = resolution

        # Look ahead distance for path averaging
        self.smoothing_distance = smoothing_distance

        # Circular flag
        self.circular = circular

        # List of waypoint objects
        self.waypoints = self._construct_path(wp_x, wp_y)

        # Number of waypoints
        self.n_waypoints = len(self.waypoints)
        # print(f"input waypoint: {len(wp_x)}, n_waypoints: {self.n_waypoints}")

        # Length of path
        self.length, self.segment_lengths = self._compute_length()

        # Compute path width (attribute of each waypoint)
        # _compute_width() raycasts 9 directions to both sides of every waypoint against
        # the occupancy grid: measured at 247ms average / 343ms worst case. With
        # update_by_topic (bt_navigator offsets arriving ~10Hz) this rebuild happens
        # continuously and alone dropped the control loop from 40Hz to ~6.6Hz.
        #
        # These bounds are NOT optional padding: measured on citycircuit, the real
        # corridor half-width is 1.73-4.01m and is below max_width(6.0) at 100% of
        # waypoints. Dropping them and using max_width lets the MPC plan up to 4.27m
        # outside the wall. So instead of skipping, reuse the bounds already measured
        # on the initial CSV path -- the walls do not move, only this path does.
        if width_source is not None:
            self._adopt_width_from(width_source, max_width)
        else:
            self._compute_width(max_width=max_width)

        self.path_constraints: Optional[List[np.ndarray]] = None
        self.border_cells = BorderCells()

        self.COUNT = 0

    def set_path_constraints(self, upper_bounds: List[float], lower_bounds: List[float], n_rows, n_cols) -> None:
        self.path_constraints = [
            np.array(upper_bounds).reshape(n_rows, n_cols),
            np.array(lower_bounds).reshape(n_rows, n_cols)
        ]

    def set_border_cells(self, dynamic_upper_bounds: List[float], dynamic_lower_bounds: List[float], n_rows, n_cols) -> None:
        self.border_cells.dynamic_upper_bounds = np.array(dynamic_upper_bounds).reshape(n_rows, n_cols, 2)
        self.border_cells.dynamic_lower_bounds = np.array(dynamic_lower_bounds).reshape(n_rows, n_cols, 2)

    def reset_dynamic_constraints(self):
        """他車の焼き込みが更新されるたびに、全waypointの動的な余地を静的値へ戻す。

        【deepcopy を外した・2026-08-07 実測】ここは本物の地図(351 waypoints)で
        **1回 2.58ms** かかっていた。V2X が来るたびに走るので、制御周期(40Hz=25ms/tick)
        に対して無視できない。中身は copy.deepcopy の再帰で、プロファイルでは
        1回の呼び出しあたり deepcopy が 3159 回・numpy スカラの __deepcopy__ が 702 回。

        deepcopy は不要である:
          - ub / lb はスカラ。float() で足りる。
          - static_border_cells は ((x,y),(x,y)) のタプル。dynamic_border_cells は
            add_constraint と平滑化ループのどちらでも **代入で丸ごと差し替えられる**
            だけで、要素を書き換える箇所が無い（1005行・1255行）。したがって
            浅いタプルを作れば十分で、再帰的に複製する理由が無い。
        """
        for wp in self.waypoints:
            sbc = wp.static_border_cells
            wp.dynamic_border_cells = (tuple(sbc[0]), tuple(sbc[1]))
            wp.ub_sm = float(wp.ub)
            wp.lb_sm = float(wp.lb)

    def _adopt_width_from(self, source: 'ReferencePath', max_width: float) -> None:
        """Take corridor bounds from an already-measured path instead of raycasting.

        The occupancy grid is static, so the walls sit where `source` measured them.
        This path is the same track line displaced sideways (bt_navigator's avoidance
        offset), so for each waypoint we find the nearest measured waypoint and shift
        its bounds by our signed lateral displacement from it: move 1m to the left and
        there is 1m less room on the left and 1m more on the right.
        """
        src_xy = np.array([(wp.x, wp.y) for wp in source.waypoints])
        src_psi = np.array([wp.psi for wp in source.waypoints])
        src_ub = np.array([wp.ub for wp in source.waypoints])
        src_lb = np.array([wp.lb for wp in source.waypoints])

        own_xy = np.array([(wp.x, wp.y) for wp in self.waypoints])

        # Nearest measured waypoint for each of ours (one vectorised pass).
        d = own_xy[:, None, :] - src_xy[None, :, :]
        nearest = np.argmin(np.einsum('ijk,ijk->ij', d, d), axis=1)

        # Signed lateral displacement, positive to the left, in the measured
        # waypoint's frame -- the same convention _compute_width() uses for ub/lb.
        psi = src_psi[nearest]
        dx = own_xy[:, 0] - src_xy[nearest, 0]
        dy = own_xy[:, 1] - src_xy[nearest, 1]
        lateral = -dx * np.sin(psi) + dy * np.cos(psi)

        ub = np.clip(src_ub[nearest] - lateral, None, max_width)
        lb = np.clip(src_lb[nearest] - lateral, -max_width, None)

        for i, wp in enumerate(self.waypoints):
            # A path offset further than the corridor allows leaves no feasible room.
            # Collapse to a point rather than emitting an inverted interval; MPC's
            # safety-margin relaxation then handles it.
            if ub[i] < lb[i]:
                wp.ub = wp.lb = 0.0
            else:
                wp.ub = float(ub[i])
                wp.lb = float(lb[i])
            wp.static_border_cells = source.waypoints[nearest[i]].static_border_cells

        self.reset_dynamic_constraints()

    def set_v_ref(self, v_ref: List[float]) -> None:
        for wp, v in zip(self.waypoints, v_ref):
            wp.v_ref = v

    def _construct_path(self, wp_x, wp_y):
        """
        Construct path from given waypoints.
        :param wp_x: x coordinates of waypoints in global coordinates
        :param wp_y: y coordinates of waypoints in global coordinates
        :return: list of waypoint objects
        """

        if self.circular:
            # insert the first smoothing_distance points to the end of the list
            # FIXME: コースを循環させるときに始点と終点にギャップができないように要素を追加している。しかし、 smoothing_distance に応じて追加要素数を調整する必要があり、マジックナンバーが存在している
            wp_x = wp_x + wp_x[:self.smoothing_distance * 3]
            wp_y = wp_y + wp_y[:self.smoothing_distance * 3]

        # Number of waypoints
        n_wp = [max(1, int(np.sqrt((wp_x[i + 1] - wp_x[i]) ** 2 +
                            (wp_y[i + 1] - wp_y[i]) ** 2) /
                self.resolution)) for i in range(len(wp_x) - 1)]

        # Construct waypoints with specified resolution
        gp_x, gp_y = wp_x[-1], wp_y[-1]
        wp_x = [np.linspace(wp_x[i], wp_x[i+1], n_wp[i], endpoint=False).
                    tolist() for i in range(len(wp_x)-1)]
        wp_x = [wp for segment in wp_x for wp in segment] + [gp_x]
        wp_y = [np.linspace(wp_y[i], wp_y[i + 1], n_wp[i], endpoint=False).
                    tolist() for i in range(len(wp_y) - 1)]
        wp_y = [wp for segment in wp_y for wp in segment] + [gp_y]

        # Smooth path
        # With smoothing_distance == 0 the window average is just the point itself, so
        # skip the per-point np.mean() calls entirely (this runs on every rebuild).
        if self.smoothing_distance == 0:
            wp_xs = list(wp_x)
            wp_ys = list(wp_y)
        else:
            wp_xs = []
            wp_ys = []
            for wp_id in range(self.smoothing_distance, len(wp_x) -
                                                        self.smoothing_distance):
                wp_xs.append(np.mean(wp_x[wp_id - self.smoothing_distance:wp_id
                                                + self.smoothing_distance + 1]))
                wp_ys.append(np.mean(wp_y[wp_id - self.smoothing_distance:wp_id
                                                + self.smoothing_distance + 1]))

        # Construct list of waypoint objects
        waypoints = list(zip(wp_xs, wp_ys))
        # print(f"n_wp: {n_wp}, smooth_dist: {self.smoothing_distance}, len(wp_x): {len(wp_x)}, len way: {len(waypoints)}")
        waypoints = self._construct_waypoints(waypoints)

        return waypoints

    def _construct_waypoints(self, waypoint_coordinates):
        """
        Reformulate conventional waypoints (x, y) coordinates into waypoint
        objects containing (x, y, psi, kappa, ub, lb)
        :param waypoint_coordinates: list of (x, y) coordinates of waypoints in
        global coordinates
        :return: list of waypoint objects for entire reference path
        """

        # List containing waypoint objects
        waypoints = []

        # Iterate over all waypoints
        for wp_id in range(len(waypoint_coordinates) - 1):

            # Get start and goal waypoints
            current_wp = np.array(waypoint_coordinates[wp_id])
            next_wp = np.array(waypoint_coordinates[wp_id + 1])

            # Difference vector
            dif_ahead = next_wp - current_wp

            # Angle ahead
            psi = np.arctan2(dif_ahead[1], dif_ahead[0])

            # Distance to next waypoint
            dist_ahead = np.linalg.norm(dif_ahead, 2)

            # Get x and y coordinates of current waypoint
            x, y = current_wp[0], current_wp[1]

            # Compute local curvature at waypoint
            # first waypoint
            if wp_id == 0:
                kappa = 0
            else:
                prev_wp = np.array(waypoint_coordinates[wp_id - 1])
                dif_behind = current_wp - prev_wp
                angle_behind = np.arctan2(dif_behind[1], dif_behind[0])
                angle_dif = wrap_to_pi(psi - angle_behind)
                kappa = angle_dif / (dist_ahead + self.eps)

            waypoints.append(Waypoint(x, y, psi, kappa))

        return waypoints

    def _compute_length(self):
        """
        Compute length of center-line path as sum of euclidean distance between
        waypoints.
        :return: length of center-line path in m
        """
        segment_lengths = [0.0] + [self.waypoints[wp_id+1] - self.waypoints
                    [wp_id] for wp_id in range(len(self.waypoints)-1)]
        s = sum(segment_lengths)
        return s, segment_lengths

    def _is_obstacle_occupied(self, t_x, t_y):
        for i in range(-1, 2):
            for j in range(-1, 2):
                # Clip the coordinates to stay within map boundaries
                t_xi = np.clip(t_x + i, 0, self.map.width - 1)
                t_yj = np.clip(t_y + j, 0, self.map.height - 1)

                # Check if the cell is occupied
                if self.map.data[t_yj, t_xi] == 0:
                    return True
        # No obstacles detected
        return False

    def _compute_width(self, max_width):
        """
        Compute the width of the path by checking the maximum free space to
        the left and right of the center-line.
        :param max_width: maximum width of the path.
        """

        # Iterate over all waypoints
        for wp_id, wp in enumerate(self.waypoints):
            left_angle = wrap_to_pi(wp.psi + math.pi / 2)
            right_angle = wrap_to_pi(wp.psi - math.pi / 2)

            # Get pixel coordinates of waypoint
            wp_x, wp_y = self.map.w2m(wp.x, wp.y)

            # List containing information for current waypoint
            width_info = [] # [0]: left min_width, [1]: left border_cell, [2]: right_width, [3]: right border_cell
            wp_x_w, wp_y_w = self.map.m2w(wp_x, wp_y)
            # Check width left and right of the center-line
            for i, dir in enumerate(['left', 'right']):
                # Get angle orthogonal to path in current direction
                angle = left_angle if dir == 'left' else right_angle

                # Get border cell to orthogonal vector in map coordinates
                t_x, t_y = self.map.w2m(wp_x_w + max_width * np.cos(angle), wp_y_w
                                        + max_width * np.sin(angle))
                # Compute distance to orthogonal cell on path border
                b_value, b_cell = self._get_min_width(wp_x_w, wp_y_w, wp_x, wp_y, t_x, t_y, max_width)

                # Add information to list for current waypoint
                width_info.append(b_value)
                width_info.append(b_cell)

            # Set waypoint attributes with width to the left and right
            wp.ub = width_info[0]
            wp.lb = -1 * width_info[2]  # minus can be assumed as waypoints
            # represent center-line of the path
            # Set border cells of waypoint
            wp.static_border_cells = (width_info[1], width_info[3])   # (left_border_cell(x,y), right_border_cell(x,y))

        self.reset_dynamic_constraints()

    def _get_min_width(self, wp_x_w, wp_y_w, wp_x, wp_y, t_x, t_y, max_width):
        """
        Compute the minimum distance between the current waypoint and the
        orthogonal cell on the border of the path
        :param wp_x_w: x coordinate of the reference cell in world coordinates
        :param wp_y_w: y coordinate of the reference cell in world coordinates
        :param wp_x: x coordinate of the reference cell in map coordinates
        :param wp_y: y coordinate of the reference cell in map coordinates
        :param t_x: x coordinate of border cell in map coordinates
        :param t_y: y coordinate of border cell in map coordinates
        :param max_width: maximum path width in m
        :return: min_width to border and corresponding cell
        """

        min_width = max_width
        path_x = np.array([])
        path_y = np.array([])

        # Search around the target cell for obstacles
        for i in range(-1, 2):
            for j in range(-1, 2):
                # Clip the coordinates to stay within map boundaries
                t_xi = np.clip(t_x + i, 0, self.map.width - 1)
                t_yj = np.clip(t_y + j, 0, self.map.height - 1)

                # Get the line from the waypoint to the target cell
                x_list, y_list, _ = line_aa(wp_x, wp_y, t_xi, t_yj)
                # Check for occupied cells (obstacles)
                occupied_indices = self.map.data[y_list, x_list] == 0

                if np.any(occupied_indices):
                    # If there are obstacles, find the nearest one
                    obstacle_index = np.argmax(occupied_indices)
                    obstacle_x = x_list[obstacle_index]
                    obstacle_y = y_list[obstacle_index]
                    min_cell = self.map.m2w(obstacle_x, obstacle_y)
                    min_width = np.hypot(wp_x_w - min_cell[0], wp_y_w - min_cell[1])
                    return min_width, min_cell
                else:
                    # If no obstacles are found, add free space coordinates
                    x_list = ma.masked_array(x_list, mask=occupied_indices).compressed()
                    y_list = ma.masked_array(y_list, mask=occupied_indices).compressed()
                    path_x = np.append(path_x, x_list)
                    path_y = np.append(path_y, y_list)

        # If no obstacles are detected, calculate the distance to the farthest free cell
        if path_x.size > 0 and path_y.size > 0:
            min_index = np.argmin(np.hypot(path_x - t_x, path_y - t_y))
            min_cell = self.map.m2w(path_x[min_index], path_y[min_index])
            min_width = np.hypot(wp_x_w - min_cell[0], wp_y_w - min_cell[1])

        return min_width, min_cell

    def compute_speed_profile(self, Constraints):
        """
        Compute a speed profile for the path. Assign a reference velocity
        to each waypoint based on its curvature.
        :param Constraints: constraints on acceleration and velocity
        curvature of the path
        """

        # Set optimization horizon
        N = self.n_waypoints - 1
        if N < 2:
            logging.getLogger(__name__).warning("Path too short for speed profile computation!")
            return False

        # Constraints
        a_min = np.ones(N-1) * Constraints['a_min']
        a_max = np.ones(N-1) * Constraints['a_max']
        v_min = np.ones(N) * Constraints['v_min']
        v_max = np.ones(N) * Constraints['v_max']

        # Maximum lateral acceleration
        ay_max = Constraints['ay_max']

        # Inequality Matrix
        D1 = np.zeros((N-1, N))

        # Iterate over horizon
        for i in range(N):

            # Get information about current waypoint
            current_waypoint = self.get_waypoint(i)
            next_waypoint = self.get_waypoint(i+1)
            # distance between waypoints
            li = next_waypoint - current_waypoint
            # curvature of waypoint
            ki = current_waypoint.kappa

            # Fill operator matrix
            # dynamics of acceleration
            if i < N-1:
                D1[i, i:i+2] = np.array([-1/(2*li), 1/(2*li)])

            # Compute dynamic constraint on velocity
            v_max_dyn = np.sqrt(ay_max / (np.abs(ki) + self.eps))
            if v_max_dyn < v_max[i]:
                v_max[i] = v_max_dyn

        # Construct inequality matrix
        D1 = sparse.csc_matrix(D1)
        D2 = sparse.eye(N)
        D = sparse.vstack([D1, D2], format='csc')

        # Get upper and lower bound vectors for inequality constraints
        l = np.hstack([a_min, v_min])
        u = np.hstack([a_max, v_max])

        # Set cost matrices
        P = sparse.eye(N, format='csc')
        q = -1 * v_max

        # Solve optimization problem
        problem = osqp.OSQP()
        problem.setup(P=P, q=q, A=D, l=l, u=u, verbose=False)
        speed_profile = problem.solve().x

        # Assign reference velocity to every waypoint
        for i, wp in enumerate(self.waypoints[:-1]):
            wp.v_ref = speed_profile[i]

        if self.circular:
            self.waypoints[-1].v_ref = self.waypoints[-2].v_ref
        else:
            self.waypoints[-1].v_ref = 0.0

        return True

    def get_waypoint(self, wp_id):
        """
        Get waypoint corresponding to wp_id. Circular indexing supported.
        :param wp_id: unique waypoint ID
        :return: waypoint object
        """

        # Allow circular indexing if circular path
        if wp_id >= self.n_waypoints and self.circular:
            wp_id = np.mod(wp_id, self.n_waypoints)
        # Terminate execution if end of path reached
        elif wp_id >= self.n_waypoints and not self.circular:
            # print('Reached end of path!')
            wp_id = self.n_waypoints - 1
            # exit(1)

        return self.waypoints[wp_id]

    def show(self, ax, display_drivable_area=True):
        """
        Display path object on provided axis.
        :param ax: Matplotlib axis object to plot on
        :param display_drivable_area: If True, display arrows indicating width of drivable area
        """

        # Clear the axis
        ax.cla()

        # Disable ticks
        ax.set_xticks([])
        ax.set_yticks([])

        # Plot map in gray-scale and set extent to match world coordinates
        # canvas = np.ones(self.map.data.shape)
        # canvas = np.flipud(self.map.data)
        canvas = self.map.data

        # print(self.map.origin)
        ax.imshow(canvas, cmap='gray',
                  extent=[self.map.origin[0], self.map.origin[0] +
                          self.map.width * self.map.resolution,
                          self.map.origin[1], self.map.origin[1] +
                          self.map.height * self.map.resolution], vmin=0.0,
                  vmax=1.0)

        # Get x and y coordinates for all waypoints
        wp_x = np.array([wp.x for wp in self.waypoints])
        wp_y = np.array([wp.y for wp in self.waypoints])

        # Get x and y locations of border cells for upper and lower bound
        wp_ub_x = np.array([wp.static_border_cells[0][0] for wp in self.waypoints])
        wp_ub_y = np.array([wp.static_border_cells[0][1] for wp in self.waypoints])
        wp_lb_x = np.array([wp.static_border_cells[1][0] for wp in self.waypoints])
        wp_lb_y = np.array([wp.static_border_cells[1][1] for wp in self.waypoints])

        # Plot waypoints
        colors = [wp.v_ref for wp in self.waypoints]
        ax.scatter(wp_x, wp_y, c=WAYPOINTS, s=10)

        # Plot arrows indicating drivable area
        if display_drivable_area:
            ax.quiver(wp_x, wp_y, wp_ub_x - wp_x, wp_ub_y - wp_y, scale=1,
                      units='xy', width=0.2*self.resolution, color=DRIVABLE_AREA,
                      headwidth=1, headlength=0)
            ax.quiver(wp_x, wp_y, wp_lb_x - wp_x, wp_lb_y - wp_y, scale=1,
                      units='xy', width=0.2*self.resolution, color=DRIVABLE_AREA,
                      headwidth=1, headlength=0)

        # Plot border of path
        bl_x = np.array([wp.static_border_cells[0][0] for wp in self.waypoints] +
                        [self.waypoints[0].static_border_cells[0][0]])
        bl_y = np.array([wp.static_border_cells[0][1] for wp in self.waypoints] +
                        [self.waypoints[0].static_border_cells[0][1]])
        br_x = np.array([wp.static_border_cells[1][0] for wp in self.waypoints] +
                        [self.waypoints[0].static_border_cells[1][0]])
        br_y = np.array([wp.static_border_cells[1][1] for wp in self.waypoints] +
                        [self.waypoints[0].static_border_cells[1][1]])

        # If circular path, connect start and end point
        if self.circular:
            ax.plot(bl_x, bl_y, color='#5E5E5E')
            ax.plot(br_x, br_y, color='#5E5E5E')
        # If not circular, close path at start and end
        else:
            ax.plot(bl_x[:-1], bl_y[:-1], color=OBSTACLE)
            ax.plot(br_x[:-1], br_y[:-1], color=OBSTACLE)
            ax.plot((bl_x[-2], br_x[-2]), (bl_y[-2], br_y[-2]), color=OBSTACLE)
            ax.plot((bl_x[0], br_x[0]), (bl_y[0], br_y[0]), color=OBSTACLE)

        # Plot dynamic path constraints
        # Get x and y locations of border cells for upper and lower bound
        if (self.border_cells.current_wp_id is not None) and \
           (self.border_cells.current_wp_id < len(self.border_cells.dynamic_upper_bounds)):
            dynamic_upper_bounds = self.border_cells.dynamic_upper_bounds[self.border_cells.current_wp_id]
            dynamic_lower_bounds = self.border_cells.dynamic_lower_bounds[self.border_cells.current_wp_id]
            wp_ub_x = dynamic_upper_bounds[:,0]
            wp_ub_y = dynamic_upper_bounds[:,1]
            wp_lb_x = dynamic_lower_bounds[:,0]
            wp_lb_y = dynamic_lower_bounds[:,1]
        else:
            wp_ub_x = np.array([wp.dynamic_border_cells[0][0] for wp in self.waypoints] +
                               [self.waypoints[0].static_border_cells[0][0]])
            wp_ub_y = np.array([wp.dynamic_border_cells[0][1] for wp in self.waypoints] +
                               [self.waypoints[0].static_border_cells[0][1]])
            wp_lb_x = np.array([wp.dynamic_border_cells[1][0] for wp in self.waypoints] +
                               [self.waypoints[0].static_border_cells[1][0]])
            wp_lb_y = np.array([wp.dynamic_border_cells[1][1] for wp in self.waypoints] +
                               [self.waypoints[0].static_border_cells[1][1]])
        ax.plot(wp_ub_x[0:-1], wp_ub_y[0:-1], c=PATH_CONSTRAINTS)
        ax.plot(wp_lb_x[0:-1], wp_lb_y[0:-1], c=PATH_CONSTRAINTS)

        # for seg in self.free_segs:
        #     ax.plot([seg[0][0], seg[1][0]], [seg[0][1], seg[1][1]], "o-", c='blue', markersize=2, linewidth=2)

        # for seg in self.select_free_segs:
        #     ax.plot([seg[0][0], seg[1][0]], [seg[0][1], seg[1][1]], "o-", c='red', markersize=2, linewidth=1)

        # for ub, prev_ub in self.modified_ub:
        #     ax.plot([prev_ub[0], ub[0]], [prev_ub[1], ub[1]], "o-", c='red', markersize=2, linewidth=1)
        # for lb, prev_lb in self.modified_lb:
        #     ax.plot([prev_lb[0], lb[0]], [prev_lb[1], lb[1]], "o-", c='red', markersize=2, linewidth=1)

        # self.cols = np.array(self.cols)
        # print(len(self.cols))
        # for i, cols in enumerate(self.upper_cols):
        #     COLOR = ['red', 'blue', 'green', 'yellow']
        #     ax.plot(cols[0], cols[1], "o-", color=COLOR[i%4], markersize=2, linewidth=1)
        # for i, cols in enumerate(self.lower_cols):
        #     COLOR = ['red', 'blue', 'green', 'yellow']
        #     ax.plot(cols[0], cols[1], "*--", color=COLOR[i%4], markersize=2, linewidth=2)

        # Plot obstacles
        # for obstacle in self.map.obstacles:
        #     obstacle.show(ax=ax)


    def update_simple_path_constraints(self, N, safety_margin):
        """全waypointぶんのコリドー行列を作り直す。

        【67.5ms -> ベクトル化・2026-08-07 実測】ここは二重ループで
        (n_waypoints-1) x N = 351x20 = 7020 要素を1つずつ計算しており、本物のコースで
        **1回 67.5ms** かかっていた。しかも mpc_controller._update_reference_path_from_topic()
        から **bt_navigator が経路を publish するたび毎回** 呼ばれる（update_by_topic: true）。
        制御周期は 40Hz = 25ms/tick なので、これ1つで tick を丸ごと飛ばす。
        制御周期は壁ペナルティを作る隠れ変数（[[control_rate_is_the_hidden_variable]]）で、
        実測でも制御周期が 25〜40Hz の間で暴れていた。

        本質は「無駄な再計算」である。行 wp_id は waypoint wp_id..wp_id+N-1 の値を並べた
        だけで、各 waypoint の値は wp_id に依存しない。つまりこの行列は **長さ
        n_waypoints のベクトルのスライディングウィンドウ**であり、同じ値を N 回ずつ
        計算し直していた。waypoint ごとに1回だけ計算して、あとは添字で並べ替えればよい。

        ⚠️ 出力は元の実装と **ビット単位で一致** させること（コリドーは全ての挙動の土台で、
        ここが 1cm ずれるとレース結果が変わる）。scripts/gap_verify.py の試験0が
        旧実装との一致を assert している。
        """
        n_wp = self.n_waypoints

        # waypoint ごとの値を1回だけ計算する
        psi = np.fromiter((wp.psi for wp in self.waypoints), float, n_wp)
        x = np.fromiter((wp.x for wp in self.waypoints), float, n_wp)
        y = np.fromiter((wp.y for wp in self.waypoints), float, n_wp)
        ub_sm = np.fromiter((wp.ub for wp in self.waypoints), float, n_wp) - safety_margin
        lb_sm = np.fromiter((wp.lb for wp in self.waypoints), float, n_wp) + safety_margin
        # 余裕を引いた結果が反転したら通れない。元実装と同じく両方 0 にする。
        infeasible = ub_sm < lb_sm
        ub_sm[infeasible] = 0.0
        lb_sm[infeasible] = 0.0

        # 境界セルの座標。元実装は wrap_to_pi(±pi/2 + psi) の cos/sin を使っているが、
        # cos/sin は 2pi 周期なので wrap_to_pi は結果に影響しない。展開すると
        #   cos(psi+pi/2) = -sin(psi),  sin(psi+pi/2) =  cos(psi)
        #   cos(psi-pi/2) =  sin(psi),  sin(psi-pi/2) = -cos(psi)
        # となり、上下とも (x - d*sin(psi), y + d*cos(psi)) の同じ形になる
        # （lb_sm は通常負なので、同じ式で反対側に落ちる）。
        s, c = np.sin(psi), np.cos(psi)
        ub_pt = np.stack([x - ub_sm * s, y + ub_sm * c], axis=1)   # (n_wp, 2)
        lb_pt = np.stack([x - lb_sm * s, y + lb_sm * c], axis=1)

        # 行 wp_id = waypoint wp_id..wp_id+N-1。get_waypoint() の折り返しを再現する:
        # 円環なら mod、そうでなければ最後の waypoint で頭打ち。
        idx = np.arange(n_wp - 1)[:, None] + np.arange(N)[None, :]
        if self.circular:
            idx = np.where(idx >= n_wp, idx % n_wp, idx)
        else:
            idx = np.minimum(idx, n_wp - 1)

        self.path_constraints = [ub_sm[idx], lb_sm[idx]]
        self.border_cells.dynamic_upper_bounds = ub_pt[idx]
        self.border_cells.dynamic_lower_bounds = lb_pt[idx]

    def update_simple_path_constraints_horizon(self, wp_id, N, safety_margin):
        # container for constraints and border cells
        upper_bounds = []
        lower_bounds = []
        dynamic_upper_bounds = []
        dynamic_lower_bounds = []

        for n in range(N):
            wp = self.get_waypoint(wp_id+n)

            # Subtract safety margin
            ub_sm = wp.ub - safety_margin
            lb_sm = wp.lb + safety_margin

            # Check feasibility of the path after subtracting safety margin
            if ub_sm < lb_sm:
                ub_sm = 0.0
                lb_sm = 0.0

            # Compute absolute angle of bound cell
            angle_ub = wrap_to_pi(math.pi / 2 + wp.psi)
            angle_lb = wrap_to_pi(-math.pi / 2 + wp.psi)
            # Compute cell on bound for computed distance ub_sm and lb_sm
            ub_sm_ls = wp.x + ub_sm * np.cos(angle_ub), wp.y + ub_sm * np.sin(
                    angle_ub)
            lb_sm_ls = wp.x - lb_sm * np.cos(angle_lb), wp.y - lb_sm * np.sin(
                    angle_lb)

            # Append results
            upper_bounds.append(ub_sm)
            lower_bounds.append(lb_sm)
            dynamic_upper_bounds.append(ub_sm_ls)
            dynamic_lower_bounds.append(lb_sm_ls)

        # Set dynamic bounds for show plot
        self.border_cells.dynamic_upper_bounds[wp_id] = np.array(dynamic_upper_bounds).reshape(N, 2)
        self.border_cells.dynamic_lower_bounds[wp_id] = np.array(dynamic_lower_bounds).reshape(N, 2)

        return np.array(upper_bounds), np.array(lower_bounds)

    def subtract_obstacles(self, wp_id, N, ub, lb, obstacles, safety_margin,
                           rival_margin_scale=1.0, band=None):
        """静的コリドー [lb, ub] から他車ぶんを引き、通れる隙間を1本選んで返す。

        【ギャップ追従・2026-08-07】占有格子のレイキャスト版 update_path_constraints()（削除済）
        を置き換えたもの。実測（scripts/gap_verify.py で再現可）:

          - 他車が居なければ、レイキャスト版と静的コリドーは同じ答えを出していた。
            ub/lb の差は中央値 1cm・最大 15.7cm で全部レイキャスト版が狭くなる向き
            （＝格子 0.1m の量子化誤差）。にもかかわらず 0.18ms 対 3.32ms で **19倍**。
            つまりレイキャストは壁について何も新しいことを見つけていなかった。
          - 隙間が2本に割れると 16.3ms。制御周期 40Hz = 25ms/tick をほぼ食う。
            原因は隙間の組合せを itertools.product で全展開していたこと。
          - さらにレイキャスト版には欠陥があり、走路中央を塞がれると 488ステップ中
            86件(17.6%)で **他車を含むコリドー**を返していた。うち85件は
            「隙間が safety_margin ぶん取れない → 回避を諦めて静的境界へ戻る」分岐。
            左に 2.95m の通れる隙間があるのに全幅へ戻る、という壊れ方だった。

        なぜ格子が要らないか: 他車は V2X から円 (cx, cy, r) として来る。レイキャスト版は
        その円を 0.1m セルへ焼き、横断線をラスタライズして縁を読み直していた。円という
        情報を捨ててから復元しているだけで、しかも「どの占有セルがどの車か」を失うので
        隙間の繋がりを product で推測し直す必要が生じていた。ここでは円のまま
        waypoint の法線軸へ射影して区間を引く。O(N × 他車数) で済む。

        :param ub, lb: 静的コリドー（update_simple_path_constraints が前計算した値）
        :param obstacles: [(cx, cy, r), ...] V2X の予測位置。空なら ub/lb をそのまま返す
        :param safety_margin: 壁に対する余裕。他車には rival_margin_scale を掛けた値を使う
        :param band: (lo, hi) いまの e_y を中心とした許容帯。隙間の選択に使う。
                     None なら最大幅の隙間を選ぶ
        :return: (ub, lb) いずれも長さ N の ndarray
        """
        ub = np.asarray(ub, dtype=float).copy()
        lb = np.asarray(lb, dtype=float).copy()
        if not obstacles:
            return ub, lb

        rival_margin = safety_margin * rival_margin_scale
        rx = np.fromiter((o[0] for o in obstacles), float, len(obstacles))
        ry = np.fromiter((o[1] for o in obstacles), float, len(obstacles))
        rr = np.fromiter((o[2] for o in obstacles), float, len(obstacles))

        for n in range(N):
            lo, hi = lb[n], ub[n]
            if hi <= lo:
                continue

            wp = self.get_waypoint(wp_id + n)
            c, s = math.cos(wp.psi), math.sin(wp.psi)
            dx, dy = rx - wp.x, ry - wp.y
            ds = dx * c + dy * s        # 縦（進行方向）
            # 横断線が円を切る弦の半幅。ds が半径を超える車はこの断面に居ない。
            h2 = rr * rr - ds * ds
            hit = h2 > 0.0
            if not np.any(hit):
                continue
            dn = (-dx * s + dy * c)[hit]   # 横（左が正）
            half = np.sqrt(h2[hit]) + rival_margin

            # 塞がれた区間を静的コリドーから引く
            gaps = [(lo, hi)]
            for b0, b1 in zip(dn - half, dn + half):
                nxt = []
                for g0, g1 in gaps:
                    if b1 <= g0 or b0 >= g1:
                        nxt.append((g0, g1))
                        continue
                    if b0 > g0:
                        nxt.append((g0, b0))
                    if b1 < g1:
                        nxt.append((b1, g1))
                gaps = nxt
                if not gaps:
                    break

            if not gaps:
                # 他車が断面を完全に覆っている。
                #
                # 【方針変更・2026-08-08】以前はここでコリドーを静的な中点へ潰して
                # 「前へ出るな」と伝えていた。潰すと MPC は横の自由度を失い、速度も
                # ほぼ0になる。実測(run 20260808-195316)では他車2台に挟まれた時点で
                # 完全停止し、そこから IsStuck -> 脱出 -> 後方が塞がって後退できない、
                # と連鎖して1周もできなかった。race49(クラウド・敗戦)の 211秒停止も
                # 同じ形。**止まると復帰に15秒かかる**ので、この取引は割に合わない。
                #
                # 他車は壁ではない。硬い制約は壁だけにして、他車ぶんは諦めて通る。
                # 上位チーム(race50)も相手は QP のソフト制約(opp項)で、挟まれても
                # 平均 4.92m/s を維持している（[[gmpcc_team_architecture]]）。
                # 接触ペナルティは払う前提の判断（[[penalties_are_acceptable_for_speed]]）。
                #
                # ⚠️ 旧実装の欠陥「走路中央を塞がれた場面の17.6%で他車を含むコリドーを
                #    返す」と**同じ結果**になるが、あれは「避けられるのに避けなかった」
                #    誤りで、ここは「どうやっても避けられない」場合。区別すること。
                #    避けられる場合は下の gaps 選択が働くのでここには来ない。
                if self.COLLAPSE_WHEN_FULLY_BLOCKED:
                    lb[n] = ub[n] = 0.5 * (lo + hi)
                else:
                    lb[n], ub[n] = lo, hi     # 壁だけを守って通る
                continue

            # 【MIN_GAP_WIDTH でここを捨ててはいけない・2026-08-07】
            # 当初この直前で幅 < MIN_GAP_WIDTH の隙間を捨て、全滅したら静的コリドーの
            # 中点へ潰していた。**その中点は他車の内側でありうる**（走路中央を1台に
            # 塞がれた場合がまさにそれ）。旧実装を否定した理由と同じ壊れ方なので、
            # 隙間は捨てず「一番ましな隙間」を必ず選び、狭すぎるときだけその**隙間の**
            # 中点へ潰す。こうすれば潰した点は必ず他車と他車の**あいだ**に落ちる。
            if band is not None:
                b0, b1 = band
                g = max(gaps, key=lambda g: min(g[1], b1) - max(g[0], b0))
                # 【使えない隙間なら帯を捨てて一番広い隙間を採る・2026-08-08 実測で追加】
                # 帯（いまの e_y ±search_band=1.0m）との**重なり**で選ぶので、
                # どれだけ広くても 1.0m より外の隙間は永久に選ばれない。全部の重なりが
                # 負のときは max が「一番マシ＝一番近い」を返すため、**空いている
                # アウト側があっても毎回イン側へ突っ込む**。
                # 実測（t48 ライン・真のクリアランス1.20mを割るまでの空き）:
                #     s= 73.8 (T2) 左 4.08m / 右 0.58m   広い側は 4.08m 先
                #     s=186.1 (T4) 左 3.96m / 右 1.12m   同 3.96m 先
                #     s=279.0 (T8) 左 2.80m / 右 0.94m   同 2.80m 先
                #     s=268.1 (T8) 左 1.14m / 右 3.54m   同 3.54m 先
                # T2/T4/T8 のすべてで広い側が帯の外にあり、選択肢に入っていなかった。
                # race53 では s=71〜75 で **55.6秒** 止まったが、そのとき左は 4.06m
                # 空いていて自車は右（残り0.60m）に居た。
                #
                # 帯は「毎tick 走路中心へ大回りし直すのを防ぐ」ための速度対策
                # （search_band 導入で -6.1秒）なので、**通れているうちは尊重する**。
                # 通れないときだけ捨てる、という条件にすれば速度の利得は保てる。
                if (g[1] - g[0]) < self.BAND_ESCAPE_WIDTH:
                    widest = max(gaps, key=lambda gg: gg[1] - gg[0])
                    if (widest[1] - widest[0]) > (g[1] - g[0]):
                        g = widest
            else:
                g = max(gaps, key=lambda g: g[1] - g[0])
            if g[1] - g[0] < self.MIN_GAP_WIDTH:
                # 【潰さず MIN_GAP_WIDTH まで広げる・2026-08-08】1点へ潰すと横の自由度が
                # 0 になり、QP の速度もほぼ0になる（＝上の「完全に塞がれた」場合と同じ
                # 止まり方をする）。狭いなりに通る幅を与え、壁だけは必ず守る。
                mid = 0.5 * (g[0] + g[1])
                half = 0.5 * self.MIN_GAP_WIDTH
                lb[n] = max(lo, mid - half)
                ub[n] = min(hi, mid + half)
                if ub[n] <= lb[n]:          # 壁に挟まれて取れない場合だけ諦める
                    lb[n] = ub[n] = min(hi, max(lo, mid))
            else:
                lb[n], ub[n] = g
        return ub, lb
