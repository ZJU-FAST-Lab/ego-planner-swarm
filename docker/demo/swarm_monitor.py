#!/usr/bin/env python3
"""Headless evaluator for the EGO-Swarm 10-drone swap scenario (swarm.launch).

Samples the odometry of all drones at 20 Hz until every drone is within
GOAL_TOL of its goal (or a timeout) and reports the quantities of the paper's
Table II: flight distance d_fly, average velocity, the closest distance to an
obstacle d_safe, plus the minimum distance between drones. A trial counts as a
success when every drone reaches its goal, no drone comes closer than
OBS_COLLISION m to an obstacle point and no pair closer than SWARM_COLLISION m.

One ``[demo] TRIAL ...`` line is printed and the numbers are written as JSON to
``$DEMO_OUT_DIR`` (or a temporary directory).
"""
import json
import os
import tempfile

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

N = 10
YS = np.array([-9.0, -7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0, 9.0])
STARTS = np.stack([np.full(N, -20.0), YS, np.full(N, 0.1)], axis=1)
GOALS = np.stack([np.full(N, 20.0), -YS, np.full(N, 1.0)], axis=1)
GOAL_TOL = 1.0
MOVE_TOL = 0.2
OBS_COLLISION = 0.1     # m between drone centre and an obstacle voxel centre
SWARM_COLLISION = 0.4   # m between drone centres (two 0.2 m radii as in the paper)


class Monitor:
    def __init__(self):
        self.pos = [None] * N
        self.tree = None
        self.map_seen = False
        self.subs = [rospy.Subscriber('/drone_%d_visual_slam/odom' % i, Odometry,
                                      self.odom_cb, i, queue_size=1) for i in range(N)]
        self.map_sub = rospy.Subscriber('/map_generator/global_cloud', PointCloud2,
                                        self.map_cb, queue_size=1)

    def odom_cb(self, msg, i):
        p = msg.pose.pose.position
        self.pos[i] = np.array([p.x, p.y, p.z])

    def map_cb(self, msg):
        if self.map_seen:
            return
        pts = np.array([q[:3] for q in point_cloud2.read_points(msg, skip_nans=True)])
        self.tree = cKDTree(pts) if len(pts) else None
        self.map_seen = True


def main():
    rospy.init_node('swarm_monitor', anonymous=True)
    label = rospy.get_param('~label', 'trial')
    timeout = float(rospy.get_param('~timeout', 240.0))
    mon = Monitor()

    deadline = rospy.Time.now() + rospy.Duration(120.0)
    while not rospy.is_shutdown() and (any(p is None for p in mon.pos) or not mon.map_seen):
        if rospy.Time.now() > deadline:
            print('[demo] TRIAL %s ERROR: no odometry/map after 120 s' % label, flush=True)
            return
        rospy.sleep(0.2)
    n_obs = 0 if mon.tree is None else mon.tree.n
    print('[demo] %s: map with %d obstacle points, %d drones up' % (label, n_obs, N), flush=True)

    rate = rospy.Rate(20)
    t0 = rospy.Time.now()
    last = STARTS.copy()  # path length counted from the launch-file start points
    dist = np.zeros(N)
    t_dep = [None] * N
    t_arr = [None] * N
    d_safe = np.inf
    d_swarm = np.inf
    while not rospy.is_shutdown():
        now = (rospy.Time.now() - t0).to_sec()
        cur = np.array(mon.pos)
        dist += np.linalg.norm(cur - last, axis=1)
        last = cur
        if mon.tree is not None:
            d_safe = min(d_safe, float(mon.tree.query(cur)[0].min()))
        dd = np.linalg.norm(cur[:, None, :] - cur[None, :, :], axis=2)
        d_swarm = min(d_swarm, float(dd[np.triu_indices(N, 1)].min()))
        for i in range(N):
            if t_dep[i] is None and np.linalg.norm(cur[i, :2] - STARTS[i, :2]) > MOVE_TOL:
                t_dep[i] = now
            if t_arr[i] is None and np.linalg.norm(cur[i] - GOALS[i]) < GOAL_TOL:
                t_arr[i] = now
        if all(t is not None for t in t_arr) or now > timeout:
            break
        rate.sleep()

    reached = [t is not None for t in t_arr]
    flights = [(dist[i], t_arr[i] - t_dep[i]) for i in range(N)
               if reached[i] and t_dep[i] is not None and t_arr[i] > t_dep[i]]
    d_fly = float(np.mean([f[0] for f in flights])) if flights else float('nan')
    vel = float(np.mean([f[0] / f[1] for f in flights])) if flights else float('nan')
    t_all = max(t for t in t_arr if t is not None) - min(t for t in t_dep if t is not None) \
        if all(reached) else float('nan')
    success = all(reached) and d_safe > OBS_COLLISION and d_swarm > SWARM_COLLISION
    res = {'label': label, 'success': bool(success), 'reached': int(sum(reached)),
           'obstacle_points': int(n_obs), 'd_fly': d_fly, 'vel': vel,
           'd_safe': None if np.isinf(d_safe) else d_safe, 'd_swarm': d_swarm,
           'swarm_time': t_all}
    print('[demo] TRIAL %s success=%s reached=%d/%d swarm_time=%.1fs d_fly=%.1f m vel=%.2f m/s '
          'd_safe=%s min_inter_drone=%.2f m' % (
              label, success, sum(reached), N, t_all, d_fly, vel,
              'n/a' if np.isinf(d_safe) else '%.3f m' % d_safe, d_swarm), flush=True)
    out_dir = os.environ.get('DEMO_OUT_DIR') or tempfile.mkdtemp(prefix='ego_swarm_')
    with open(os.path.join(out_dir, label + '.json'), 'w') as f:
        json.dump(res, f, indent=1)


if __name__ == '__main__':
    main()
