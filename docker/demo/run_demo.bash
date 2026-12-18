#!/usr/bin/env bash
# Headless EGO-Swarm demo: the repository's swarm.launch scenario (10 drones swap
# sides of a 36 x 20 m random forest) without rviz, evaluated by swarm_monitor.py
# with the quantities of the paper's Table II.
#
# Environment:
#   DEMO_DENSITIES  space-separated name:obs_num:circle_num (default "repo:200:200",
#                   the map of swarm.launch; Table II-style sweep, e.g.
#                   "d0.42:302:0 d0.28:202:0 d0.14:101:0 d0.00:0:0" on the 720 m2 forest)
#   DEMO_TRIALS     trials per density (default 1; the map is re-drawn every run)
#   DEMO_MAX_VEL    velocity limit in m/s (default 2.0, as in the repo and the paper)
#   DEMO_TIMEOUT    seconds of flight per trial before giving up (default 180)
#   DEMO_OUT_DIR    where per-trial JSON and launch logs go (default: a temp dir)
set -u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR:-/ws}/devel/setup.bash"

DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DENSITIES="${DEMO_DENSITIES:-repo:200:200}"
TRIALS="${DEMO_TRIALS:-1}"
MAX_VEL="${DEMO_MAX_VEL:-2.0}"
TIMEOUT="${DEMO_TIMEOUT:-180}"
DEMO_OUT_DIR="${DEMO_OUT_DIR:-$(mktemp -d -t ego_swarm_XXXXXX)}"
export DEMO_OUT_DIR ROS_HOME="${DEMO_OUT_DIR}/ros"
mkdir -p "${ROS_HOME}"
echo "[demo] output dir: ${DEMO_OUT_DIR}; max_vel=${MAX_VEL} m/s"

for dens in ${DENSITIES}; do
  IFS=: read -r name obs circ <<< "${dens}"
  for trial in $(seq 1 "${TRIALS}"); do
    label="${name}_t${trial}"
    echo "[demo] === trial ${label}: ${obs} cylinders + ${circ} rings ==="
    roslaunch "${DEMO_DIR}/demo_swarm.launch" obs_num:="${obs}" circle_num:="${circ}" \
      max_vel:="${MAX_VEL}" > "${DEMO_OUT_DIR}/${label}_launch.log" 2>&1 &
    launch_pid=$!
    roscore_wait=0
    until rostopic list > /dev/null 2>&1 || [ "${roscore_wait}" -ge 60 ]; do
      sleep 1; roscore_wait=$((roscore_wait + 1))
    done
    python3 "${DEMO_DIR}/swarm_monitor.py" _label:="${label}" _timeout:="${TIMEOUT}" \
      2>&1 | grep --line-buffered '\[demo\]'
    kill -INT "${launch_pid}" 2> /dev/null
    wait "${launch_pid}" 2> /dev/null
  done
done

python3 - "${DEMO_OUT_DIR}" << 'PYEOF'
import glob
import json
import re
import sys

out = sys.argv[1]
rows = [json.load(open(f)) for f in sorted(glob.glob(out + '/*.json'))]
ansi = re.compile(r'\x1b\[[0-9;]*m')
tcal = re.compile(r'total time:([0-9.eE+-]+)')
groups = {}
for r in rows:
    name = r['label'].rsplit('_t', 1)[0]
    with open('%s/%s_launch.log' % (out, r['label']), errors='replace') as f:
        r['t_cal'] = [float(m) for m in tcal.findall(ansi.sub('', f.read()))]
    groups.setdefault(name, []).append(r)
print('[demo] SUMMARY (paper Table II, 10 drones: 0.42 obs/m2 d_fly 49.4 m, vel 1.61 m/s, '
      'd_safe 0.208 m, t_cal 5.00 ms; 0.28: 45.4/1.59/0.22/2.87; 0.14: 43.7/1.57/0.266/1.21; '
      '0: 42.2/1.55/-/0.49)')
ok_all = bool(rows)
for name, rs in groups.items():
    succ = [r for r in rs if r['success']]
    ok_all = ok_all and len(succ) == len(rs)

    def mean(key, rows=succ):
        vals = [r[key] for r in rows if r[key] is not None]
        return sum(vals) / len(vals) if vals else float('nan')
    safe = [r['d_safe'] for r in succ if r['d_safe'] is not None]
    tc = [t for r in rs for t in r['t_cal']]
    print('[demo] %-6s success %d/%d  d_fly %.1f m  vel %.2f m/s  d_safe(min) %s  '
          'min_inter_drone %.2f m  t_cal %s (%d replans)' % (
              name, len(succ), len(rs), mean('d_fly'), mean('vel'),
              '%.3f m' % min(safe) if safe else 'n/a',
              min([r['d_swarm'] for r in rs]),
              '%.2f ms' % (1000.0 * sum(tc) / len(tc)) if tc else 'n/a', len(tc)))
print('[demo] RESULT: %s' % ('PASS' if ok_all else 'FAIL'))
PYEOF
