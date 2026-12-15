"""Replay from the workspace root with ROS_LOCALHOST_ONLY=1 in an empty domain."""
import hashlib, json, os, signal, subprocess, sys, time, traceback
from pathlib import Path
import yaml
from PIL import Image
import rclpy
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from std_srvs.srv import Trigger
from nav2_msgs.srv import GetCostmap, LoadMap
from nav_msgs.srv import GetMap
sys.path.insert(0, 'src/navigation2/nav2_map_server/test/stress')
from live_map_switch_stress import LiveProbe, switch, digest

assert os.environ['ROS_LOCALHOST_ONLY'] == '1' and os.environ['ROS_DOMAIN_ID'] == '91'
out = Path(os.environ['ROS_LOG_DIR']).parent
def expected(name):
    path = Path('sim/simulation_launcher/map', name + '.yaml').resolve()
    meta = yaml.safe_load(path.read_text())
    img = Image.open(path.parent / meta['image'])
    assert img.mode == 'L' and meta.get('mode','trinary') == 'trinary' and not meta['negate']
    grid = img.transpose(Image.FLIP_TOP_BOTTOM).point(
        [100 if 1-i/255 > meta['occupied_thresh'] else 0 if 1-i/255 < meta['free_thresh']
         else 255 for i in range(256)])
    return dict(path=str(path), width=img.width, height=img.height, frame='map',
                resolution=meta['resolution'], origin_x=meta['origin'][0], origin_y=meta['origin'][1],
                sha256=hashlib.sha256(grid.tobytes()).hexdigest())

def check_current(m):
    p.expected = m
    msg = p.call(p.get_map, GetMap.Request(), 10).map
    p.validate(msg)
    deadline = time.monotonic() + 12
    while True:
        g = p.call(p.global_costmap, GetCostmap.Request(), 10).map.metadata
        vals = [g.size_x, g.size_y, g.resolution, g.origin.position.x, g.origin.position.y]
        if all(abs(a - m[b]) < 1e-6 for a,b in zip(vals, ['width','height','resolution','origin_x','origin_y'])):
            break
        assert time.monotonic() < deadline, vals
        p.spin_until(lambda: False, .2)
    return dict(get_map_sha256=digest(msg), global_costmap=vals, states=p.health(),
                managers_active=True, stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec])

rclpy.init()
p = LiveProbe('/',out)
proc = None
helpers = []
log = (out/'bringup.log').open('w')
maps = {name:expected(name) for name in ['carto_turtle','small_world','big_map']}
report = dict(maps=maps, switches=[], passed=False)
try:
    p.spin_until(lambda:False, 1.2)
    assert p.node.get_node_names() == [p.node.get_name()], p.node.get_node_names()
    tf = StaticTransformBroadcaster(p.node)
    frames = []
    for parent,child in [('map','odom'),('odom','base_footprint'),('base_footprint','base_link')]:
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.header.stamp = p.node.get_clock().now().to_msg()
        t.transform.rotation.w = 1.
        frames.append(t)
    tf.sendTransform(frames)
    cmd = ['ros2','launch','nav2_bringup','bringup_launch.py','use_sim_time:=false',
           'use_composition:=True','map:='+maps['carto_turtle']['path']]
    report['launch'] = cmd
    report['helpers'] = [
        ['install/lib/capella_path_check/path_check', '--ros-args',
         '-r', '/local_costmap/costmap_raw:=/global_costmap/costmap_raw',
         '-r', '/local_costmap/published_footprint:=/global_costmap/published_footprint'],
        ['install/lib/collision_recover_pkg/collision_recover_node', '--ros-args',
         '-r', 'cmd_vel:=/test_unused_cmd_vel']]
    for args in report['helpers']:
        helpers.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    deadline = time.monotonic()+50
    while True:
        assert proc.poll() is None and time.monotonic()<deadline, 'bringup failed or timed out'
        if all(c.service_is_ready() and p.call(c,Trigger.Request(),10).success for c in p.managers.values()):
            break
        p.spin_until(lambda:False,.3)
    report['initial'] = check_current(maps['carto_turtle'])
    last = report['initial']
    for name in ['small_world','big_map','missing','carto_turtle']:
        assert proc.poll() is None
        if name == 'missing':
            res = p.call(p.load,LoadMap.Request(map_url=str(out/'missing.yaml')),10)
            assert res.result != 0
            row = dict(name=name, result=res.result, **check_current(maps['big_map']))
            assert row['stamp'] == last['stamp']
            report['invalid'] = row
        else:
            secs = switch(p,maps[name],15)
            row = dict(name=name, result=0, response_seconds=secs, **check_current(maps[name]))
            assert tuple(row['stamp']) in p.messages and row['stamp'] != last['stamp']
            report['switches'].append(row)
            last = row
        print(json.dumps(row), flush=True)
    report['passed'] = True
except Exception:
    report['error'] = traceback.format_exc()
    print(report['error'])
finally:
    if proc and proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        proc.wait(timeout=120)
    if proc:
        report['launch_exit'] = proc.returncode
    for helper in helpers:
        if helper.poll() is None:
            helper.send_signal(signal.SIGINT)
            helper.wait(timeout=10)
    report['helper_exits'] = [h.returncode for h in helpers]
    log.close()
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    p.event_file.close()
    p.node.destroy_node()
    rclpy.shutdown()
sys.exit(0 if report['passed'] and report['launch_exit']==0 else 1)
