"""Build worlds/street.sdf from config/street.yaml. Run it after a change: python3 make_world.py"""
import math
from pathlib import Path

import yaml

HERE = Path(__file__).parent
S = yaml.safe_load((HERE / 'config/street.yaml').read_text())


def look(colour):
    return f'<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material>'


def box(name, x, y, z, sx, sy, sz, colour, solid=False, yaw=0.0):
    shape = f'<pose>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}</pose><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.4f}</size></box></geometry>'
    out = f'<visual name="{name}">{shape}{look(colour)}</visual>\n'
    return out + (f'<collision name="{name}_solid">{shape}</collision>\n' if solid else '')


def round_thing(name, x, y, z, r, h, colour, ball=False, solid=False):
    geo = (f'<sphere><radius>{r}</radius></sphere>' if ball
           else f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>')
    shape = f'<pose>{x} {y} {z} 0 0 0</pose><geometry>{geo}</geometry>'
    return (f'<visual name="{name}">{shape}{look(colour)}</visual>\n'
            + (f'<collision name="{name}_solid">{shape}</collision>\n' if solid else ''))


p = []
p.append(box('ground', 6, 2.15, -0.02, 15, 11, 0.02, '0.45 0.60 0.38'))
p.append(box('pavement', 6, 2.15, -0.0075, 14, 6.9, 0.005, '0.72 0.71 0.68'))
x0, y0, x1, y1 = S['road']
p.append(box('road', (x0 + x1) / 2, (y0 + y1) / 2, -0.004, x1 - x0, y1 - y0, 0.004, '0.25 0.26 0.28'))
for c, (cx0, cy0, cx1, cy1) in enumerate(S['crossings']):
    for i in range(5):
        w = (cx1 - cx0) / 10
        p.append(box(f'stripe{c}_{i}', cx0 + w * (2 * i + 1), (cy0 + cy1) / 2, -0.001,
                     w, cy1 - cy0, 0.002, '0.95 0.95 0.95'))
for i, (ax, ay, bx, by) in enumerate(S['walls']):
    long = math.hypot(bx - ax, by - ay) + 0.1
    p.append(box(f'wall{i}', (ax + bx) / 2, (ay + by) / 2, 0.225, long, 0.1, 0.45, '0.80 0.79 0.75',
                 True, math.atan2(by - ay, bx - ax)))
for i, (ax, ay, bx, by, colour) in enumerate(S['houses']):
    mx, my = (ax + bx) / 2, (ay + by) / 2
    p.append(box(f'house{i}', mx, my, 0.55, bx - ax, by - ay, 1.1, colour, True))
    p.append(box(f'roof{i}', mx, my, 1.13, bx - ax + 0.16, by - ay + 0.16, 0.06, '0.50 0.25 0.20'))
for number, d in S['doors'].items():
    x, y, yaw = d['door']
    c, s = math.cos(yaw), math.sin(yaw)
    out = 0.055 if number == '3' else 0.01
    p.append(box(f'door{number}', x + c * out, y + s * out, 0.36, 0.03, 0.46, 0.72, d['colour'], yaw=yaw))
    p.append(box(f'mat{number}', x + c * 0.25, y + s * 0.25, 0.0006, 0.28, 0.5, 0.001, d['colour'], yaw=yaw))
    p.append(round_thing(f'mark{number}', *d['mark'], 0.0006, 0.1, 0.001, d['colour']))
    for i in range(int(number)):        # one, two or three white dots on the door
        side = (i - (int(number) - 1) / 2) * 0.11
        p.append(round_thing(f'dot{number}_{i}', round(x + c * (out + 0.016) - s * side, 3),
                             round(y + s * (out + 0.016) + c * side, 3), 0.55, 0.035, 0, '1 1 1', ball=True))
p.append(box('shop', -0.93, 0, 0.35, 0.06, 1.9, 0.7, '0.95 0.60 0.10'))
p.append(box('shop_window', -0.89, 0, 0.38, 0.02, 1.4, 0.35, '0.75 0.90 0.95'))
p.append(box('shop_roof', -0.92, 0, 0.74, 0.16, 2.0, 0.04, '0.85 0.20 0.15'))
p.append(box('home_spot', 0.12, 0, 0.0006, 0.6, 0.45, 0.001, '0.95 0.60 0.10'))
for i, (x, y) in enumerate(S['trees']):
    p.append(round_thing(f'pot{i}', x, y, 0.15, 0.14, 0.30, '0.55 0.33 0.22', solid=True))
    p.append(round_thing(f'leaves{i}', x, y, 0.52, 0.26, 0, '0.22 0.48 0.22', ball=True))


def panel(plugin, title, w=5, h=5, anchors='', extra=''):
    return f'''<plugin filename="{plugin}" name="{title}"><gz-gui>
<property key="showTitleBar" type="bool">false</property><property key="resizable" type="bool">false</property>
<property key="width" type="double">{w}</property><property key="height" type="double">{h}</property>
<property key="state" type="string">floating</property>{anchors}</gz-gui>{extra}</plugin>'''


world = f'''<?xml version="1.0"?>
<!-- Made by make_world.py from config/street.yaml. Change those, not this file -->
<sdf version="1.9"><world name="street">
<physics name="step" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<gui fullscreen="true">
<plugin filename="MinimalScene" name="3D View"><gz-gui><title>3D View</title>
<property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
<engine>ogre2</engine><scene>scene</scene><ambient_light>0.6 0.6 0.6</ambient_light>
<background_color>0.78 0.88 0.96</background_color><camera_pose>6 -6.2 9.2 0 0.90 1.5708</camera_pose></plugin>
{panel('EntityContextMenuPlugin', 'Entity context menu')}
{panel('GzSceneManager', 'Scene Manager')}
{panel('InteractiveViewControl', 'Interactive view control')}
{panel('CameraTracking', 'Camera Tracking')}
{panel('WorldStats', 'World stats', 290, 110,
       '<anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors>',
       '<sim_time>true</sim_time><real_time_factor>true</real_time_factor>')}
</gui>
<scene><ambient>0.6 0.6 0.6 1</ambient><background>0.78 0.88 0.96 1</background><shadows>false</shadows></scene>
<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse><direction>-0.4 0.3 -1</direction></light>
<model name="street"><static>true</static><link name="link">
<collision name="floor"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
{''.join(p)}</link></model>
</world></sdf>
'''
(HERE / 'worlds/street.sdf').write_text(world)
print('worlds/street.sdf written')
