#!/usr/bin/env python3
"""Writes a Webots totem world (spec 19 §8.4) from the files of `mrs_totem all`.

Usage: make_totem_world.py <totems.json> <header.mrs> <timeline.mrsl> <robot_totems.csv> <out.wbt>
                           [--gps-bias E,N] [--gps-drift VE,VN] [--gps-outage T0,T1]
                           [--move ID:DE,DN ...] [--lookalike TYPE,X,Y ...] [--ids] [--rate HZ]
                           [--noise-dir RAD] [--range M]

Every totem of the overlay becomes a Solid at its ENU position (the base centre), its model
"<type>:<id>" for the camera's Recognition, its shape from the overlay's shape_model (a cylinder,
or a default per type). --move puts a totem off its map position (a map error), --lookalike adds
an unmapped object of a known type. The Mavic (mrs_uav, mavic_totem_webots.mrsd) gets an
Altimeter and a downward Camera "totem camera" with Recognition in its bodySlot, and the robot
overlay through --totems. The port map is written next to the world as <out>_ports.mrsp, with the
GNSS faults of the scenario on the gps port. The issuer flies the timeline and writes the results
and the track (<out>_results.csv, <out>_results_track.csv) next to the world.
"""
import argparse
import json
import os
import re

DEFAULT_SHAPE = {'power_pole': (10.0, 0.3), 'mast': (25.0, 0.8)}  # height, diameter (m)
CAMERA_FOV = 2.7  # rad: a square image looking down sees down to ~13° below the horizon


def pair(text, what):
    v = [float(x) for x in text.split(',')]
    if len(v) != 2:
        raise SystemExit(f'{what} takes two numbers, A,B')
    return v


def totem(tid, ttype, pos, shape, name):
    height, diameter = shape
    colour = '0.55 0.45 0.35' if ttype == 'power_pole' else '0.7 0.7 0.75'
    return f'''Solid {{
  translation {pos[0]:.3f} {pos[1]:.3f} {pos[2]:.3f}
  name "{name}"
  model "{ttype}:{tid}"
  recognitionColors [
    {colour}
  ]
  children [
    Pose {{
      translation 0 0 {height / 2:.3f}
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColor {colour}
            roughness 1
            metalness 0
          }}
          geometry Cylinder {{
            height {height:.3f}
            radius {diameter / 2:.3f}
          }}
        }}
      ]
    }}
  ]
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('totems')
    ap.add_argument('header')
    ap.add_argument('timeline')
    ap.add_argument('robot_totems')
    ap.add_argument('out')
    ap.add_argument('--gps-bias')
    ap.add_argument('--gps-drift')
    ap.add_argument('--gps-outage')
    ap.add_argument('--move', action='append', default=[])
    ap.add_argument('--lookalike', action='append', default=[])
    ap.add_argument('--ids', action='store_true')
    ap.add_argument('--rate', type=float, default=5)
    ap.add_argument('--noise-dir', type=float, default=0.005)
    ap.add_argument('--range', type=float, default=80)
    a = ap.parse_args()

    with open(a.totems) as f:
        overlay = json.load(f)
    with open(a.header) as f:
        header = f.read()
    h = re.search(r'H:\s*H_M\s+\S+\s+(.*)/', header)
    if not h:
        raise SystemExit('no H_M record in ' + a.header)
    n = [float(x) for x in h.group(1).split()]
    lat0, lon0, alt0 = n[0], n[1], n[2]
    count = int(n[11])
    homes = [(int(n[12 + 4 * k]), n[13 + 4 * k], n[14 + 4 * k], n[15 + 4 * k]) for k in range(count)]

    out_dir = os.path.dirname(os.path.abspath(a.out))
    base = os.path.splitext(a.out)[0]
    rel = lambda p: '../../worlds/' + os.path.relpath(os.path.abspath(p), out_dir).replace(os.sep, '/')

    moves = {}
    for m in a.move:
        tid, d = m.split(':')
        moves[tid] = pair(d, '--move')

    # The port map with the scenario's GNSS faults.
    gps = {'rate_hz': '31.25'}
    if a.gps_bias:
        gps['bias_e'], gps['bias_n'] = pair(a.gps_bias, '--gps-bias')
    if a.gps_drift:
        gps['drift_e'], gps['drift_n'] = pair(a.gps_drift, '--gps-drift')
    if a.gps_outage:
        gps['outage_start'], gps['outage_end'] = pair(a.gps_outage, '--gps-outage')
    gps_params = ' '.join(f'{k} {v:g}' if isinstance(v, float) else f'{k} {v}' for k, v in gps.items())
    totem_params = (f'mode totem rate_hz {a.rate:g} tilt 1.5708 range_m {a.range:g} report_id {1 if a.ids else 0} '
                    f'noise_dir {a.noise_dir:g}')
    ports = base + '_ports.mrsp'
    with open(ports, 'w') as f:
        f.write(f'''# Port map for mavic_totem_webots.mrsd, written by make_totem_world.py for {os.path.basename(a.out)}:
# the GNSS faults of the scenario are on the gps port (spec 19 §8.4).
@: MRS 0.1/

P: P_A m_fl motor SIM "front left propeller" 0/
P: P_A m_fr motor SIM "front right propeller" 0/
P: P_A m_rl motor SIM "rear left propeller" 0/
P: P_A m_rr motor SIM "rear right propeller" 0/
P: P_A imu inertial SIM "inertial unit" 1 rate_hz 125/
P: P_A imu gyro SIM "gyro" 1 rate_hz 125/
P: P_A gnss gnss SIM "gps" {len(gps)} {gps_params}/
P: P_A compass compass SIM "compass" 1 rate_hz 31.25/
P: P_A leds led0 SIM "front left led" 0/
P: P_A leds led1 SIM "front right led" 0/
P: P_A bat battery SIM "battery" 1 rate_hz 1/
P: P_A radio tx SIM "emitter" 0/
P: P_A radio rx SIM "receiver" 1 rate_hz 31.25/
P: P_A baro baro SIM "altimeter" 1 rate_hz 25/
P: P_A lmk totem SIM "totem camera" {len(totem_params.split()) // 2} {totem_params}/
''')

    xs, ys = [0.0], [0.0]
    parts = [f'''#VRML_SIM R2025a utf8
# A totem world (spec 19 §8.4), written by make_totem_world.py from {os.path.basename(a.totems)}.
# Mapped landmarks stand at their overlay positions (or moved, for a map error); a Mavic with a
# downward recognition camera flies the totem task of {os.path.basename(a.timeline)}. See README.md.

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/Floor.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/dji/mavic/protos/Mavic2Pro.proto"

WorldInfo {{
  info [
    "MRS totem mission: a Mavic flies a GNSS mission relative to mapped landmarks"
  ]
  title "{os.path.basename(base)}"
  basicTimeStep 8
  defaultDamping Damping {{
    linear 0.5
    angular 0.5
  }}
  gpsCoordinateSystem "WGS84"
  gpsReference {lat0:g} {lon0:g} {alt0:g}
}}
Viewpoint {{
  orientation -0.3 0.3 0.9 1.7
  position 0 -60 45
  follow "r{homes[0][0]}"
}}
TexturedBackground {{
}}
TexturedBackgroundLight {{
}}
''']
    for k, feat in enumerate(overlay['features']):
        p = feat['properties']
        tid = p.get('mrs_id', p['id'])
        e = list(p['enu'])
        if tid in moves:
            e[0] += moves[tid][0]
            e[1] += moves[tid][1]
        sm = p.get('shape_model') or {}
        d = DEFAULT_SHAPE.get(p['type'], (8.0, 0.4))
        shape = (float(sm.get('height_m', d[0])), float(sm.get('diameter_m', d[1])))
        xs.append(e[0])
        ys.append(e[1])
        parts.append(totem(tid, p['type'], e, shape, f'totem {tid}'))
    for k, l in enumerate(a.lookalike):
        ttype, x, y = l.split(',')
        d = DEFAULT_SHAPE.get(ttype, (8.0, 0.4))
        xs.append(float(x))
        ys.append(float(y))
        parts.append(totem(f'fake{k + 1}', ttype, (float(x), float(y), 0.0), d, f'lookalike {k + 1}'))
    size = 2 * max(max(abs(v) for v in xs), max(abs(v) for v in ys)) + 100
    parts.insert(1, f'''Floor {{
  translation {(max(xs) + min(xs)) / 2:.1f} {(max(ys) + min(ys)) / 2:.1f} 0
  size {size:.0f} {size:.0f}
  tileSize 4 4
}}
''')
    for rid, x, y, z in homes:
        args = [str(rid), 'rta', 'mavic_totem_webots.mrsd', rel(ports), 'uav_behaviours.mrsb', '--totems', rel(a.robot_totems)]
        arg_lines = '\n'.join(f'    "{v}"' for v in args)
        parts.append(f'''Mavic2Pro {{
  translation {x:g} {y:g} {z + 0.1:g}
  name "r{rid}"
  controller "mrs_uav"
  controllerArgs [
{arg_lines}
  ]
  battery [
    180000, 180000, 3000
  ]
  bodySlot [
    Emitter {{
      name "emitter"
      channel 1
    }}
    Receiver {{
      name "receiver"
      channel 1
    }}
    Altimeter {{
      name "altimeter"
    }}
    Camera {{
      rotation 0 1 0 1.5708
      name "totem camera"
      fieldOfView {CAMERA_FOV}
      width 64
      height 64
      recognition Recognition {{
        maxRange {a.range:g}
        occlusion 0
        frameThickness 0
      }}
    }}
  ]
}}
''')
    # The issuer stands beside the middle of the totems, within every robot's radio range.
    issuer = ((max(xs) + min(xs)) / 2, min(ys) - 14)
    parts.append(f'''Robot {{
  translation {issuer[0]:.1f} {issuer[1]:.1f} 0.5
  name "issuer"
  controller "mrs_issuer"
  controllerArgs [
    "{rel(a.header)}"
    "{rel(a.timeline)}"
    "{rel(base + '_results.csv')}"
  ]
  supervisor TRUE
  children [
    Emitter {{
      name "emitter"
      channel 1
    }}
    Receiver {{
      name "receiver"
      channel 1
    }}
  ]
}}
''')
    with open(a.out, 'w') as f:
        f.write('\n'.join(parts))


if __name__ == '__main__':
    main()
