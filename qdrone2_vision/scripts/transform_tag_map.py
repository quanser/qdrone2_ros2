#!/usr/bin/env python3
"""Move an AprilTag map into the studio frame (RSF: x, y on the floor, z up).

qdrone2_tag_mapping expresses the map in the frame of its anchor tag. When the
anchor is a wall tag (for example tag 16 seen by the RealSense), the map's z axis
points out of that wall and the drone cannot fly on it. This tool applies one
rigid transform to every tag (positions and orientations; sizes and survey
statistics are kept) so that the map lines up with the studio frame the flight
stack and the mission server use.

Three ways to give the transform (combine with --level):

  1. Measure one tag in the studio (the usual choice):
       transform_tag_map.py tag_map_built.yaml --anchor 16 --position 0.0 -2.95 1.20 \
           --facing=+y --level --out tag_map_studio.yaml
     --position is the studio position of the tag centre (m); --facing is the
     direction the printed face looks into the room:
       up              floor tag; --yaw (deg) turns its top edge away from +y
       +x -x +y -y     wall tag mounted upright (top edge up); write --facing=-y
                       (with the =) or use the aliases px nx py ny
     or give the full orientation with --rpy R P Y (deg, same convention as rpy_deg).
     A tag on the wall at the -y end of the room faces +y.

  2. Use a known pose of the map frame in the studio frame (for example from
     comparing a localization on the map against mocap):
       transform_tag_map.py tag_map_built.yaml --transform X Y Z ROLL PITCH YAW --level
     with T_mocap_map position (m) and rpy_deg (deg). The map comes out in the
     mocap frame.

  3. --level alone: make z point up and keep everything else.

--level uses the tags themselves: floor tags (face within 45 deg of up) must face
straight up and upright wall tags must have their top edge straight up. It turns
the map by the smallest rotation that does this best (about the anchor, which stays
where you put it), so a slightly mis-measured anchor angle does not tilt the whole
map. Check the printed residual tilt of each tag: large values mean a tag that is
not flat on the floor or not upright on the wall.

--level on its own (no --anchor / --transform) takes the tags within 45 deg of
the current z as the floor, so it only works on a map that is already roughly
level. A map anchored on a wall tag needs --anchor ... --facing first.

--align-walls turns the map about the vertical so the wall tags face exactly
+x, -x, +y or -y. Use it when the walls are parallel to the studio axes: one
measured tag only fixes the heading to the accuracy it was mounted with (1 deg
is 50 mm at 3 m), all the wall tags together do much better.

--floor-z Z moves the map vertically so the floor tags sit at height Z (median).
Use it when no anchor position was measured, or to trust the floor more than the
anchor height.

The room box (useful for a localization plausibility check) is recomputed around
the tags unless --keep-room or --room is given. Surfaces are relabelled from the
tag orientation (floor, ceiling, wall_x-, wall_x+, wall_y-, wall_y+) unless
--keep-surfaces is given.

Requires python3-numpy and python3-yaml (Ubuntu 18.04 / Python 3.6 is fine).
"""
import argparse
import math
import sys

import numpy as np
import yaml


# --------------------------------------------------------------------- rotations
# Conventions used throughout: a tag pose is (p, R) with p the tag centre in the map / studio frame (m)
# and R the 3x3 rotation whose columns are the tag x (right), y (top edge) and z (out of the face) axes
# expressed in that frame. Applying a rigid transform (Ra, ta) gives p' = Ra p + ta, R' = Ra R.
def rpy_to_rot(r, p, y):
    """R = Rz(yaw) Ry(pitch) Rx(roll), angles in rad (as qd2_vision.hpp)."""
    # Z-Y-X (intrinsic) Euler angles: first yaw about z, then pitch about the new y, then roll about the
    # new x. Equivalently, a vector is rotated by Rx first, then Ry, then Rz (all about fixed axes).
    # The matrix below is the product written out.
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rot_to_rpy(R):
    """Inverse of rpy_to_rot: returns np.array([roll, pitch, yaw]) in rad (pitch in [-pi/2, pi/2])."""
    # Read off the entries of rpy_to_rot:
    #   R[1,0] / R[0,0] = (sy cp) / (cy cp) = tan(yaw)
    #   R[2,0] = -sp,  hypot(R[0,0], R[1,0]) = |cp| = cp  (cp >= 0 for pitch in [-pi/2, pi/2])
    #   R[2,1] / R[2,2] = (cp sr) / (cp cr) = tan(roll)
    # At pitch = +-90 deg (cp = 0, gimbal lock) roll and yaw are not separable and the result is arbitrary;
    # tag maps stay far from it: floor tags have roll = pitch = 0 and upright wall tags roll 90, pitch 0.
    yaw =math.atan2(R[1, 0], R[0, 0])
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    roll = math.atan2(R[2, 1], R[2, 2])
    return np.array([roll, pitch, yaw])


def rot_exp(v):
    """Rotation vector (axis * angle, rad) -> rotation matrix, by the Rodrigues formula.

    R = I + sin(th) K + (1 - cos(th)) K^2, with K the cross product matrix of the unit axis.
    """
    th = float(np.linalg.norm(v))
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K.dot(K)


def rot_between(a, b):
    """Smallest rotation taking unit vector a to unit vector b.

    The axis is a x b and the angle atan2(|a x b|, a . b) (robust for small and large angles). The inputs
    are normalised first. For opposite vectors any perpendicular axis works; one is picked from a x e_x
    (or a x e_y when a is close to x).
    """
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    c = np.cross(a, b)
    s = np.linalg.norm(c)
    d = float(np.dot(a, b))
    # Parallel (no rotation) or anti-parallel (half turn) vectors: the cross product gives no axis.
    if s < 1e-12:
        if d > 0:
            return np.eye(3)
        perp = np.cross(a, [1.0, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1.0, 0])
        return rot_exp(math.pi * perp / np.linalg.norm(perp))
    return rot_exp(c / s * math.atan2(s, d))


def facing_rot(facing, yaw_deg):
    """Studio orientation of a tag: z = direction the face looks, y = top edge.

    Args:
        facing: 'up' (floor tag) or '+x', '-x', '+y', '-y' (upright wall tag).
        yaw_deg: floor tags only, rotation about z (deg); 0 means the top edge points to +y, positive
            turns it towards -x.

    Returns:
        3x3 rotation matrix with columns x, y, z of the tag in the studio frame (x = y cross z).
    """
    if facing == 'up':
        return rpy_to_rot(0.0, 0.0, math.radians(yaw_deg))
    n = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+y': (0, 1, 0), '-y': (0, -1, 0)}[facing]
    z = np.array(n, dtype=float)
    y = np.array([0.0, 0.0, 1.0])
    # Right-handed frame: x = y cross z guarantees x cross y = z and det(R) = +1.
    # Example facing +y: z = (0,1,0), y = (0,0,1), x = (-1,0,0) (the tag's right points to -x, as seen
    # by someone standing in the room looking at the face).
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def facing_arg(s):
    """argparse type for --facing: normalise aliases (px, nx, py, ny, z, ...) to up / +x / -x / +y / -y.

    The aliases exist because argparse takes '-y' after a space for an option name.
    """
    s = s.strip().lower()
    alias = {'px': '+x', 'nx': '-x', 'py': '+y', 'ny': '-y', 'x': '+x', 'y': '+y', 'z': 'up', '+z': 'up', 'pz': 'up'}
    s = alias.get(s, s)
    if s not in ('up', '+x', '-x', '+y', '-y'):
        raise argparse.ArgumentTypeError('facing must be up, +x, -x, +y or -y (or px nx py ny)')
    return s


def deg3(v):
    """Format a 3-vector as '[a, b, c]' with 2 decimals (used for both metres and degrees)."""
    return '[%.2f, %.2f, %.2f]' % tuple(v)


# --------------------------------------------------------------------- map io
def load_map(path):
    """Read a tag map YAML.

    Returns:
        (m, tags, comments): m is the raw YAML dict; tags is a list of dicts, each a copy of the YAML
        entry plus 'p' (position, np.array, m) and 'R' (3x3 rotation from rpy_deg); comments are the
        full-line '#' comments of the file (without '#'), kept so they can be written back.
    Exits with a message when the map has no tags or a tag has no position.
    """
    with open(path) as f:
        text = f.read()
    comments = [l[1:].strip() for l in text.splitlines() if l.startswith('#')]
    m = yaml.safe_load(text) or {}
    if 'tags' not in m or not m['tags']:
        sys.exit('%s has no tags' % path)
    tags = []
    for t in m['tags']:
        if 'position' not in t:
            sys.exit('tag %s in %s has no position' % (t.get('id'), path))
        e = dict(t)
        e['p'] = np.array(t['position'], dtype=float)
        e['R'] = rpy_to_rot(*[math.radians(float(v)) for v in t.get('rpy_deg', [0, 0, 0])])
        tags.append(e)
    return m, tags, comments


def surface_of(R):
    """Surface label from the tag face normal (third column of R, studio frame).

    Normal more than about 45 deg up (z > 0.7) is floor, down is ceiling, otherwise the wall is chosen
    by the dominant horizontal component of the normal.
    """
    z = R[:, 2]
    if z[2] > 0.7:
        return 'floor'
    if z[2] < -0.7:
        return 'ceiling'
    # wall_x- is the wall at the -x end: its tags face +x
    if abs(z[0]) >= abs(z[1]):
        return 'wall_x-' if z[0] > 0 else 'wall_x+'
    return 'wall_y-' if z[1] > 0 else 'wall_y+'


def save_map(path, m, tags, comments, room):
    """Write the map in the same one-line-per-tag format as qdrone2_tag_mapping.

    Tags are sorted by id; position and rpy_deg are regenerated from 'p' and 'R', every other key of the
    tag (surface, survey statistics, ...) is written back unchanged. room is (size, origin).
    """
    with open(path, 'w') as f:
        for c in comments:
            f.write('# %s\n' % c)
        f.write('tag_family: %s\n' % m.get('tag_family', 'tag36h11'))
        if m.get('default_tag_size'):
            f.write('default_tag_size: %.4f\n' % float(m['default_tag_size']))
        f.write('room:\n  size: [%.3f, %.3f, %.3f]\n  origin: [%.3f, %.3f, %.3f]\n' % (tuple(room[0]) + tuple(room[1])))
        f.write('tags:\n')
        for t in sorted(tags, key=lambda e: int(e['id'])):
            r = np.degrees(rot_to_rpy(t['R']))
            # Snap round-off to exactly 0 (avoids "-0.000" and 1e-15 noise in the file).
            r[np.abs(r) < 5e-4] = 0.0
            line = '  - {id: %d' % int(t['id'])
            if 'size' in t:
                line += ', size: %.4f' % float(t['size'])
            line += ', position: [%.4f, %.4f, %.4f], rpy_deg: [%.3f, %.3f, %.3f]' % (tuple(t['p']) + tuple(r))
            for k, v in t.items():
                if k in ('id', 'size', 'position', 'rpy_deg', 'p', 'R'):
                    continue
                if isinstance(v, bool):
                    v = 'true' if v else 'false'
                elif isinstance(v, float):
                    v = '%.4f' % v
                line += ', %s: %s' % (k, v)
            f.write(line + '}\n')


# --------------------------------------------------------------------- levelling
def up_estimates(tags):
    """For each tag, its estimate of the world up direction (floor: face normal,
    upright wall tag: top edge) and the weight it gets.

    Returns a list of (tag, up_vector, kind) with kind 'floor' or 'wall'. Floor tags are those whose
    normal is within 45 deg of the current z; wall tags have a normal within 45 deg of horizontal and
    their top edge pointing upward (y[2] > 0.5). Other tags (ceiling, upside down) are ignored.
    (The weight is computed by level_rotation, not here.)
    """
    out = []
    for t in tags:
        z, y = t['R'][:, 2], t['R'][:, 1]
        if z[2] > math.cos(math.radians(45)):
            out.append((t, z, 'floor'))
        elif abs(z[2]) < math.sin(math.radians(45)) and y[2] > 0.5:
            out.append((t, y, 'wall'))
    return out


def level_rotation(tags):
    """Rotation that turns the weighted mean "up" estimate of the tags onto +z.

    Each tag votes with a unit up vector (see up_estimates). Tags with a 'position_std' (m) are
    weighted by 1 / (0.002 + std)^2 (inverse variance with a 2 mm floor); an anchor (position_std 0)
    therefore gets the largest weight. Tags without position_std get the median weight of the tags
    that have one (1 when none has). The
    normalised weighted sum is the best fit up direction, and the smallest rotation taking it to +z
    is returned, so no yaw is introduced.

    Why the normalised weighted sum: for unit vectors v_i the direction u (|u| = 1) that maximises
    sum_i w_i (u . v_i), i.e. minimises sum_i w_i |u - v_i|^2 = sum_i w_i * 2 (1 - cos(angle_i)), is
    u = sum_i w_i v_i / |sum_i w_i v_i| (Lagrange multiplier on |u| = 1). For small tilts
    2 (1 - cos a) ~ a^2, so this is the weighted least-squares fit of the up direction. It is also the
    maximum-likelihood mean direction of a von Mises-Fisher distribution.

    Why the smallest rotation: rot_between(u, +z) turns about the axis u x z, which is horizontal, so the
    correction has no component about the vertical and the heading of the map is left unchanged (to
    first order). The weight uses position_std only as a proxy for how well a tag was mapped; the map
    file has no orientation uncertainty.

    Returns:
        (Rl, est): Rl is the 3x3 levelling rotation (None when no tag can vote), est the up_estimates list.
    """
    est = up_estimates(tags)
    if not est:
        return None, est
    # Scale: s = 3 mm gives w = 1 / 0.005^2 = 40000; s = 0 (an anchor) gives 1 / 0.002^2 = 250000.
    # A tag without position_std is of unknown quality: it gets a typical (median) weight so that it
    # neither dominates nor vanishes next to the mapped tags.
    known = [1.0 / (0.002 + float(t['position_std'])) ** 2
             for t, _, _ in est if t.get('position_std') is not None]
    typical = float(np.median(known)) if known else 1.0
    w = []
    for t, _, _ in est:
        if t.get('position_std') is None:
            w.append(typical)
        else:
            w.append(1.0 / (0.002 + float(t['position_std'])) ** 2)
    u = sum(wi * v for wi, (_, v, _) in zip(w, est))
    u = u / np.linalg.norm(u)
    return rot_between(u, np.array([0.0, 0.0, 1.0])), est


def rotate_about_z(tags, yaw, pivot):
    """Rotate all tags (in place) by yaw (rad) about the vertical axis through pivot; return Rz.

    Positions: p' = Rz (p - pivot) + pivot; orientations: R' = Rz R.
    """
    Rz = rpy_to_rot(0.0, 0.0, yaw)
    for e in tags:
        e['p'] = Rz.dot(e['p'] - pivot) + pivot
        e['R'] = Rz.dot(e['R'])
    return Rz


def tilt_deg(t, kind):
    """Angle (deg) between vertical and the tag's up vector (face normal for floor, top edge for wall)."""
    v = t['R'][:, 2] if kind == 'floor' else t['R'][:, 1]
    return math.degrees(math.acos(max(-1.0, min(1.0, v[2]))))


# --------------------------------------------------------------------- main
def main():
    """Parse the options, apply transform / levelling / wall squaring / floor height, write and report.

    The steps are applied in this fixed order, each to the output of the previous one:
      1. main rigid transform (from --transform or from the --anchor measurement),
      2. --level (and, for a wall anchor, re-turning about z so its face direction stays exact),
      2b. --align-walls,
      3. --floor-z,
    then surfaces and the room box are recomputed and the composed transform is recorded in the file.
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map', help='input tag map (from qdrone2_tag_mapping)')
    ap.add_argument('--out', help='output map (default: <map>_studio.yaml)')
    ap.add_argument('--anchor', type=int, help='tag id whose studio pose you measured')
    ap.add_argument('--position', type=float, nargs=3, metavar=('X', 'Y', 'Z'), help='studio position of the anchor centre (m)')
    ap.add_argument('--facing', type=facing_arg, metavar='{up,+x,-x,+y,-y}',
                    help='direction the anchor face looks (write --facing=-y, or use px nx py ny)')
    ap.add_argument('--yaw', type=float, default=0.0, help='floor anchor (--facing up): direction of its top edge, deg from +y towards -x')
    ap.add_argument('--rpy', type=float, nargs=3, metavar=('R', 'P', 'Y'), help='full studio orientation of the anchor (deg)')
    ap.add_argument('--transform', type=float, nargs=6, metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'),
                    help='apply this pose of the map frame in the studio frame (m, deg), e.g. T_mocap_map')
    ap.add_argument('--level', action='store_true', help='turn the map so floor tags face up and wall tags are upright')
    ap.add_argument('--align-walls', action='store_true',
                    help='turn about z so the wall tags face exactly +-x / +-y (walls parallel to the studio axes)')
    ap.add_argument('--floor-z', type=float, help='shift vertically so the floor tags are at this height')
    ap.add_argument('--room', type=float, nargs=6, metavar=('SX', 'SY', 'SZ', 'OX', 'OY', 'OZ'), help='room size and origin (min corner)')
    ap.add_argument('--keep-room', action='store_true',
                    help='keep the input room box (ignored with a warning when the transform moves the map)')
    ap.add_argument('--margin', type=float, default=0.3, help='margin around the tags for the recomputed room box (m)')
    ap.add_argument('--keep-surfaces', action='store_true', help='do not relabel surfaces')
    a = ap.parse_args()

    if a.transform and a.anchor is not None:
        sys.exit('give either --anchor or --transform, not both')
    if a.anchor is not None and a.position is None:
        sys.exit('--anchor needs --position (the measured studio position of the tag centre)')
    if a.anchor is not None and not (a.facing or a.rpy):
        sys.exit('--anchor needs --facing or --rpy')
    if not (a.transform or a.anchor is not None or a.level or a.align_walls or a.floor_z is not None):
        sys.exit('nothing to do: give --anchor, --transform, --level, --align-walls and/or --floor-z')

    m, tags, comments = load_map(a.map)
    by_id = {int(t['id']): t for t in tags}

    # 1. the main transform T_studio_map (R, t): x_studio = R x_map + t
    R = np.eye(3)
    t = np.zeros(3)
    pivot = None    # point kept fixed by the later rotations (anchor position, or the tag centroid)
    how = []        # human readable list of what was applied, for the report and the file comment
    if a.transform:
        R = rpy_to_rot(*[math.radians(v) for v in a.transform[3:]])
        t = np.array(a.transform[:3])
        how.append('transform %s m, %s deg' % (deg3(a.transform[:3]), deg3(a.transform[3:])))
    elif a.anchor is not None:
        if a.anchor not in by_id:
            sys.exit('anchor tag %d is not in %s (tags: %s)' % (a.anchor, a.map, sorted(by_id)))
        an = by_id[a.anchor]
        Rd = rpy_to_rot(*[math.radians(v) for v in a.rpy]) if a.rpy else facing_rot(a.facing, a.yaw)
        # Solve for (R, t) so the anchor lands exactly on its measured studio pose (Rd, position):
        #   R an_R = Rd  =>  R = Rd an_R^T,   R an_p + t = position  =>  t = position - R an_p.
        R = Rd.dot(an['R'].T)
        t = np.array(a.position) - R.dot(an['p'])
        pivot = np.array(a.position)
        how.append('anchor %d at %s facing %s' % (a.anchor, deg3(a.position), a.facing or ('rpy %s' % deg3(a.rpy))))
    # Positions transform as points (rotate and translate); orientations as frames (rotate only).
    for e in tags:
        e['p'] = R.dot(e['p']) + t
        e['R'] = R.dot(e['R'])

    # 2. levelling
    level_R = np.eye(3)
    if a.level:
        Rl, est = level_rotation(tags)
        if Rl is None:
            sys.exit('--level: no floor tags and no upright wall tags to level on')
        if pivot is None:
            pivot = np.mean([e['p'] for e in tags], axis=0)
        # Rotation angle of Rl from its trace: trace(R) = 1 + 2 cos(angle) (clamped for acos).
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Rl) - 1) / 2))))
        # Rotate about the pivot, not the origin: p' = Rl (p - pivot) + pivot keeps the pivot (the measured
        # anchor position) fixed, so levelling does not undo the anchor measurement.
        for e in tags:
            e['p'] = Rl.dot(e['p'] - pivot) + pivot
            e['R'] = Rl.dot(e['R'])
        level_R = Rl
        nf = sum(1 for _, _, k in est if k == 'floor')
        how.append('levelled by %.2f deg on %d floor + %d wall tags' % (ang, nf, len(est) - nf))
        print('levelling: floor tags %s' % sorted(int(e['id']) for e, _, k in est if k == 'floor'))
        if a.anchor is None and not a.transform:
            print('  (--level alone trusts the current z to within 45 deg: check that these really are the floor tags.\n'
                  '   A map anchored on a wall tag needs --anchor ... --facing first.)')
        # remove the remaining yaw-free twist of a wall anchor: keep its face direction exact
        # (levelling tilts the map slightly, which can also turn the anchor normal in yaw; the signed
        # angle between its horizontal normal and the wanted facing is atan2(cross_z, dot))
        if a.anchor is not None and a.facing and a.facing != 'up' and not a.align_walls:
            an = by_id[a.anchor]
            z = an['R'][:, 2].copy()
            z[2] = 0.0
            want = facing_rot(a.facing, 0.0)[:, 2]
            dyaw = math.atan2(np.cross(z, want)[2], float(np.dot(z, want)))
            level_R = rotate_about_z(tags, dyaw, pivot).dot(level_R)
            if abs(dyaw) > 1e-6:
                how.append('anchor face kept at %s (yaw %.2f deg)' % (a.facing, math.degrees(dyaw)))

    # 2b. square the map to the walls
    if a.align_walls:
        # wall tags: face normal within about 17 deg of horizontal
        walls = [e for e in tags if abs(e['R'][2, 2]) < 0.3]
        if len(walls) < 2:
            sys.exit('--align-walls: needs at least two wall tags')
        if pivot is None:
            pivot = np.mean([e['p'] for e in tags], axis=0)
        # circular mean of 4 x (normal heading) gives the heading modulo 90 deg
        # Multiplying the headings by 4 maps the four wall directions (0, 90, 180, 270 deg) onto the same
        # angle, so all walls vote together; the mean angle / 4 is the common offset from the axes, and
        # turning by minus that offset squares the map. res is each wall's remaining offset in
        # [-45, 45] deg (math.remainder is Python 3.7+, hence the modulo fallback for 3.6).
        # Heading of a wall normal n: h = atan2(n_y, n_x). With theta = 4 h the walls facing +x, +y, -x, -y
        # (h = 0, 90, 180, 270 deg) all map to theta = 0, and a common offset d maps to 4 d. The circular
        # mean atan2(sum sin, sum cos) of theta is used instead of an arithmetic mean so that headings near
        # the +-45 deg wrap do not average wrongly. It is the least-squares fit in the same sense as
        # level_rotation (maximises sum cos(4 (h_i - d))). All walls get equal weight here.
        s4 = sum(math.sin(4 * math.atan2(e['R'][1, 2], e['R'][0, 2])) for e in walls)
        c4 = sum(math.cos(4 * math.atan2(e['R'][1, 2], e['R'][0, 2])) for e in walls)
        dyaw = -math.atan2(s4, c4) / 4
        level_R = rotate_about_z(tags, dyaw, pivot).dot(level_R)
        res = [math.degrees(math.remainder(math.atan2(e['R'][1, 2], e['R'][0, 2]), math.pi / 2)) if hasattr(math, 'remainder')
               else math.degrees((math.atan2(e['R'][1, 2], e['R'][0, 2]) + math.pi / 4) % (math.pi / 2) - math.pi / 4)
               for e in walls]
        how.append('squared to %d wall tags (yaw %.2f deg, residual rms %.2f deg)'
                   % (len(walls), math.degrees(dyaw), math.sqrt(sum(r * r for r in res) / len(res))))

    # 3. floor height
    # floor tags: face normal within 30 deg of up; the median height is robust to a mis-mapped tag
    floor = [e for e in tags if e['R'][2, 2] > math.cos(math.radians(30))]
    dz = 0.0
    if a.floor_z is not None:
        if not floor:
            sys.exit('--floor-z: there are no floor tags')
        dz = a.floor_z - float(np.median([e['p'][2] for e in floor]))
        for e in tags:
            e['p'][2] += dz
        how.append('floor tags moved to z = %.3f (%+.3f m)' % (a.floor_z, dz))

    # total transform for the record: x_new = Rt x_old + tt
    # Composition: x1 = R x_old + t, then x2 = level_R (x1 - pivot) + pivot (level_R already includes
    # the yaw corrections about the same pivot), then z += dz.
    if pivot is None:
        pivot = np.zeros(3)
    Rt = level_R.dot(R)
    tt = level_R.dot(t - pivot) + pivot + np.array([0, 0, dz])

    # 4. surfaces and room
    if not a.keep_surfaces:
        for e in tags:
            e['surface'] = surface_of(e['R'])
    P = np.array([e['p'] for e in tags])
    if a.room:
        room = (a.room[:3], a.room[3:])
    elif a.keep_room and 'room' in m and (np.abs(Rt - np.eye(3)).max() > 1e-9 or np.abs(tt).max() > 1e-6):
        # The input box is axis-aligned in the old frame; after a rotation or shift it no longer
        # describes the room, so fall back to the box around the tags.
        print('warning: --keep-room ignored: the transform moves the map, the room is recomputed around the tags')
        room = None
    elif a.keep_room and 'room' in m:
        room = (m['room']['size'], m['room'].get('origin', [-m['room']['size'][0] / 2, -m['room']['size'][1] / 2, 0]))
    else:
        room = None
    if room is None:
        # Bounding box of the tags plus a margin; the floor is put at z = 0 or below and the box is at
        # least 2.5 m high, so the localization plausibility check accepts normal flight heights.
        lo = P.min(axis=0) - a.margin
        hi = P.max(axis=0) + a.margin
        lo[2] = min(lo[2] + a.margin, 0.0)  # floor at or below 0
        hi[2] = max(hi[2], lo[2] + 2.5)
        room = (list(hi - lo), list(lo))

    rpy = np.degrees(rot_to_rpy(Rt))
    # Replace the record of any earlier run of this tool so the comments do not pile up.
    comments = [c for c in comments if not c.startswith('transform_tag_map')]
    comments.append('transform_tag_map.py %s: %s' % (a.map, '; '.join(how)))
    comments.append('transform_tag_map.py T_new_old position %s, rpy_deg %s' % (deg3(tt), deg3(rpy)))
    out = a.out or (a.map[:-5] if a.map.endswith('.yaml') else a.map) + '_studio.yaml'
    save_map(out, m, tags, comments, room)

    # 5. report
    print('applied: ' + '; '.join(how))
    print('T_new_old: position %s m, rpy_deg %s' % (deg3(tt), deg3(rpy)))
    est = up_estimates(tags)
    if est:
        print('\nresidual tilt from vertical (floor: face normal, wall: top edge), deg:')
        bad = []
        for e, _, k in sorted(est, key=lambda x: int(x[0]['id'])):
            d = tilt_deg(e, k)
            if d > 3.0:
                bad.append(int(e['id']))
            print('  tag %3d %-5s %5.2f   at %s' % (int(e['id']), k, d, deg3(e['p'])))
        if bad:
            print('  tags %s are more than 3 deg off: not flat / not upright, or poorly mapped' % bad)
    if floor:
        fz = np.array([e['p'][2] for e in tags if e['R'][2, 2] > math.cos(math.radians(30))])
        print('\nfloor tags: %d, z median %.3f m, spread %.3f m (max - min)' % (len(fz), np.median(fz), fz.max() - fz.min()))
    print('room: size %s origin %s' % (deg3(room[0]), deg3(room[1])))
    print('wrote %s (%d tags)' % (out, len(tags)))
    print('use it: tag_map_file:=%s for your localization, then check the drone pose against the studio' % out)


if __name__ == '__main__':
    main()
