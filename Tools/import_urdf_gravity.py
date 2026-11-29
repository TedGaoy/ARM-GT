"""Strict offline importer for this six-joint chain; no third-party packages.

Generated fixtures use central differences of potential energy, independent of
the C backend's cross-product torque implementation. No hardware configuration.
"""
import argparse
import hashlib
import math
from pathlib import Path
import random
import struct
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def vec(text):
    result = [float(x) for x in text.split()]
    assert len(result) == 3 and all(math.isfinite(x) for x in result)
    return result


def mm(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(a, b):
    return [sum(a[i][k]*b[k] for k in range(3)) for i in range(3)]


def rpy(v):
    r, p, y = v
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]

def axis_rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1-c
    return [[t*x*x+c, t*x*y-s*z, t*x*z+s*y],
            [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
            [t*x*z-s*y, t*y*z+s*x, t*z*z+c]]


def det(a):
    return (a[0][0]*(a[1][1]*a[2][2]-a[1][2]*a[2][1])
            - a[0][1]*(a[1][0]*a[2][2]-a[1][2]*a[2][0])
            + a[0][2]*(a[1][0]*a[2][1]-a[1][1]*a[2][0]))


def positive(a):
    return a[0][0] > 0 and a[0][0]*a[1][1]-a[0][1]**2 > 0 and det(a) > 0


def load(path):
    robot = ET.parse(path).getroot()
    assert robot.tag == 'robot'
    links = robot.findall('link')
    joints = robot.findall('joint')
    assert len(links) == 7 and len(joints) == 6
    assert {x.get('name') for x in links} == {'base_link', *(f'link_{i}' for i in range(1, 7))}
    assert {x.get('name') for x in joints} == {f'joint_{i}' for i in range(1, 7)}
    inertials = {}
    for link in links:
        inertial = link.find('inertial')
        mass = float(inertial.find('mass').get('value'))
        com = vec(inertial.find('origin').get('xyz'))
        rotation = rpy(vec(inertial.find('origin').get('rpy')))
        values = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        assert all(math.isfinite(x) for x in values.values()) and math.isfinite(mass) and mass > 0
        a = [[values['ixx'], values['ixy'], values['ixz']],
             [values['ixy'], values['iyy'], values['iyz']],
             [values['ixz'], values['iyz'], values['izz']]]
        assert positive(a), f'{link.get("name")}: inertia not positive definite'
        half_trace = sum(a[i][i] for i in range(3))/2
        # Positive second-moment tensor implies principal-moment triangle inequalities.
        second = [[(half_trace if i == j else 0)-a[i][j] for j in range(3)] for i in range(3)]
        assert positive(second), f'{link.get("name")}: impossible principal moments'
        inertials[link.get('name')] = mass, com, rotation
    chain = []
    for i in range(1, 7):
        joint = next(j for j in joints if j.get('name') == f'joint_{i}')
        assert joint.get('type') == 'continuous' and joint.find('mimic') is None
        assert joint.find('parent').get('link') == ('base_link' if i == 1 else f'link_{i-1}')
        assert joint.find('child').get('link') == f'link_{i}'
        translation = vec(joint.find('origin').get('xyz'))
        rotation = rpy(vec(joint.find('origin').get('rpy')))
        axis = vec(joint.find('axis').get('xyz'))
        assert abs(sum(x*x for x in axis)-1) < 1e-12
        mass, com, _ = inertials[f'link_{i}']
        chain.append((translation, rotation, axis, mass, com))
    return chain, inertials


def potential(chain, q, gravity):
    rotation, position, energy = rpy([0, 0, 0]), [0, 0, 0], 0
    for (xyz, fixed, axis, mass, com), angle in zip(chain, q):
        delta = mv(rotation, xyz)
        position = [a+b for a, b in zip(position, delta)]
        rotation = mm(mm(rotation, fixed), axis_rotation(axis, angle))
        center = [a+b for a, b in zip(position, mv(rotation, com))]
        energy -= mass*sum(a*b for a, b in zip(gravity, center))
    return energy


def cf(x):
    value = format(x, '.10g')
    if '.' not in value and 'e' not in value:
        value += '.0'
    return value+'f'


def cv(v):
    return '{'+', '.join(cf(x) for x in v)+'}'


def output(path, content, check):
    if check:
        assert path.read_text(encoding='utf-8') == content, f'stale generated file: {path}'
    else:
        path.write_text(content, encoding='utf-8', newline='\n')


def audit_export(package, source):
    package = package.resolve()
    count = 0
    for line in (package/'checksums.sha256').read_text(encoding='utf-8-sig').splitlines():
        digest, name = line.split(None, 1)
        path = (package/name.strip()).resolve()
        assert path.is_relative_to(package)
        assert hashlib.sha256(path.read_bytes()).hexdigest() == digest.lower(), f'checksum mismatch: {name}'
        count += 1
    matches = [p for p in (package/'urdf').glob('*.urdf') if p.read_bytes() == source.read_bytes()]
    assert len(matches) == 1, 'export package must match the current URDF byte for byte'
    robot = ET.parse(source).getroot()
    refs = 0
    for link in robot.findall('link'):
        center = vec(link.find('inertial/origin').get('xyz'))
        for kind in ('visual', 'collision'):
            element = link.find(kind)
            assert vec(element.find('origin').get('xyz')) == [0, 0, 0]
            assert vec(element.find('origin').get('rpy')) == [0, 0, 0]
            mesh = element.find('geometry/mesh')
            assert vec(mesh.get('scale', '1 1 1')) == [1, 1, 1]
            uri = mesh.get('filename')
            assert uri.startswith('package://')
            path = (package/uri.removeprefix('package://').split('/', 1)[1]).resolve()
            assert path.is_relative_to(package)
            data = path.read_bytes()
            triangles = struct.unpack_from('<I', data, 80)[0]
            assert triangles > 0 and len(data) == 84+50*triangles
            low, high = [math.inf]*3, [-math.inf]*3
            for row in struct.iter_unpack('<12fH', data[84:]):
                assert all(math.isfinite(x) for x in row[:12])
                for j in range(3):
                    values = [row[3+j], row[6+j], row[9+j]]
                    low[j], high[j] = min(low[j], *values), max(high[j], *values)
            assert all(low[j]-1e-6 <= center[j] <= high[j]+1e-6 for j in range(3)), f'COM outside mesh: {uri}'
            refs += 1
    print(f'Export independent audit PASS: {count} SHA256 files; {refs} binary STL references, finite vertices, COM within bounds')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--export-package', type=Path)
    parser.add_argument('--urdf', type=Path, default=ROOT/'Docs/Models/zongzhuang_2.urdf')
    args = parser.parse_args()
    if args.export_package:
        audit_export(args.export_package, args.urdf)
    source = args.urdf
    chain, inertials = load(source)
    sha = hashlib.sha256(source.read_bytes()).hexdigest()
    lines = [f'/* Generated by Tools/import_urdf_gravity.py; URDF SHA256 {sha}. */',
             '/* URDF-local coordinates only; gravity/installation NOT configured. */',
             'static const dr_arm_model_parameters_t s_model = {',
             '    .configured = 0u,', '    .base_rotation = {{{1,0,0},{0,1,0},{0,0,1}}},', '    .link = {']
    for xyz, rotation, axis, mass, com in chain:
        lines += ['        {', f'            .parent_translation_m = {{{cv(xyz)}}},',
                  '            .parent_rotation = {{'+', '.join(cv(row) for row in rotation)+'}},',
                  f'            .axis_local = {{{cv(axis)}}},', f'            .mass_kg = {cf(mass)},',
                  f'            .com_local_m = {{{cv(com)}}},', '        },']
    lines += ['    }', '};', '']
    output(ROOT/'Config/Arm/DrEmpower/dr_model_urdf_data.inc', '\n'.join(lines), args.check)
    rng = random.Random(20261030)
    cases = [([0.0]*6, [0, 0, -9.80665])]
    for i in range(96):
        cases.append(([rng.uniform(-math.pi, math.pi) for _ in range(6)],
                      ([0, 0, -9.80665], [0, -9.80665, 0], [2.3, -4.5, 8.1])[i % 3]))
    fixtures = ['/* Generated potential-energy central difference reference, h=1e-5 rad. */',
                'static const struct { float q[6], g[3], expected[6]; } urdf_cases[] = {']
    for q, g in cases:
        expected = []
        for j in range(6):
            plus, minus = q.copy(), q.copy()
            plus[j] += 1e-5
            minus[j] -= 1e-5
            expected.append((potential(chain, plus, g)-potential(chain, minus, g))/2e-5)
        fixtures.append('    {'+cv(q)+', '+cv(g)+', '+cv(expected)+'},')
    fixtures += ['};', '']
    output(ROOT/'Tests/Host/dr_urdf_gravity_cases.inc', '\n'.join(fixtures), args.check)
    print('URDF independent validation PASS: 7 links / 6 joints, positive physical inertias')
    print(f'Moving mass={sum(v[0] for k,v in inertials.items() if k != "base_link"):.9f} kg; SHA256={sha}')
    print(f'{len(cases)} potential-energy reference poses; zero pose compensation={fixtures[2]}')


if __name__ == '__main__':
    main()
