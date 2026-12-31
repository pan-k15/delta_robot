"""The URDF, the SDF and the geometry file describe the same robot."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml

ROOT = Path(__file__).parents[1]
GEOMETRY = ROOT / 'config' / 'delta_geometry.yaml'
DATA = yaml.safe_load(GEOMETRY.read_text())
ACTUATED = DATA['joints']['arm_names'] + [DATA['joints']['tool_name']]


@pytest.fixture(scope='module')
def urdf():
    return ET.fromstring(xacro.process_file(
        str(ROOT / 'urdf' / 'delta.urdf.xacro'),
        mappings={'geometry_file': str(GEOMETRY)}).toxml())


@pytest.fixture(scope='module')
def sdf():
    return ET.parse(ROOT / 'sdf' / 'delta.sdf').getroot().find('model')


def test_sdf_is_up_to_date():
    spec = importlib.util.spec_from_file_location('gen', ROOT / 'scripts' / 'generate_sdf.py')
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    assert (ROOT / 'sdf' / 'delta.sdf').read_text() == gen.generate(DATA), \
        'run scripts/generate_sdf.py'


def test_actuated_joints_match(urdf, sdf):
    in_urdf = {j.get('name'): j for j in urdf.findall('joint') if j.get('type') == 'revolute'}
    in_sdf = {j.get('name'): j for j in sdf.findall('joint') if j.get('type') == 'revolute'}
    assert sorted(in_urdf) == sorted(in_sdf) == sorted(ACTUATED)
    for name in ACTUATED:
        a, b = in_urdf[name], in_sdf[name].find('axis')
        assert a.find('axis').get('xyz') == b.find('xyz').text
        for key in ('lower', 'upper', 'effort', 'velocity'):
            assert float(a.find('limit').get(key)) == pytest.approx(
                float(b.find('limit').find(key).text), abs=1e-6)


def test_arm_frames_match(urdf, sdf):
    links = {k.get('name'): k for k in sdf.findall('link')}
    for i, name in enumerate(DATA['joints']['arm_names']):
        origin = next(j for j in urdf.findall('joint') if j.get('name') == name).find('origin')
        a = [float(v) for v in (origin.get('xyz') + ' ' + origin.get('rpy')).split()]
        b = [float(v) for v in links[f'arm_{i + 1}'].find('pose').text.split()]
        assert a == pytest.approx(b, abs=1e-6)


def test_moving_mass_matches_cad(sdf):
    mass = {k.get('name'): float(k.find('inertial/mass').text) for k in sdf.findall('link')}
    m = DATA['masses']
    total = sum(v for k, v in mass.items() if k != 'base_link')
    assert total == pytest.approx(3 * m['upper_arm']['mass'] + 6 * m['forearm_rod']['mass'] +
                                  m['effector']['mass'] + m['tool']['mass'], abs=1e-6)
