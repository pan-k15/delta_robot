"""The committed world matches the cell and geometry files, and every target is reachable."""
import importlib.util
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

ROOT = Path(__file__).parents[1]
CELL = yaml.safe_load((ROOT / 'config' / 'cell.yaml').read_text())
GEOMETRY = yaml.safe_load((Path(get_package_share_directory('delta_description')) / 'config' /
                           'delta_geometry.yaml').read_text())


def test_world_is_up_to_date():
    spec = importlib.util.spec_from_file_location('gen', ROOT / 'scripts' / 'generate_world.py')
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    assert (ROOT / 'worlds' / 'delta_cell.sdf').read_text() == gen.generate(CELL, GEOMETRY), \
        'run scripts/generate_world.py'


def test_bins_and_tray_are_beside_the_belt_and_reachable():
    zone, bins, tray = GEOMETRY['work_zone'], CELL['bins'], CELL['tray']
    edge = GEOMETRY['conveyor']['belt_width'] / 2
    for x, y in bins['centers'].values():
        assert abs(y) - bins['size'][1] / 2 > edge
        assert math.hypot(x, y) < zone['radius']
    y = abs(bins['centers'][tray['bin']][1])
    assert y - tray['size'][1] / 2 > edge
    assert tray['floor'] > bins['rim']
