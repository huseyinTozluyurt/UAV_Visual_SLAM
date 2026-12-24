"""Check that the rooms in config/lab_rooms.yaml fit together as placed in the world."""
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

PACKAGE = Path(__file__).resolve().parent.parent
WORLD = ET.parse(PACKAGE / 'worlds' / 'indoor_lab.sdf').getroot().find('world')
ROOMS = yaml.safe_load((PACKAGE / 'config' / 'lab_rooms.yaml').read_text())['rooms']
OPPOSITE = {'north': 'south', 'south': 'north', 'east': 'west', 'west': 'east'}


def includes():
    for item in WORLD.findall('include'):
        pose = [float(v) for v in item.findtext('pose').split()]
        yield item.findtext('name'), item.findtext('uri').removeprefix('model://'), pose


def placed_openings():
    """Yield (room, side, opening, (x, y) in the world)."""
    poses = {model: pose for _, model, pose in includes()}
    for name, room in ROOMS.items():
        x, y = poses[name][:2]
        half_x, half_y = room['size'][0] / 2, room['size'][1] / 2
        for side, wall in room['walls'].items():
            for opening in wall.get('openings', []):
                along = opening['center']
                yield name, side, opening, {
                    'north': (x + along, y + half_y), 'south': (x + along, y - half_y),
                    'east': (x + half_x, y + along), 'west': (x - half_x, y + along)}[side]


def test_every_model_exists():
    names = [name for name, _, _ in includes()]
    assert len(names) == len(set(names)), 'two includes have the same name'
    for _, model, _ in includes():
        assert (PACKAGE / 'models' / model / 'model.sdf').is_file(), model


def test_openings_line_up():
    openings = list(placed_openings())
    for room, side, opening, (x, y) in openings:
        if opening.get('closed'):
            continue
        partners = [
            o for r, s, o, (ox, oy) in openings
            if r != room and s == OPPOSITE[side] and abs(ox - x) < 0.01 and abs(oy - y) < 0.01
            and (o['width'], o['height']) == (opening['width'], opening['height'])]
        assert partners, f"{room}: opening {opening['name']} has no matching opening next door"


def test_closed_openings_have_a_door():
    doors = [pose for _, model, pose in includes() if model == 'door_double_closed']
    for room, _, opening, (x, y) in placed_openings():
        if opening.get('closed'):
            assert any(abs(p[0] - x) < 0.1 and abs(p[1] - y) < 0.1 for p in doors), \
                f"{room}: opening {opening['name']} has no door"
