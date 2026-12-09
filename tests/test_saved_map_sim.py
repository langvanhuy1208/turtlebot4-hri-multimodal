from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from lab_catalog import LabCatalog
from offline_places_core import add_place
from saved_map_sim_core import prepare, rectangles, spawn_pose, world_rectangles
from session_storage import write_grid


def test_rectangles_cover_occupied_cells_once():
    mask = np.array([[1, 1, 0, 1], [1, 1, 0, 1], [0, 1, 0, 0]], dtype=bool)
    result = np.zeros(mask.shape, dtype=int)
    for left, top, right, bottom in rectangles(mask):
        result[top:bottom, left:right] += 1
    assert np.array_equal(result, mask.astype(int))


def test_prepare_copies_map_and_places_without_changing_original(tmp_path):
    source = tmp_path / 'source'
    source.mkdir()
    cells = np.zeros((60, 60), dtype=np.int8)
    cells[:4, :] = 100
    cells[:, :4] = 100
    write_grid(source, cells, .05, (-1., -1., 0.))
    catalog_file = source / 'destinations.yaml'
    add_place(catalog_file, 'Điểm A', .5, .5, 0.)
    originals = {p.name: p.read_bytes() for p in source.iterdir() if p.is_file()}
    base_world = Path(__file__).resolve().parents[1] / 'worlds/lab_slam.sdf'
    output = tmp_path / 'copy'
    pose, count = prepare(catalog_file, output, base_world)
    assert pose == {'x': .5, 'y': .5, 'yaw': 0.}
    assert count > 0
    assert set(LabCatalog(output / 'destinations.yaml').regions) == {'diem_a'}
    assert LabCatalog(output / 'destinations.yaml').map.fingerprint() == LabCatalog(catalog_file).map.fingerprint()
    assert {p.name: p.read_bytes() for p in source.iterdir() if p.is_file()} == originals
    world = ET.parse(output / 'world.sdf').getroot().find('world')
    assert world.get('name') == 'saved_lab'
    assert len(world.findall("./model[@name='saved_map_walls']/link/collision")) == count
    assert list(world_rectangles(LabCatalog(output / 'destinations.yaml').map))


def test_spawn_moves_to_nearby_clear_space(tmp_path):
    cells = np.zeros((60, 60), dtype=np.int8)
    cells[:, :4] = 100
    write_grid(tmp_path, cells, .05, (-1., -1., 0.))
    occupancy = LabCatalog(tmp_path / 'destinations.yaml').map
    goal = {'x': -.4, 'y': .5, 'yaw': 0.}
    pose = spawn_pose(occupancy, goal)
    u, v = occupancy.world_to_pixel(pose['x'], pose['y'])
    assert occupancy.clearance[v, u] >= .65
    assert np.hypot(pose['x'] - goal['x'], pose['y'] - goal['y']) <= 1.
