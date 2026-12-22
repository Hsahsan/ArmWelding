"""Read the original Fusion URDF and visual meshes without a ROS runtime."""
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

MODEL_DIR = Path(__file__).resolve().parent.parent / 'URDF SIMPLIFIED COLLISION' / 'ASSEMBLY_URDF_description'
URDF_PATH = MODEL_DIR / 'urdf' / 'ASSEMBLY_URDF.urdf'


def numbers(text, default='0 0 0'):
    return np.fromstring(text or default, sep=' ', dtype=float)


def origin_matrix(origin):
    """URDF RPY = Rz(yaw) Ry(pitch) Rx(roll); translation in metres."""
    transform = np.eye(4)
    if origin is not None:
        transform[:3, :3] = Rotation.from_euler('xyz', numbers(origin.get('rpy'))).as_matrix()
        transform[:3, 3] = numbers(origin.get('xyz'))
    return transform


@dataclass(frozen=True)
class JointSpec:
    name: str
    parent: str
    child: str
    continuous: bool
    origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


@dataclass(frozen=True)
class VisualSpec:
    link: str
    path: Path
    origin: np.ndarray
    scale: np.ndarray


@lru_cache(maxsize=1)
def load_model():
    root = ET.parse(URDF_PATH).getroot()
    by_parent = {j.find('parent').get('link'): j for j in root.findall('joint')}
    joints, links = [], ['base_link']
    link = links[0]
    while link in by_parent:
        node = by_parent[link]
        continuous = node.get('type') == 'continuous'
        limit = node.find('limit')
        child = node.find('child').get('link')
        axis = numbers(node.find('axis').get('xyz'))
        axis /= np.linalg.norm(axis)
        joints.append(JointSpec(node.get('name'), link, child, continuous,
                                origin_matrix(node.find('origin')), axis,
                                -np.pi if continuous else float(limit.get('lower')),
                                np.pi if continuous else float(limit.get('upper'))))
        links.append(child)
        link = child
    if len(joints) != 6:
        raise ValueError('ASSEMBLY_URDF must contain a six-joint serial chain')
    visuals = []
    for link in links:
        node = root.find(f"link[@name='{link}']/visual")
        mesh = node.find('geometry/mesh')
        filename = mesh.get('filename')
        prefix = 'package://ASSEMBLY_URDF_description/'
        if not filename.startswith(prefix):
            raise ValueError(f'Unsupported URDF mesh URI: {filename}')
        visuals.append(VisualSpec(link, MODEL_DIR / filename[len(prefix):],
                                  origin_matrix(node.find('origin')),
                                  numbers(mesh.get('scale'), '1 1 1')))
    return tuple(joints), tuple(visuals)


@lru_cache(maxsize=7)
def load_visual_mesh(path):
    """Load the export's triangles and original per-corner normals.

    This export has baked node transforms, metre units and Z_UP. Unsupported
    structures fail visibly instead of silently substituting collision proxies.
    """
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    root = ET.parse(path).getroot()
    if root.findtext('c:asset/c:up_axis', namespaces=ns) != 'Z_UP':
        raise ValueError(f'Expected Z_UP COLLADA export: {path}')
    unit = float(root.find('c:asset/c:unit', ns).get('meter', '1'))
    scene_nodes = root.findall('c:library_visual_scenes/c:visual_scene//c:node', ns)
    if any(any(n.find('c:' + tag, ns) is not None for tag in ('matrix', 'translate', 'rotate', 'scale'))
           for n in scene_nodes):
        raise ValueError('This COLLADA loader expects baked scene transforms')
    vertex_batches, normal_batches = [], []
    for mesh in root.findall('c:library_geometries/c:geometry/c:mesh', ns):
        sources = {}
        for source in mesh.findall('c:source', ns):
            accessor = source.find('c:technique_common/c:accessor', ns)
            values = numbers(source.findtext('c:float_array', namespaces=ns))
            sources[source.get('id')] = values.reshape(-1, int(accessor.get('stride', '3')))[:, :3]
        vertices = {v.get('id'): v.find("c:input[@semantic='POSITION']", ns).get('source')[1:]
                    for v in mesh.findall('c:vertices', ns)}
        if mesh.find('c:polylist', ns) is not None:
            raise ValueError('Expected triangulated COLLADA mesh')
        for triangles in mesh.findall('c:triangles', ns):
            inputs = {n.get('semantic'): (n.get('source')[1:], int(n.get('offset', '0')))
                      for n in triangles.findall('c:input', ns)}
            width = 1 + max(offset for _, offset in inputs.values())
            indices = np.fromstring(triangles.findtext('c:p', namespaces=ns), sep=' ', dtype=np.int64).reshape(-1, width)
            source, offset = inputs['VERTEX']
            vertex_batches.append((sources[vertices[source]][indices[:, offset]] * unit).reshape(-1, 3, 3))
            source, offset = inputs['NORMAL']
            normal_batches.append(sources[source][indices[:, offset]].reshape(-1, 3, 3))
    if not vertex_batches:
        raise ValueError(f'No visual triangles in {path}')
    return np.concatenate(vertex_batches).astype(np.float32), np.concatenate(normal_batches).astype(np.float32)
