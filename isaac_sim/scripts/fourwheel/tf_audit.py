"""Validate actual writer IDs; never infer edge ownership from topic count alone."""
import csv
import time
from pathlib import Path

EXPECTED = {
    ('map', 'odom'): 'amcl',
    ('odom', 'base_link'): 'v0603c_localization_probe',
    ('base_link', 'lidar_2d'): '_ROS2_transform_tree_odometry_ros2_publish_transform_tree',
}


def evaluate(rows, endpoints, map_writer="amcl"):
    """Validate required edges, writer identity, and conflicting parent/owner."""
    expected = {**EXPECTED, ("map", "odom"): map_writer}
    errors = []
    owners = {}
    children = {}
    for row in rows:
        edge = (row['parent'], row['child'])
        gid = row['gid']
        topic = row['topic']
        if int(row['count']) <= 0 or topic not in ('/tf', '/tf_static'):
            errors.append('invalid observation')
            continue
        if not gid or gid == 'unavailable' or not any(c != '0' for c in gid):
            errors.append('missing writer GID: ' + str(edge))
        owners.setdefault(edge, set()).add((topic, gid))
        children.setdefault(edge[1], set()).add(edge[0])
    for edge, sources in owners.items():
        if len(sources) != 1:
            errors.append('duplicate edge writers: ' + str(edge))
    for child, parents in children.items():
        if len(parents) != 1:
            errors.append('multiple parents: ' + child)
    for edge, name in expected.items():
        sources = owners.get(edge, set())
        if len(sources) != 1:
            errors.append('required edge not unique/observed: ' + str(edge))
            continue
        topic, gid = next(iter(sources))
        if topic != '/tf' or endpoints.get((topic, gid)) != ('/', name):
            errors.append('unexpected writer for ' + str(edge))
    actual_names = [v for (topic, _), v in endpoints.items() if topic == '/tf']
    if sorted(actual_names) != sorted(('/', n) for n in expected.values()):
        errors.append('unexpected /tf endpoint set')
    # Verify the observed endpoints even if they concern other edges.
    for edge, sources in owners.items():
        for source in sources:
            if source not in endpoints:
                errors.append('unresolved writer: ' + str(edge))
    return {'pass': not errors, 'errors': errors, 'rows': rows,
            'endpoints': [{'topic': k[0], 'gid': k[1], 'namespace': v[0], 'name': v[1]} for k,v in endpoints.items()]}


def inspect(path, node, map_writer="amcl"):
    """Read fresh atomic C++ evidence and match ROS graph GIDs."""
    try:
        path = Path(path)
        age = time.time() - path.stat().st_mtime
        if not -1 <= age <= 3:
            raise ValueError('TF auditor snapshot stale')
        with path.open(newline='') as f:
            rows = list(csv.DictReader(f, delimiter='\t'))
        endpoints = {}
        for topic in ('/tf', '/tf_static'):
            for ep in node.get_publishers_info_by_topic(topic):
                gid = bytes(ep.endpoint_gid).hex()
                if not gid or not any(c != '0' for c in gid):
                    raise ValueError('graph endpoint GID missing')
                key = (topic, gid)
                if key in endpoints:
                    raise ValueError('duplicate graph endpoint GID')
                endpoints[key] = (ep.node_namespace, ep.node_name)
        result = evaluate(rows, endpoints, map_writer)
        result['snapshot_age_sec'] = age
        return result
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        return {'pass': False, 'errors': [repr(exc)]}
