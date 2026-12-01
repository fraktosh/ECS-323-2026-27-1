"""Make a per-robot copy of the TurtleBot3 model.sdf with namespaced gz topics."""
import os
import re


def make_namespaced_sdf(src, ns, out_path):
    """Prefix every <topic>, <odom_topic>, <tf_topic> with /<ns>/ so that each robot has its own
    gz topics (/<ns>/cmd_vel, /<ns>/odom, /<ns>/scan, /<ns>/tf, ...). Frame names are left unchanged:
    every robot keeps its own separate /<ns>/tf tree instead."""
    with open(src) as f:
        s = f.read()
    for tag in ('topic', 'odom_topic', 'tf_topic'):
        s = re.sub(rf'<{tag}>\s*([^<\s]+)\s*</{tag}>',
                   lambda m, t=tag: f'<{t}>/{ns}/{m.group(1).lstrip("/")}</{t}>', s)
    if '<tf_topic>' not in s:  # diff-drive had no explicit tf topic -> add one
        s = re.sub(r'(<child_frame_id>[^<]*</child_frame_id>)',
                   rf'\1\n      <tf_topic>/{ns}/tf</tf_topic>', s, count=1)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, 'w') as f:
        f.write(s)
    return out_path
