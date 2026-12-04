"""
The goal checker ids reach both FollowPath nodes of run_tasks.xml.

The navigator seeds two blackboard keys at configure (task_navigator.cpp)
and the tree reads them as the FollowPath goal_checker_id. Both default to
"", the literal the tree passed before, so a broken chain is invisible on a
vessel with one goal checker and breaks only one that sets the ids. These
checks read the files; they need no ROS.
"""

from pathlib import Path
import re
import xml.etree.ElementTree as ET

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
TREE_XML = PACKAGE / 'behavior_trees' / 'run_tasks.xml'
NAVIGATOR_CPP = PACKAGE / 'src' / 'task_navigator.cpp'

# blackboard key -> the BehaviorTree that holds the FollowPath reading it
KEYS = {
    'transit_goal_checker_id': 'NavigateThroughWaypoints',
    'survey_line_goal_checker_id': 'SurveyLine',
}


@pytest.fixture(scope='module')
def root():
    return ET.parse(TREE_XML).getroot()


@pytest.fixture(scope='module')
def trees(root):
    """Map BehaviorTree ID to element; the TreeNodesModel is not a tree."""
    return {t.get('ID'): t for t in root.findall('BehaviorTree')}


def follow_paths(tree):
    return [e for e in tree.iter() if e.tag == 'FollowPath']


def contains_follow_path(tree_id, trees, seen=None):
    """Return True if the tree or a SubTree it instantiates has a FollowPath."""
    seen = set() if seen is None else seen
    if tree_id in seen:
        return False
    seen.add(tree_id)
    tree = trees[tree_id]
    if follow_paths(tree):
        return True
    return any(contains_follow_path(s.get('ID'), trees, seen)
               for s in tree.iter('SubTree'))


def test_exactly_two_follow_paths_each_reading_its_key(trees):
    found = {tid: follow_paths(t) for tid, t in trees.items()}
    found = {tid: fps for tid, fps in found.items() if fps}
    assert set(found) == set(KEYS.values())
    for key, tree_id in KEYS.items():
        assert len(found[tree_id]) == 1, tree_id
        assert found[tree_id][0].get('goal_checker_id') == '{%s}' % key


def test_both_trees_are_reachable_from_the_main_tree(root, trees):
    reached = set()
    stack = [root.get('main_tree_to_execute')]
    while stack:
        tid = stack.pop()
        if tid in reached:
            continue
        reached.add(tid)
        stack.extend(s.get('ID') for s in trees[tid].iter('SubTree'))
    for tree_id in KEYS.values():
        assert tree_id in reached, tree_id


def test_every_subtree_leading_to_a_follow_path_is_autoremapped(trees):
    leading = []
    for tid, tree in trees.items():
        for sub in tree.iter('SubTree'):
            if contains_follow_path(sub.get('ID'), trees):
                leading.append((tid, sub))
    assert leading, 'no SubTree leads to a FollowPath'
    for tid, sub in leading:
        where = '%s -> %s' % (tid, sub.get('ID'))
        assert sub.get('_autoremap') == 'true', where
        for key in KEYS:
            assert key not in sub.attrib, where


def test_no_node_writes_either_key(root, trees):
    assignment = re.compile(
        r'\b(%s)\s*(:=|\+=|-=|\*=|/=|=(?!=))' % '|'.join(KEYS))
    for tree in trees.values():
        for element in tree.iter():
            for name, value in element.attrib.items():
                if element.tag == 'FollowPath' and name == 'goal_checker_id':
                    continue
                for key in KEYS:
                    assert '{%s}' % key not in value, (element.tag, name)
                assert not assignment.search(value), (element.tag, name)


def test_navigator_seeds_the_keys_the_tree_reads():
    source = NAVIGATOR_CPP.read_text()
    seeded = re.findall(
        r'getBlackboard\(\)->set\(\s*"(\w+_goal_checker_id)"\s*,\s*(\w+)\s*\)',
        source)
    assert sorted(seeded) == sorted((key, key) for key in KEYS)
    for key in KEYS:
        assert 'getName() + ".%s"' % key in source, key
