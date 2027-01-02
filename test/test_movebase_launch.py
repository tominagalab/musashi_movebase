import importlib.util
from pathlib import Path

from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def test_movebase_launch_starts_only_base_controller():
    path = Path(__file__).resolve().parents[1] / 'launch' / 'musashi_movebase.launch.py'
    spec = importlib.util.spec_from_file_location('movebase_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    entities = module.generate_launch_description().entities

    arguments = [entity.name for entity in entities if isinstance(entity, DeclareLaunchArgument)]
    nodes = [entity for entity in entities if isinstance(entity, Node)]
    assert arguments == ['config']
    assert len(nodes) == 1
    assert nodes[0].node_package == 'musashi_movebase'
    assert nodes[0].node_executable == 'movebase'
