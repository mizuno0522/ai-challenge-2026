from typing import Callable, Dict, List, NamedTuple, Tuple, Union

import os
import argparse
from collections import namedtuple

import rclpy

from multi_purpose_mpc_ros.core.map import Map
from multi_purpose_mpc_ros.core.reference_path import ReferencePath
from multi_purpose_mpc_ros.core.utils import load_ref_path, load_waypoints

def parse_args_without_ros(argv):
    args_without_ros = rclpy.utilities.remove_ros_args(argv) # type: ignore
    parser = argparse.ArgumentParser()
    parser.add_argument("-c", "--config_path", type=str, required=True,
                        help="Path to the config.yaml file")
    parser.add_argument("-r", "--ref_vel_path", type=str, required=False,
                        help="Path to the ref_vel.yaml file")
    return parser.parse_args(args_without_ros[1:])

# 再帰的に dict を namedtuple に変換する関数
def convert_to_namedtuple(
        data: Union[Dict, List, NamedTuple, float, str, bool],
        tuple_name="Config"
        ) -> Union[Dict, List, NamedTuple, float, str, bool]:
    if isinstance(data, dict):
        fields = {key: convert_to_namedtuple(value, key) for key, value in data.items()}
        return namedtuple(tuple_name, fields.keys())(**fields)
    elif isinstance(data, list):
        return [convert_to_namedtuple(item, tuple_name) for item in data]
    else:
        return data

def file_exists(file_path: str) -> None:
    if not os.path.exists(file_path):
        raise FileNotFoundError("File not found: " + file_path)

def build_map_and_reference_path(
        cfg: NamedTuple,
        in_pkg_share: Callable[[str], str],
        log_fn: Callable[[str], None] = print,
        ) -> Tuple[Map, ReferencePath]:
    """Builds the Map + ReferencePath described by a loaded config.yaml.

    in_pkg_share resolves a config-relative path to an absolute one (each
    caller has its own package-share-dir prefix helper). log_fn receives the
    "using given reference path" / "using waypoints" status message; pass a
    ROS logger's .info (or similar) to route it through proper logging
    instead of the print() default.
    """
    map_ = Map(in_pkg_share(cfg.map.yaml_path)) # type: ignore

    cfg_ref_path = cfg.reference_path # type: ignore
    if cfg_ref_path.csv_path != "": # type: ignore
        log_fn("Using given reference path")
        wp_x, wp_y, _, _ = load_ref_path(in_pkg_share(cfg_ref_path.csv_path)) # type: ignore
    else:
        log_fn("Using waypoints to create reference path")
        wp_x, wp_y = load_waypoints(in_pkg_share(cfg.waypoints.csv_path)) # type: ignore

    reference_path = ReferencePath(
        map_,
        wp_x,
        wp_y,
        cfg_ref_path.resolution,
        cfg_ref_path.smoothing_distance,
        cfg_ref_path.max_width,
        cfg_ref_path.circular)

    return map_, reference_path
