#!/usr/bin/env python3

import yaml
from typing import NamedTuple

# ROS 2
from ament_index_python.packages import get_package_share_directory

# Multi_Purpose_MPC
from multi_purpose_mpc_ros.core.reference_path import ReferencePath

# Project
from multi_purpose_mpc_ros.common import convert_to_namedtuple, file_exists, build_map_and_reference_path


class ReferencePathGenerator():
    PKG_PATH: str = get_package_share_directory('multi_purpose_mpc_ros') + "/"

    @classmethod
    def __new__(cls, *args, **kwargs):
        raise TypeError(f"Cannot instantiate {cls.__name__}")

    @classmethod
    def get_reference_path(cls, config_path: str) -> ReferencePath:
        cfg = cls.__load_config(config_path)
        return cls.__generate_ref_path(cfg)

    @classmethod
    def __load_config(cls, config_path: str) -> NamedTuple:
        with open(config_path, "r") as f:
            cfg: NamedTuple = convert_to_namedtuple(yaml.safe_load(f))

        # Check if the files exist
        mandatory_files = [cfg.map.yaml_path, cfg.waypoints.csv_path]
        for file_path in mandatory_files:
            file_exists(cls.__in_pkg_share(file_path))
        return cfg

    @classmethod
    def __generate_ref_path(cls, cfg: NamedTuple) -> ReferencePath:
        _map, reference_path = build_map_and_reference_path(cfg, cls.__in_pkg_share)
        return reference_path

    @classmethod
    def __in_pkg_share(cls, file_path: str) -> str:
        return cls.PKG_PATH + file_path
