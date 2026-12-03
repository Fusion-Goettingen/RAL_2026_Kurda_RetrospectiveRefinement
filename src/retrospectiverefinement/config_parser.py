# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
import yaml
from dataclasses import asdict, fields, is_dataclass
from typing import get_origin, get_args, Union
from retrospectiverefinement.config import Config


def check_type(value, expected_type, field_name):
    origin = get_origin(expected_type)

    # Handle Optional[...] (Union[..., None])
    if origin is Union:
        args = get_args(expected_type)
        if value is None and type(None) in args:
            return
        if not any(isinstance(value, t) for t in args if t is not type(None)):
            raise TypeError(f"Field '{field_name}' expected {expected_type}, got {type(value)}")
        return

    # Handle list[T]
    if origin is list:
        if not isinstance(value, list):
            raise TypeError(f"Field '{field_name}' expected list, got {type(value)}")
        inner_type = get_args(expected_type)[0]
        for v in value:
            check_type(v, inner_type, field_name)
        return

    # Handle nested dataclass
    if is_dataclass(expected_type):
        if not isinstance(value, dict):
            raise TypeError(f"Field '{field_name}' expected dict for nested dataclass")
        return

    # Handle basic types
    if not isinstance(value, expected_type):
        raise TypeError(f"Field '{field_name}' expected {expected_type}, got {type(value)}")


def from_dict(cls, data: dict):
    if not is_dataclass(cls):
        return data
    
    # Check for unknown fields
    valid_fields = {f.name for f in fields(cls)}
    for key in data:
        if key not in valid_fields:
            raise ValueError(f"Unknown field '{key}' for {cls.__name__}")

    kwargs = {}
    for f in fields(cls):
        value = data.get(f.name)

        if value is None:
            continue

        field_type = f.type
        origin = get_origin(field_type)

        check_type(value, field_type, f.name)

        # Handle nested dataclass
        if is_dataclass(field_type):
            kwargs[f.name] = from_dict(field_type, value)

        # Handle lists of dataclasses
        elif origin is list:
            inner_type = get_args(field_type)[0]
            kwargs[f.name] = [
                from_dict(inner_type, v) for v in value
            ]

        else:
            kwargs[f.name] = value

    return cls(**kwargs)


def read_config(path: str) -> Config:
    with open(path) as f:
        data = yaml.safe_load(f)

    return from_dict(Config,data)

def write_config(config: Config, path: str):
    with open(path, "w") as f:
        yaml.dump(asdict(config), f)


def update_missing_fields(config: Config):
    if config.mapping.max_keyframe_distance < 0:
        config.mapping.max_keyframe_distance = config.dataloader.max_range / 3
        print("mapping.max_keyframe_distance not provided. Auto-resolving as dataloader.max_range / 3")

    if config.mapping.min_keyframe_distance < 0:
        config.mapping.min_keyframe_distance = config.mapping.max_keyframe_distance / 5
        print("mapping.min_keyframe_distance not provided. Auto-resolving as mapping.max_keyframe_distance / 5")
    

    return config
