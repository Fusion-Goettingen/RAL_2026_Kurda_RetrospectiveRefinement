# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
def parse_overrides(unknown):
    overrides = {}

    key = None
    for item in unknown:
        if item.startswith("--"):
            key = item[2:]
        else:
            overrides[key] = item
            key = None

    return overrides

def set_nested_attr(obj, key, value):
    parts = key.split(".")
    for p in parts[:-1]:
        obj = getattr(obj, p)

    field_name = parts[-1]

    field_type = type(getattr(obj, field_name))
    value = cast_value(value, field_type)

    setattr(obj, field_name, value)

def cast_value(value: str, target_type):
    if target_type is bool:
        return value.lower() in ("true", "1", "yes")

    if target_type is int:
        return int(value)

    if target_type is float:
        return float(value)

    return value

def apply_overrides(config, overrides):
    for key, value in overrides.items():
        set_nested_attr(config, key, value)