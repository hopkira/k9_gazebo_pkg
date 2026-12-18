#!/usr/bin/env python3
"""YAML overlay helpers for K9 Nav2 parameter tuning."""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Iterable, Optional

import yaml


def load_yaml(path) -> dict:
    with Path(path).open() as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f'expected a YAML mapping in {path}')
    return data


def deep_merge(base: dict, overlay: dict) -> dict:
    """Recursively merge overlay into base in place; non-dict values replace."""
    for key, value in (overlay or {}).items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            deep_merge(base[key], value)
        else:
            base[key] = value
    return base


def set_dotted(config: dict, dotted: str, value) -> None:
    """Set ``a.b.c`` in a nested mapping, creating intermediate dicts."""
    parts = dotted.split('.')
    if not all(parts):
        raise ValueError(f'invalid dotted parameter path: {dotted!r}')
    current = config
    for part in parts[:-1]:
        nxt = current.get(part)
        if not isinstance(nxt, dict):
            nxt = {}
            current[part] = nxt
        current = nxt
    current[parts[-1]] = value


def parse_override(text: str):
    """Parse a dotted key=value string; value uses YAML scalar/list syntax."""
    if '=' not in text:
        raise ValueError(f'override must be key=value, got {text!r}')
    key, raw = text.split('=', 1)
    return key.strip(), yaml.safe_load(raw)


def build_overlay(sets: Optional[Iterable[str]] = None,
                  base: Optional[dict] = None) -> dict:
    data = copy.deepcopy(base or {})
    for item in sets or ():
        key, value = parse_override(item)
        set_dotted(data, key, value)
    return data


def write_yaml(path, data: dict) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return path


def build_overlay_from_mapping(overrides: Optional[dict],
                               base: Optional[dict] = None) -> dict:
    data = copy.deepcopy(base or {})
    for key, value in (overrides or {}).items():
        set_dotted(data, key, value)
    return data
