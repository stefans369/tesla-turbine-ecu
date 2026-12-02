"""Loads the compiled controller and exposes it to Python.

The three public structs are read from firmware/include/ecu.h at import time,
so there is no second copy of their layout to keep in step. The sizes are then
checked against what the compiler produced.
"""
from __future__ import annotations

import ctypes
import os
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HEADER = ROOT / "firmware" / "include" / "ecu.h"
DEFAULT_LIB = ROOT / "build" / "libecu.so"

_CTYPES = {"float": ctypes.c_float, "uint32_t": ctypes.c_uint32}


def _parse_header(text: str):
    defines = {m.group(1): int(m.group(2)) for m in re.finditer(r"#define\s+(ECU_NUM_\w+)\s+(\d+)", text)}
    constants = {}
    for m in re.finditer(r"#define\s+(ECU_(?:FAULT|WARN)_\w+)\s+\(1u << (\d+)\)", text):
        constants[m.group(1)] = 1 << int(m.group(2))
    for m in re.finditer(r"#define\s+(ECU_VALVE_\w+)\s+(\d+)", text):
        constants[m.group(1)] = int(m.group(2))
    for m in re.finditer(r"(ECU_(?:STATE|POLICY)_\w+)\s*=\s*(\d+)", text):
        constants[m.group(1)] = int(m.group(2))

    structs = {}
    for body, name in re.findall(r"typedef struct \{(.*?)\}\s*(ecu_\w+_t);", text, flags=re.S):
        body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
        fields = []
        for decl in body.split(";"):
            decl = decl.strip()
            if not decl:
                continue
            m = re.fullmatch(r"(float|uint32_t)\s+(\w+)(?:\[(\w+)\])?", decl)
            if m is None:
                raise RuntimeError(f"ecu.h: cannot parse field {decl!r} in {name}")
            ctype = _CTYPES[m.group(1)]
            if m.group(3):
                ctype = ctype * defines[m.group(3)]
            fields.append((m.group(2), ctype))
        structs[name] = type(name, (ctypes.Structure,), {"_fields_": fields})
    return structs, constants, defines


_structs, CONST, _defines = _parse_header(HEADER.read_text())
Inputs = _structs["ecu_inputs_t"]
Outputs = _structs["ecu_outputs_t"]
Config = _structs["ecu_config_t"]
NUM_LOADS = _defines["ECU_NUM_LOADS"]
NUM_VALVES = _defines["ECU_NUM_VALVES"]

# Valve masks by position on the housing
BOTTOM = 1 << CONST["ECU_VALVE_BOTTOM"]
TOP = 1 << CONST["ECU_VALVE_TOP"]
LEFT = 1 << CONST["ECU_VALVE_LEFT"]
RIGHT = 1 << CONST["ECU_VALVE_RIGHT"]
SYMMETRIC_PATTERNS = (0, BOTTOM, BOTTOM | TOP, BOTTOM | LEFT | RIGHT)

STATE_NAMES = {v: k.replace("ECU_STATE_", "") for k, v in CONST.items() if k.startswith("ECU_STATE_")}
FAULT_NAMES = {v: k.replace("ECU_FAULT_", "") for k, v in CONST.items() if k.startswith("ECU_FAULT_")}
WARN_NAMES = {v: k.replace("ECU_WARN_", "") for k, v in CONST.items() if k.startswith("ECU_WARN_")}


def fault_names(bits: int) -> list[str]:
    return [name for bit, name in sorted(FAULT_NAMES.items()) if bits & bit]


def warning_names(bits: int) -> list[str]:
    return [name for bit, name in sorted(WARN_NAMES.items()) if bits & bit]


def valve_names(mask: int) -> str:
    names = [n for n, bit in (("B", BOTTOM), ("T", TOP), ("L", LEFT), ("R", RIGHT)) if mask & bit]
    return "+".join(names) if names else "none"


def _load():
    path = Path(os.environ.get("ECU_LIB", DEFAULT_LIB))
    if not path.is_absolute():
        path = ROOT / path
    if not path.exists():
        raise RuntimeError(f"{path} not found - run `make lib` first")
    lib = ctypes.CDLL(str(path))
    for fn in ("ecu_sizeof", "ecu_inputs_sizeof", "ecu_outputs_sizeof", "ecu_config_sizeof"):
        getattr(lib, fn).restype = ctypes.c_size_t
    lib.ecu_default_config.argtypes = [ctypes.POINTER(Config)]
    lib.ecu_init.argtypes = [ctypes.c_void_p, ctypes.POINTER(Config)]
    lib.ecu_step.argtypes = [ctypes.c_void_p, ctypes.POINTER(Inputs), ctypes.POINTER(Outputs)]
    lib.ecu_valve_pattern.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint32)]
    lib.ecu_valve_pattern.restype = ctypes.c_uint32
    for struct, fn in ((Inputs, lib.ecu_inputs_sizeof), (Outputs, lib.ecu_outputs_sizeof),
                       (Config, lib.ecu_config_sizeof)):
        if ctypes.sizeof(struct) != fn():
            raise RuntimeError(f"{struct.__name__}: header and library disagree on size")
    return lib


LIB = _load()


def default_config(**overrides) -> Config:
    cfg = Config()
    LIB.ecu_default_config(ctypes.byref(cfg))
    for key, value in overrides.items():
        if not hasattr(cfg, key):
            raise AttributeError(f"no config field {key!r}")
        if isinstance(value, (list, tuple)):
            for i, v in enumerate(value):
                getattr(cfg, key)[i] = v
        else:
            setattr(cfg, key, value)
    return cfg


class Ecu:
    """One controller instance living in a caller-owned buffer, as on the target."""

    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg if cfg is not None else default_config()
        self._mem = ctypes.create_string_buffer(LIB.ecu_sizeof())
        self.inputs = Inputs()
        self.outputs = Outputs()
        LIB.ecu_init(self._mem, ctypes.byref(self.cfg))

    def step(self, **fields) -> Outputs:
        for key, value in fields.items():
            setattr(self.inputs, key, value)
        LIB.ecu_step(self._mem, ctypes.byref(self.inputs), ctypes.byref(self.outputs))
        return self.outputs
