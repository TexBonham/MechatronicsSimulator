"""Which CPU features the C library's math functions use in this process (REC-029, Decisions row 55).

glibc and the UCRT pick their variants of `sin`, `cos`, `exp`, `atan2` and `pow` by CPU, and the fused variants round
differently, so two machines that differ here can give recordings that differ in last digits.
"""

from __future__ import annotations

import ctypes
import platform

FEATURES = ("avx2", "fma", "fma4")
LEVEL = ("avx2", "fma")
_X86_64 = ("x86_64", "amd64")

# (feature, glibc's leaf index, register, bit): Intel SDM volume 2A, CPUID leaf 7 EBX bit 5 and leaf 1 ECX bit 12;
# AMD APM volume 3, leaf 8000_0001h ECX bit 16. The indices are glibc's CPUID_INDEX_7, _1 and _80000001.
_GLIBC_BITS = (("avx2", 1, 1, 5), ("fma", 0, 2, 12), ("fma4", 2, 2, 16))
_PF_AVX2_INSTRUCTIONS_AVAILABLE = 40


class _GlibcLeaf(ctypes.Structure):
    """`struct cpuid_feature` of glibc's <sys/platform/x86.h>: the CPU's bits, then the bits glibc uses."""

    _fields_ = [("present", ctypes.c_uint * 4), ("active", ctypes.c_uint * 4)]


def _glibc_features() -> tuple[str, ...] | None:
    try:
        leaf = ctypes.CDLL(None)["__x86_get_cpuid_feature_leaf"]
    except (OSError, AttributeError):
        return None
    leaf.argtypes = [ctypes.c_uint]
    leaf.restype = ctypes.POINTER(_GlibcLeaf)
    return tuple(name for name, index, register, bit in _GLIBC_BITS if leaf(index).contents.active[register] >> bit & 1)


def _ucrt_features() -> tuple[str, ...] | None:
    try:
        fma = ctypes.CDLL("ucrtbase")["_get_FMA3_enable"]
        avx2 = ctypes.CDLL("kernel32")["IsProcessorFeaturePresent"]
    except (OSError, AttributeError):
        return None
    found = []
    if avx2(_PF_AVX2_INSTRUCTIONS_AVAILABLE) != 0:
        found.append("avx2")
    if fma() != 0:
        found.append("fma")
    return tuple(found)


def cpu_math_features() -> tuple[str, ...] | None:
    """The names of FEATURES the C library's math functions may use here; None off x86-64 and where the library does
    not say (glibc before 2.33, musl)."""
    if platform.machine().lower() not in _X86_64:
        return None
    if platform.system() == "Windows":
        return _ucrt_features()
    return _glibc_features()


def at_level(features: tuple[str, ...] | None) -> bool:
    """Whether recordings made with `features` are the ones shown identical to each other (INV-022, INV-023)."""
    return features is not None and all(name in features for name in LEVEL)


def level_line(features: tuple[str, ...] | None, machine: str) -> str | None:
    """The report note of a run below the level, or None: at the level, and off x86-64, where no level is stated."""
    if at_level(features) or machine.lower() not in _X86_64:
        return None
    if features is None:
        found = "whether this machine's C library uses FMA and AVX2 in its math functions could not be read"
    else:
        used = ", ".join(features) or "none"
        found = f"this machine's C library runs its math functions without both FMA and AVX2 (in use: {used})"
    return (
        f"warning: {found}; this recording may differ in last digits from one made with both, and no stored digest "
        "applies to it (REC-029, Decisions row 55)"
    )
