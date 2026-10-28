"""Uniform-density mass properties of a closed binary STL in CAD coordinates."""
from pathlib import Path
import struct

import numpy as np


def mass_properties(path: Path):
    raw = path.read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0]
    if len(raw) != 84 + count * 50:
        raise ValueError(f"Expected binary STL: {path}")
    records = np.frombuffer(raw, dtype=np.dtype([
        ("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")
    ]), offset=84, count=count)
    tri = records["vertices"].astype(np.float64) * 0.001
    # Shift the integration origin near the part to avoid cancellation from CAD offsets.
    shift = (tri.min(axis=(0, 1)) + tri.max(axis=(0, 1))) / 2
    a, b, c = np.moveaxis(tri - shift, 1, 0)
    signed = np.einsum("ni,ni->n", a, np.cross(b, c)) / 6
    volume = signed.sum()
    if abs(volume) < 1e-15:
        raise ValueError(f"Degenerate mesh volume: {path}")
    s = a + b + c
    center = np.einsum("n,ni->i", signed, s) / (4 * volume)
    second = np.einsum("n,ni,nj->ij", signed, s, s)
    for v in (a, b, c):
        second += np.einsum("n,ni,nj->ij", signed, v, v)
    covariance = second / (20 * volume) - np.outer(center, center)
    inertia_per_kg = np.trace(covariance) * np.eye(3) - covariance
    return abs(float(volume)), center + shift, inertia_per_kg


def combine(properties):
    """Combine (mass_kg, COM_m, inertia_about_COM_kg_m2) using parallel axes."""
    mass = sum(x[0] for x in properties)
    center = sum(m * c for m, c, _ in properties) / mass
    inertia = np.zeros((3, 3))
    for m, c, i in properties:
        delta = c - center
        inertia += i + m * (np.dot(delta, delta) * np.eye(3) - np.outer(delta, delta))
    return mass, center, (inertia + inertia.T) / 2
