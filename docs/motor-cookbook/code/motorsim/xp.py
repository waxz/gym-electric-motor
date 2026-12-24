"""Tiny numpy/torch compatibility layer so that the same code runs on CPU arrays and GPU tensors."""
import numpy as np


def is_torch(x) -> bool:
    return type(x).__module__.startswith("torch")


def zeros_like(x):
    return x * 0


def clip(x, lo, hi):
    if is_torch(x):
        import torch
        return torch.clamp(x, min=lo, max=hi) if not (is_torch(lo) or is_torch(hi)) else torch.minimum(torch.maximum(x, lo), hi)
    return np.clip(x, lo, hi)


def sqrt(x):
    return x.sqrt() if is_torch(x) else np.sqrt(x)


def minimum(x, y):
    if is_torch(x):
        import torch
        return torch.minimum(x, y if is_torch(y) else torch.full_like(x, y))
    return np.minimum(x, y)


def tanh(x):
    return x.tanh() if is_torch(x) else np.tanh(x)
