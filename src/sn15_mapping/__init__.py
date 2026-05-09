"""Depth-based local mapping primitives for SN15."""

__all__ = ["DepthProjectionConfig", "DepthProjectionResult", "DepthToGridProjector"]


def __getattr__(name: str):
    if name in __all__:
        from .depth_projector import DepthProjectionConfig, DepthProjectionResult, DepthToGridProjector

        return {
            "DepthProjectionConfig": DepthProjectionConfig,
            "DepthProjectionResult": DepthProjectionResult,
            "DepthToGridProjector": DepthToGridProjector,
        }[name]
    raise AttributeError(name)
