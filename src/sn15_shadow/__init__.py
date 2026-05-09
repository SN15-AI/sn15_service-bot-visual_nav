"""Read-only live shadow mode for SN15 autonomy."""

__all__ = ["ShadowModeConfig", "ShadowModeReport", "ShadowModeRunner"]


def __getattr__(name: str):
    if name in __all__:
        from .runner import ShadowModeConfig, ShadowModeReport, ShadowModeRunner

        return {
            "ShadowModeConfig": ShadowModeConfig,
            "ShadowModeReport": ShadowModeReport,
            "ShadowModeRunner": ShadowModeRunner,
        }[name]
    raise AttributeError(name)
