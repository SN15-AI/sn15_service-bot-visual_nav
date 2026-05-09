"""Drive interface abstractions with safe null defaults."""

__all__ = [
    "CommandEnvelope",
    "DriveCommandResult",
    "DriveController",
    "DriveSafetyConfig",
    "NullDrive",
]


def __getattr__(name: str):
    if name in __all__:
        from .interface import (
            CommandEnvelope,
            DriveController,
            DriveSafetyConfig,
            NullDrive,
        )
        from .interface_types import DriveCommandResult

        return {
            "CommandEnvelope": CommandEnvelope,
            "DriveCommandResult": DriveCommandResult,
            "DriveController": DriveController,
            "DriveSafetyConfig": DriveSafetyConfig,
            "NullDrive": NullDrive,
        }[name]
    raise AttributeError(name)
