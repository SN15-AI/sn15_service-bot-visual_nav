"""Runtime diagnostics for SN15 autonomy deployment."""

__all__ = ["DiagnosticResult", "run_diagnostics"]


def __getattr__(name: str):
    if name in __all__:
        from .system import DiagnosticResult, run_diagnostics

        return {"DiagnosticResult": DiagnosticResult, "run_diagnostics": run_diagnostics}[name]
    raise AttributeError(name)
