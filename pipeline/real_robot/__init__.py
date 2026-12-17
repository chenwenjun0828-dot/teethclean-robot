"""Real-robot end-to-end perception, registration and four-standoff planning workflow."""

from .workflow import run_batch, run_full_pipeline

__all__ = ["run_batch", "run_full_pipeline"]
