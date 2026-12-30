"""Shared pytest environment isolation for GitHub Actions runner variables."""

from __future__ import annotations

import pytest

_GITHUB_ENV_VARS = (
    "GITHUB_EVENT_PATH",
    "GITHUB_STEP_SUMMARY",
    "GITHUB_RUN_ID",
    "GITHUB_REPOSITORY",
    "GITHUB_SERVER_URL",
    "GITHUB_API_URL",
    "GITHUB_TOKEN",
)


@pytest.fixture(autouse=True)
def _isolate_github_env(monkeypatch: pytest.MonkeyPatch) -> None:
    """Clear outer GitHub Actions runner variables across all unit tests."""
    for name in _GITHUB_ENV_VARS:
        monkeypatch.delenv(name, raising=False)
