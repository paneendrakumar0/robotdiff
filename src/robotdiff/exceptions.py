"""Exception hierarchy for robotdiff."""

from __future__ import annotations

from pathlib import Path


class RobotDiffError(Exception):
    """Base exception for robotdiff."""


class ParseError(RobotDiffError):
    """Raised when a robot description file fails validation or XML parsing."""

    def __init__(
        self,
        message: str,
        *,
        file_path: Path | str | None = None,
        line: int | None = None,
        column: int | None = None,
    ) -> None:
        self.raw_message = message
        self.file_path = Path(file_path) if file_path is not None else None
        self.line = line
        self.column = column
        super().__init__(self._format_message())

    def _format_message(self) -> str:
        location_parts: list[str] = []
        if self.file_path is not None:
            location_parts.append(str(self.file_path))
        if self.line is not None:
            location_parts.append(str(self.line))
            if self.column is not None:
                location_parts.append(str(self.column))
        if location_parts:
            return f"{':'.join(location_parts)}: {self.raw_message}"
        return self.raw_message


class UnsupportedFormatError(ParseError):
    """Raised when a robot description format is unrecognized or unsupported."""


class XacroExpansionError(ParseError):
    """Raised when Xacro expansion fails."""
