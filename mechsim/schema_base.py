"""Shared base for data-file models (L4, invariant 3).

Every data-file model derives from `StrictModel`: unknown keys are rejected and values are never coerced, so a file
either matches its schema exactly or fails to load; a key that is no field is told with the fields there are.
`format_errors` turns a pydantic `ValidationError` into one line per error for the loaders' reports.
"""

from __future__ import annotations

import difflib
from typing import Any, Self

from pydantic import BaseModel, ConfigDict, ModelWrapValidatorHandler, ValidationError, model_validator
from pydantic_core import InitErrorDetails, PydanticCustomError

NO_SUCH_FIELD = "extra_forbidden"
NAMED_FIELDS = 12


class StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)

    @model_validator(mode="wrap")
    @classmethod
    def _name_the_fields(cls, data: Any, handler: ModelWrapValidatorHandler[Self]) -> Self:
        """The error of a field this model does not have names those it has (INV-003): the model is known here alone,
        pydantic's error carries only its title."""
        try:
            return handler(data)
        except ValidationError as error:
            found = error.errors(include_url=False)
            if not any(item["type"] == NO_SUCH_FIELD and len(item["loc"]) == 1 for item in found):
                raise
            told: list[InitErrorDetails] = []
            for item in found:
                message = str(item["msg"])
                if item["type"] == NO_SUCH_FIELD and len(item["loc"]) == 1:
                    message = _no_such_field(str(item["loc"][0]), cls)
                kind = PydanticCustomError(item["type"], message)
                told.append(InitErrorDetails(type=kind, loc=item["loc"], input=item["input"]))
            raise ValidationError.from_exception_data(error.title, told) from None


def _no_such_field(name: str, model: type[BaseModel]) -> str:
    fields = sorted(field.alias or key for key, field in model.model_fields.items())
    if len(fields) == 0:
        return "no such field; there is none here"
    if len(fields) <= NAMED_FIELDS:
        return f"no such field; here: {', '.join(fields)}"
    nearest = difflib.get_close_matches(name, fields, NAMED_FIELDS, cutoff=0.0)
    return f"no such field; here, the most alike first: {', '.join(nearest)} and {len(fields) - NAMED_FIELDS} more"


def _location_part(part: str | int) -> str | None:
    if isinstance(part, int):
        return str(part)
    if part[:1].isupper() or "[" in part or "-" in part:
        return None
    return part


def format_errors(error: ValidationError) -> list[str]:
    """One line per error, union branch names dropped from the path; the `${name}` branch's own error is dropped."""
    messages: list[str] = []
    for item in error.errors():
        if any(isinstance(part, str) and part.startswith("is-instance[OpenValue]") for part in item["loc"]):
            continue
        parts = [_location_part(part) for part in item["loc"]]
        location = ".".join(part for part in parts if part is not None)
        text = str(item["msg"]).removeprefix("Value error, ")
        for line in text.split("\n"):
            message = line
            if location != "":
                message = f"{location}: {line}"
            if message not in messages:
                messages.append(message)
    return messages


def one_line(error: Exception) -> str:
    """The text of a parser's error, which it lays out over several lines, as the one line an error has in a report."""
    return " ".join(str(error).split())
