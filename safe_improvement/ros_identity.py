"""Stable message identity excludes unspecified CDR padding bytes."""
import hashlib
import json
from rosidl_runtime_py.convert import message_to_ordereddict


def message_digest(message):
    # IEEE NaN/Infinity tokens are retained for sensor identity, never for permission.
    value=message_to_ordereddict(message)
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=True).encode()).hexdigest()
