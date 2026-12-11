"""Stella NavLab: bounded, deterministic experiment-research agent.

Uses an explicit hypothesis library; no LLM credentials or source rewriting.
The project-native simulator imports its siblings as top-level modules.
"""
from pathlib import Path
import sys

NAV_ROOT = Path(__file__).resolve().parents[1]
if str(NAV_ROOT) not in sys.path:
    sys.path.insert(0, str(NAV_ROOT))
