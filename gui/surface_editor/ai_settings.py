"""Remembered chat connection settings, so they need not be typed every session.

API keys go to the operating system's credential store through ``keyring``
(Windows Credential Manager on Windows), one entry per provider.  The
provider, model ID and API base URL are not secret and go to a small JSON
file in the user's profile (%APPDATA%/Physics_GUI/ai_settings.json), never
inside the repository.  Every function fails soft: a missing keyring package
or an unreadable file just means nothing is remembered.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

SERVICE = "Physics_GUI AI chat"


def settings_path() -> Path:
    base = os.environ.get("APPDATA") or os.path.join(Path.home(), ".config")
    return Path(base) / "Physics_GUI" / "ai_settings.json"


def load() -> dict:
    """{"provider": last used provider, "providers": {name: {"model", "base_url"}}}"""
    try:
        data = json.loads(settings_path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {"provider": None, "providers": {}}
    if not isinstance(data, dict):
        return {"provider": None, "providers": {}}
    providers = data.get("providers")
    return {"provider": data.get("provider"), "providers": providers if isinstance(providers, dict) else {}}


def remember(provider: str, model: str, base_url: str) -> None:
    data = load()
    data["provider"] = provider
    data["providers"][provider] = {"model": model, "base_url": base_url}
    path = settings_path()
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data, indent=1), encoding="utf-8")
    except OSError:
        pass


def _keyring():
    try:
        import keyring
        return keyring
    except Exception:
        return None


def key_store_available() -> bool:
    return _keyring() is not None


def get_key(provider: str) -> str:
    kr = _keyring()
    if kr is None:
        return ""
    try:
        return kr.get_password(SERVICE, provider) or ""
    except Exception:
        return ""


def set_key(provider: str, key: str) -> bool:
    """Store the key; False if there is no credential store to put it in."""
    kr = _keyring()
    if kr is None or not key:
        return False
    try:
        kr.set_password(SERVICE, provider, key)
        return True
    except Exception:
        return False


def forget(provider: str) -> None:
    """Delete the stored key and the remembered model/URL of one provider."""
    kr = _keyring()
    if kr is not None:
        try:
            kr.delete_password(SERVICE, provider)
        except Exception:
            pass
    data = load()
    if data["providers"].pop(provider, None) is not None:
        try:
            settings_path().write_text(json.dumps(data, indent=1), encoding="utf-8")
        except OSError:
            pass
