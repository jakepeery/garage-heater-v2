"""Gives PlatformIO the password from include/secrets.h for updates over WiFi."""
import pathlib
import re

Import("env")  # noqa: F821  (PlatformIO provides this)

secrets = pathlib.Path(env.subst("$PROJECT_INCLUDE_DIR")) / "secrets.h"  # noqa: F821
found = re.search(r'^\s*#define\s+OTA_PASSWORD\s+"([^"]+)"', secrets.read_text(), re.M) if secrets.exists() else None
if not found:
    raise SystemExit("Copy include/secrets.example.h to include/secrets.h and choose a password first.")
env.Append(UPLOAD_FLAGS=["--auth=" + found.group(1)])  # noqa: F821
