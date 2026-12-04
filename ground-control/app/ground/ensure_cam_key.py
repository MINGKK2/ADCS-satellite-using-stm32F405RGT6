import os
from pathlib import Path
import re
import secrets
import sys


KEY_PATTERN = re.compile(r"[0-9a-fA-F]{64}\Z")
KEY_PATH = Path.home() / ".cam_image_key"


def validate_key(value, source):
    value = value.strip()
    if not KEY_PATTERN.fullmatch(value):
        raise ValueError(f"{source} must contain exactly 64 hexadecimal characters")
    return value.lower()


def main():
    env_key = os.getenv("CAM_IMAGE_KEY", "").strip()
    generated = False

    if env_key:
        key = validate_key(env_key, "CAM_IMAGE_KEY")
        if KEY_PATH.exists():
            saved_key = validate_key(
                KEY_PATH.read_text(encoding="ascii"),
                str(KEY_PATH),
            )
            if saved_key != key:
                raise ValueError(
                    f"CAM_IMAGE_KEY does not match the key saved in {KEY_PATH}"
                )
    elif KEY_PATH.exists():
        key = validate_key(
            KEY_PATH.read_text(encoding="ascii"),
            str(KEY_PATH),
        )
    else:
        key = secrets.token_hex(32)
        generated = True

    KEY_PATH.write_text(key + "\n", encoding="ascii")

    if generated:
        print("A new CAM_IMAGE_KEY was generated and saved locally.")
    else:
        print("CAM_IMAGE_KEY is ready.")

    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, UnicodeError, ValueError) as exc:
        print(f"[LOI] {exc}", file=sys.stderr)
        sys.exit(1)
