"""Enter LLM and WALL-X VLA API keys without putting them in the repository.

The file is written with mode 0600 under .work/ (or QUANTA_KEYS_FILE).  It is
sourced by run_lab.sh and read by keys_ui.py / lab.py.  Keys are never printed.
"""
from __future__ import annotations

import argparse
import getpass
import os
import shlex
import stat
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT = Path(os.environ.get("QUANTA_KEYS_FILE", ROOT / ".work/quanta_keys.env"))

FIELDS = (
    ("LLM_API_KEY", "LLM API key", True, ""),
    ("LLM_BASE_URL", "LLM base URL", False, "https://api.ikuncode.ai/v1"),
    ("LLM_MODEL", "LLM model", False, "deepseek-v4.1-flash"),
    ("VLA_API_KEY", "WALL-X VLA API key", True, ""),
    ("VLA_ENDPOINT", "WALL-X endpoint", False, "wss://maas-api.x2robot.com/v1/vla/wallx"),
)


def read_keys(path: Path) -> dict[str, str]:
    values = {}
    if not path.is_file():
        return values
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line.startswith("export "):
            continue
        try:
            key, value = line[len("export "):].split("=", 1)
            values[key] = shlex.split(value)[0] if value else ""
        except (ValueError, IndexError):
            continue
    return values


def mask(value: str) -> str:
    if not value:
        return "<empty>"
    return value[:4] + "…" + value[-4:] if len(value) > 10 else "***"


def write_keys(path: Path, values: dict[str, str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# Quanta API keys. Keep this file private; do not commit it."]
    for key, _, _, _ in FIELDS:
        lines.append(f"export {key}={shlex.quote(values.get(key, ''))}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    path.chmod(stat.S_IRUSR | stat.S_IWUSR)


def interactive(path: Path) -> None:
    old = read_keys(path)
    values = dict(old)
    print(f"配置文件: {path}")
    print("直接回车保留当前值；API key 输入不回显。\n")
    for key, label, secret, default in FIELDS:
        current = old.get(key, "")
        if secret:
            suffix = "，已设置（回车保留）" if current else ""
            value = getpass.getpass(f"{label}{suffix}: ").strip()
        else:
            show = current or default
            value = input(f"{label} [{show}]: ").strip()
        if value:
            values[key] = value
        elif current:
            values[key] = current
        elif default and not secret:
            values[key] = default
        else:
            values[key] = ""
    write_keys(path, values)
    print(f"\n已写入 {path}（权限 600）")
    for key, label, secret, _ in FIELDS:
        print(f"  {label}: {'<redacted>' if secret and values.get(key) else mask(values.get(key, ''))}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--file", type=Path, default=DEFAULT)
    parser.add_argument("--show", action="store_true", help="Show masked values only")
    parser.add_argument("--clear", action="store_true", help="Remove the key file")
    args = parser.parse_args()
    if args.clear:
        args.file.unlink(missing_ok=True)
        print(f"removed {args.file}")
        return
    if args.show:
        values = read_keys(args.file)
        print(f"{args.file}:")
        for key, label, secret, _ in FIELDS:
            print(f"  {label}: {'<redacted>' if secret and values.get(key) else mask(values.get(key, ''))}")
        return
    interactive(args.file)


if __name__ == "__main__":
    main()
