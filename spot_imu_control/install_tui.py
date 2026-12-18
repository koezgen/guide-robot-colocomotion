"""Run from the project root after extracting this add-on.

Adds only the 'external' viewer choice to record_only.py. Preserves other local
edits, writes a backup, and refuses an unfamiliar parser rather than guessing.
The normal experiment runner already supports --viewer external.
"""
from pathlib import Path


def main():
    target = Path(__file__).resolve().parent / "spot_imu" / "record_only.py"
    if not target.is_file():
        raise SystemExit("Extract this add-on into your existing project root first.")
    original = target.read_bytes()
    old = b"choices=['auto', 'off']"
    new = b"choices=['auto', 'external', 'off']"
    if new in original:
        print("Record-only external viewer support is already installed.")
        return
    if original.count(old) != 1:
        raise SystemExit("Unrecognized record_only.py; no changes made. Add 'external' to the --viewer choices manually.")
    backup = target.with_name("record_only.py.before_textual")
    if backup.exists():
        raise SystemExit("Backup already exists; no changes made. Review record_only.py.before_textual first.")
    backup.write_bytes(original)
    target.write_bytes(original.replace(old, new))
    print("Ready. record_only.py now accepts --viewer external. Original saved as record_only.py.before_textual.")


if __name__ == "__main__":
    main()
