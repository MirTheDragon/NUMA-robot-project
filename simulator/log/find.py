"""Search the test log.

python3 find.py knee_peak --setting "step circle"   rows about a setting, only the measures you name
python3 find.py --test sudden --legs 3 --code b75ac75
python3 find.py --text suspension                   pages that mention a word
"""
import argparse
import csv
from pathlib import Path

ROUNDS = Path(__file__).resolve().parent / "rounds"
FIXED = ["code", "legs", "test", "height_cm", "setting", "value"]


def main():
    parser = argparse.ArgumentParser(description="Search the test log.")
    parser.add_argument("measures", nargs="*", help="part of a column name, such as knee_peak")
    parser.add_argument("--setting", default="", help="part of the setting or its value")
    parser.add_argument("--test", default="", help="part of the test name")
    parser.add_argument("--code", default="", help="part of the version")
    parser.add_argument("--legs", default="", help="legs lifted at a time: 1, 2 or 3")
    parser.add_argument("--height", default="", help="body height in cm")
    parser.add_argument("--text", default="", help="search the pages instead of the figures")
    parser.add_argument("--max", type=int, default=40, help="rows shown per file")
    args = parser.parse_args()

    if args.text:
        for page in sorted(ROUNDS.glob("*.md")):
            for line in page.read_text(encoding="utf-8").splitlines():
                if args.text.lower() in line.lower():
                    print(f"{page.name}: {line.strip()}")
        return

    for path in sorted(ROUNDS.glob("*.csv")):
        with open(path, encoding="utf-8", newline="") as file:
            rows = [row for row in csv.DictReader(file) if matches(row, args)]
        if rows:
            show(path.name, rows, args)


def matches(row, args):
    setting = f"{row['setting']} {row['value']}".lower()
    return (args.setting.lower() in setting and args.test.lower() in row["test"].lower()
            and args.code.lower() in row["code"].lower()
            and args.legs in ("", row["legs"]) and args.height in ("", row["height_cm"])
            and (not args.measures or any(measured(row, args.measures))))


def measured(row, measures):
    """The filled measures of a row, only the asked ones if any were named."""
    for name, value in row.items():
        if name in FIXED or name in ("part", "kept") or value in ("", None):
            continue
        if not measures or any(part.lower() in name.lower() for part in measures):
            yield f"{name}={value}"


def show(name, rows, args):
    print(f"\n{name}  ({len(rows)} rows)")
    for row in rows[:args.max]:
        run = " | ".join(row[key] for key in FIXED + ["part"] if row.get(key))
        print(f"  {run}  ->  " + "  ".join(measured(row, args.measures)))
    if len(rows) > args.max:
        print(f"  ... {len(rows) - args.max} more, use --max or narrow the search")


if __name__ == "__main__":
    main()
