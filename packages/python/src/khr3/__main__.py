"""`python -m khr3 install` updates to the latest @khr3/cad, which compiles documents."""
import argparse
import sys

from . import _js


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m khr3")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("install", help=f"install or update to the latest {_js.PACKAGE}")
    commands.add_parser("where", help=f"print the directory {_js.PACKAGE} runs from")
    args = parser.parse_args(argv)
    print(_js.install() if args.command == "install" else _js.runtime_dir())
    return 0


if __name__ == "__main__":
    sys.exit(main())
