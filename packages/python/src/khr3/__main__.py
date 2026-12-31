"""`python -m khr3 install` installs the @khr3/cad npm package that compiles documents."""
import argparse
import sys

from . import _js
from ._schema import SCHEMA_VERSION


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m khr3")
    commands = parser.add_subparsers(dest="command", required=True)
    install = commands.add_parser("install", help=f"install {_js.PACKAGE}@{SCHEMA_VERSION}")
    install.add_argument("--root", help=f"install here instead of {_js.cache_root()}")
    commands.add_parser("where", help=f"print the directory {_js.PACKAGE} is loaded from")
    args = parser.parse_args(argv)
    if args.command == "install":
        print(_js.install(root=args.root))
    else:
        print(_js.find_root())
    return 0


if __name__ == "__main__":
    sys.exit(main())
