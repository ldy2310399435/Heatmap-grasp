"""Generate a dimensioned A4 ChArUco board image."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


DICTIONARIES = {
    name: getattr(cv2.aruco, name)
    for name in dir(cv2.aruco)
    if name.startswith("DICT_") and isinstance(getattr(cv2.aruco, name), int)
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--squares-x", type=int, default=5)
    parser.add_argument("--squares-y", type=int, default=7)
    parser.add_argument("--square-mm", type=float, default=20.0)
    parser.add_argument("--marker-mm", type=float, default=15.0)
    parser.add_argument("--dictionary", default="DICT_5X5_1000", choices=sorted(DICTIONARIES))
    parser.add_argument("--dpi", type=int, default=300)
    args = parser.parse_args()

    if args.marker_mm >= args.square_mm:
        raise SystemExit("marker-mm must be smaller than square-mm")

    output = Path(args.output).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARIES[args.dictionary])
    board = cv2.aruco.CharucoBoard_create(
        args.squares_x,
        args.squares_y,
        args.square_mm / 1000.0,
        args.marker_mm / 1000.0,
        dictionary,
    )

    pixels_per_mm = args.dpi / 25.4
    page_width = round(210.0 * pixels_per_mm)
    page_height = round(297.0 * pixels_per_mm)
    board_width = round(args.squares_x * args.square_mm * pixels_per_mm)
    board_height = round(args.squares_y * args.square_mm * pixels_per_mm)
    board_image = board.draw((board_width, board_height), marginSize=0, borderBits=1)

    page = np.full((page_height, page_width), 255, dtype=np.uint8)
    x_offset = (page_width - board_width) // 2
    y_offset = (page_height - board_height) // 2
    page[y_offset : y_offset + board_height, x_offset : x_offset + board_width] = board_image
    if not cv2.imwrite(str(output), page):
        raise SystemExit(f"Failed to write {output}")

    metadata = {
        "image": output.name,
        "page": "A4 portrait",
        "dpi": args.dpi,
        "squares_x": args.squares_x,
        "squares_y": args.squares_y,
        "square_length_mm": args.square_mm,
        "marker_length_mm": args.marker_mm,
        "board_width_mm": args.squares_x * args.square_mm,
        "board_height_mm": args.squares_y * args.square_mm,
        "dictionary": args.dictionary,
        "print_instruction": "Print at 100% / actual size; disable fit-to-page and measure a square.",
    }
    output.with_suffix(".json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(output)
    print(output.with_suffix(".json"))


if __name__ == "__main__":
    main()
