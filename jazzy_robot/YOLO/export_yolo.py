#!/usr/bin/env python3
"""
Script to export YOLO model.
"""
from pathlib import Path

import torch
from ultralytics import YOLO


def main():
    folder = Path(__file__).resolve().parent
    weights = folder / "yolo11n.pt" # Path to YOLO weights.

    if not weights.is_file(): 
        raise SystemExit(f"Missing weights file: {weights}")

    exported = Path(
        YOLO(str(weights)).export(
            format="torchscript",
            imgsz=640,
            device="cpu",
            nms=False,
        )
    )

    # Show each file's size.
    for path in (weights, exported):
        size_mib = path.stat().st_size / (1024**2)
        print(f"{path.name:24} {size_mib:.1f} MiB")

    # Load the export on device, then check output shape to verify the export.
    model = torch.jit.load(str(exported), map_location="cpu")
    with torch.inference_mode():
        output = model(torch.zeros(1, 3, 640, 640)) # Dummy inference to check output shape.

    shape = tuple(output.shape)
    print(f"TorchScript output shape: {shape}")
    if shape != (1, 84, 8400): # Expected output shape.
        raise SystemExit("Unexpected output shape for the C++ YOLO detector.")


if __name__ == "__main__":
    main()