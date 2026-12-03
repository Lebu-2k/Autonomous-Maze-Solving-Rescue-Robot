#!/usr/bin/env python3
"""
train_yolo.py - fine-tune YOLOv8 on the 5-level victim severity dataset.
========================================================================

    python train_yolo.py                                    # sensible defaults
    python train_yolo.py --epochs 100 --model yolov8s.pt
    python train_yolo.py --export openvino                  # fast CPU inference

Reads the data.yaml that auto_annotate.py generated, runs a preflight check on
the dataset, trains, validates, prints per-class results, and optionally exports
a laptop-friendly inference model.

WHY THE AUGMENTATION SETTINGS BELOW ARE NOT THE DEFAULTS
--------------------------------------------------------
This dataset classifies POSTURE. Orientation is not a nuisance here, it IS the
label - rotate a "standing" victim 90 degrees and you have drawn a picture of a
"lying down" victim and kept the wrong label on it. So:

  * degrees=0.0   - no rotation. Non-negotiable. Rotation augmentation would
                    actively teach the model that level 1 and level 4 look the
                    same, which is the exact distinction the whole project rests
                    on.
  * flipud=0.0    - no vertical flip, same reason (an upside-down standing
                    person is not a thing the camera will ever see).
  * fliplr=0.5    - horizontal flip is fine and useful. A victim lying with
                    their head to the left is still lying down.
  * hsv_v raised  - the ESP32-CAM has a small sensor, no real exposure control,
                    and will be looking at scenes lit by whatever is left after
                    a disaster. Training across a wider brightness range is the
                    cheapest robustness you can buy.

A NOTE ON TRAINING ON AN INTEL LAPTOP
-------------------------------------
There is no CUDA GPU here, so training runs on CPU and 50 epochs at 640px will
take hours, not minutes. Two things actually help:
  * --imgsz 416 roughly halves the time and costs little accuracy at the
    distances an ESP32-CAM works at anyway.
  * Train once, then --export openvino. OpenVINO is Intel's own runtime and
    typically gives 2-3x the CPU inference speed of plain PyTorch on exactly
    this kind of hardware, which is what you want for the live stream.
"""

from __future__ import annotations

import argparse
import sys
from collections import Counter
from pathlib import Path

DEFAULT_DATA = Path("yolo_dataset/data.yaml")


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Train YOLOv8 on the victim severity dataset.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--data", type=Path, default=DEFAULT_DATA,
                   help="data.yaml produced by auto_annotate.py")
    p.add_argument("--model", default="yolov8n.pt",
                   help="Starting weights. yolov8n is the right call for live "
                        "laptop inference; yolov8s if accuracy matters more "
                        "than frame rate.")
    p.add_argument("--epochs", type=int, default=50)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--batch", type=int, default=16,
                   help="Lower this to 8 or 4 if you run out of memory.")
    p.add_argument("--device", default=None,
                   help="'cpu', '0', 'mps'. Default: CUDA if present, else CPU.")
    p.add_argument("--workers", type=int, default=4, help="Dataloader workers.")
    p.add_argument("--project", default="runs/triage", help="Where runs are saved.")
    p.add_argument("--name", default="yolov8n_severity", help="Run name.")
    p.add_argument("--patience", type=int, default=15,
                   help="Early-stopping patience in epochs. 0 disables it.")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--resume", action="store_true",
                   help="Resume the last interrupted run of the same name.")
    p.add_argument("--export", choices=["none", "onnx", "openvino"], default="none",
                   help="Export the best weights after training. 'openvino' is "
                        "the one you want for an Intel laptop.")
    p.add_argument("--force", action="store_true",
                   help="Train even if the preflight check finds problems.")
    return p.parse_args(argv)


# ==========================================================================
# Preflight - catch the dataset problems that otherwise show up as a model
# that trains happily for three hours and then predicts one class forever.
# ==========================================================================
def preflight(data_yaml: Path) -> bool:
    """Returns True if the dataset looks trainable. Prints everything it finds."""
    import yaml

    if not data_yaml.is_file():
        print(f"[fail] {data_yaml} not found. Run auto_annotate.py first.")
        return False

    cfg = yaml.safe_load(data_yaml.read_text())
    root = Path(cfg.get("path", data_yaml.parent))
    if not root.is_absolute():
        root = (data_yaml.parent / root).resolve()
    names = cfg.get("names", {})
    nc = int(cfg.get("nc", len(names)))

    print(f"Dataset: {root}")
    print(f"Classes: {nc}")

    ok = True
    for split_key in ("train", "val"):
        rel = cfg.get(split_key)
        if rel is None:
            print(f"[fail] data.yaml has no '{split_key}' entry")
            ok = False
            continue

        img_dir = root / rel
        lbl_dir = Path(str(img_dir).replace("/images/", "/labels/"))
        if not img_dir.is_dir():
            print(f"[fail] {split_key}: {img_dir} does not exist")
            ok = False
            continue

        images = [p for p in img_dir.iterdir()
                  if p.is_file() and p.suffix.lower() in
                  {".jpg", ".jpeg", ".png", ".bmp", ".webp"}]
        labels = list(lbl_dir.glob("*.txt")) if lbl_dir.is_dir() else []

        # Count instances per class, and flag any label file that references a
        # class ID outside the declared range - ultralytics fails on those with
        # a message that does not name the offending file.
        instances: Counter = Counter()
        empty_labels = 0
        bad_files: list[str] = []
        for lbl in labels:
            rows = [r for r in lbl.read_text().splitlines() if r.strip()]
            if not rows:
                empty_labels += 1
            for row in rows:
                parts = row.split()
                try:
                    cid = int(parts[0])
                    coords = [float(v) for v in parts[1:]]
                except (ValueError, IndexError):
                    bad_files.append(f"{lbl.name}: unparseable row '{row}'")
                    continue
                if len(coords) != 4:
                    bad_files.append(f"{lbl.name}: expected 4 coords, got {len(coords)}")
                elif not all(0.0 <= v <= 1.0 for v in coords):
                    bad_files.append(f"{lbl.name}: coordinates outside 0-1")
                elif not 0 <= cid < nc:
                    bad_files.append(f"{lbl.name}: class {cid} outside 0..{nc - 1}")
                else:
                    instances[cid] += 1

        unpaired = {p.stem for p in images} ^ {p.stem for p in labels}

        print(f"\n  {split_key}: {len(images)} images, {len(labels)} label files")
        for cid in range(nc):
            label = names.get(cid, names[cid] if isinstance(names, list) else f"class{cid}")
            print(f"    class {cid} {str(label):<26} {instances[cid]:5d} instances")

        if not images:
            print(f"  [fail] {split_key} split is empty")
            ok = False
        if unpaired:
            preview = ", ".join(sorted(unpaired)[:5])
            print(f"  [fail] {len(unpaired)} image/label file(s) unpaired: {preview}")
            ok = False
        if bad_files:
            print(f"  [fail] {len(bad_files)} malformed label row(s):")
            for msg in bad_files[:5]:
                print(f"      {msg}")
            ok = False
        if empty_labels:
            print(f"  [note] {empty_labels} empty label file(s) - these train as "
                  f"background images, which is fine in moderation")

        if split_key == "train":
            present = [c for c in range(nc) if instances[c]]
            missing = [c for c in range(nc) if not instances[c]]
            if missing:
                readable = ", ".join(str(c) for c in missing)
                print(f"  [note] no training instances for class(es) {readable}. "
                      f"The model can never predict them.")
                if 4 in missing:
                    print(f"         Class 4 (level 5) is expected to be missing - "
                          f"it is raised at runtime by the\n         stillness timer, "
                          f"not predicted from a single frame.")
            if present:
                counts = [instances[c] for c in present]
                if max(counts) > 5 * min(counts):
                    print(f"  [warn] class imbalance {min(counts)}:{max(counts)}. "
                          f"Expect the model to over-predict\n         the majority "
                          f"class. Consider collecting more of the rare ones.")
                if sum(counts) < 100:
                    print(f"  [warn] only {sum(counts)} training instances. This will "
                          f"overfit almost immediately;\n         treat any accuracy "
                          f"number you get as meaningless until you have a few\n"
                          f"         hundred per class.")
    return ok


def pick_device(requested: str | None) -> str:
    if requested:
        return requested
    try:
        import torch
        if torch.cuda.is_available():
            return "0"
    except ImportError:
        pass
    return "cpu"


def print_metrics(metrics, names) -> None:
    """Print overall and per-class validation results, defensively."""
    box = getattr(metrics, "box", None)
    if box is None:
        print("  (no box metrics returned)")
        return

    print(f"\n  mAP50-95 : {float(box.map):.4f}")
    print(f"  mAP50    : {float(box.map50):.4f}")
    try:
        print(f"  precision: {float(box.mp):.4f}")
        print(f"  recall   : {float(box.mr):.4f}")
    except Exception:
        pass

    print("\n  per class:")
    try:
        # ap_class_index lists only the classes that actually appeared in val,
        # which is what we want - a class with no val images would otherwise
        # print a meaningless 0.0 and look like a training failure.
        indices = list(getattr(box, "ap_class_index", []))
        if indices:
            for row, cid in enumerate(indices):
                label = names.get(int(cid), f"class{cid}") if isinstance(names, dict) \
                    else names[int(cid)]
                print(f"    class {int(cid)} {str(label):<26} "
                      f"mAP50={float(box.ap50[row]):.4f}  "
                      f"mAP50-95={float(box.ap[row]):.4f}")
        else:
            for cid, value in enumerate(box.maps):
                label = names.get(cid, f"class{cid}") if isinstance(names, dict) else names[cid]
                print(f"    class {cid} {str(label):<26} mAP50-95={float(value):.4f}")
    except Exception as exc:
        print(f"    (per-class breakdown unavailable: {exc})")


def main(argv=None) -> int:
    args = parse_args(argv)

    print("=" * 68)
    print("PREFLIGHT")
    print("=" * 68)
    healthy = preflight(args.data)
    if not healthy and not args.force:
        print("\nPreflight failed. Fix the problems above, or pass --force to "
              "train anyway.")
        return 1
    if not healthy:
        print("\n[--force] Training despite preflight failures.")

    try:
        from ultralytics import YOLO
    except ImportError:
        print("ultralytics is not installed. Run: pip install -r requirements.txt")
        return 1

    device = pick_device(args.device)
    print("\n" + "=" * 68)
    print(f"TRAINING  {args.model} -> {args.epochs} epochs @ {args.imgsz}px, "
          f"batch {args.batch}, device {device}")
    print("=" * 68)
    if device == "cpu":
        print("No CUDA GPU detected - training on CPU. Expect hours, not minutes.\n"
              "Consider --imgsz 416 to speed it up, and --export openvino "
              "afterwards for\nfast inference on the Intel laptop.\n")

    try:
        model = YOLO(args.model)
    except Exception as exc:
        print(f"Could not load '{args.model}': {exc}")
        print("If this is a download failure, fetch the weights once elsewhere "
              "and pass a local path.")
        return 1

    # Resolve the project dir to an absolute path. Ultralytics interprets a
    # RELATIVE project path against its own configured runs_dir, so "runs/triage"
    # quietly becomes "runs/detect/runs/triage". Absolute keeps it where asked.
    project_dir = Path(args.project).resolve()

    try:
        model.train(
            data=str(args.data.resolve()),
            epochs=args.epochs,
            imgsz=args.imgsz,
            batch=args.batch,
            device=device,
            workers=args.workers,
            project=str(project_dir),
            name=args.name,
            patience=args.patience,
            seed=args.seed,
            resume=args.resume,
            pretrained=True,
            deterministic=True,
            val=True,
            plots=True,
            # --- posture-safe augmentation, see the module docstring ---
            degrees=0.0,    # never rotate: rotation destroys the posture label
            flipud=0.0,     # never flip vertically, same reason
            fliplr=0.5,     # horizontal flip is safe and useful
            hsv_v=0.5,      # wide brightness range for an uncontrolled camera
            hsv_s=0.7,
            hsv_h=0.015,
            scale=0.5,      # victims appear at very different distances
            translate=0.1,
            mosaic=1.0,
            close_mosaic=10,  # last 10 epochs without mosaic, for clean boxes
        )
    except KeyboardInterrupt:
        print("\nInterrupted. Re-run with --resume to continue from the last "
              "checkpoint.")
        return 130
    except Exception as exc:
        print(f"\nTraining failed: {exc}")
        return 1

    # ---- where did the weights land? ------------------------------------
    trainer = getattr(model, "trainer", None)
    save_dir = Path(getattr(trainer, "save_dir", project_dir / args.name))
    best = Path(getattr(trainer, "best", save_dir / "weights" / "best.pt"))

    print("\n" + "=" * 68)
    print("VALIDATION (best weights)")
    print("=" * 68)
    try:
        metrics = model.val(data=str(args.data.resolve()), imgsz=args.imgsz,
                            device=device, verbose=False)
        import yaml
        names = yaml.safe_load(args.data.read_text()).get("names", {})
        print_metrics(metrics, names)
    except Exception as exc:
        print(f"  Validation pass failed: {exc}")

    # ---- optional export -------------------------------------------------
    exported = None
    if args.export != "none":
        print("\n" + "=" * 68)
        print(f"EXPORT -> {args.export}")
        print("=" * 68)
        try:
            exported = model.export(format=args.export, imgsz=args.imgsz)
            print(f"  exported: {exported}")
        except Exception as exc:
            print(f"  Export failed: {exc}")
            print("  Not fatal - the .pt weights are still usable, just slower.")

    print("\n" + "=" * 68)
    print("DONE")
    print("=" * 68)
    print(f"  run dir : {save_dir}")
    print(f"  weights : {best}")
    print(f"  curves  : {save_dir / 'results.png'}")
    print(f"  confusion matrix: {save_dir / 'confusion_matrix_normalized.png'}")
    print("\n  Look at the confusion matrix before you trust anything. Levels 3 "
          "and 4 ('lying\n  and moving' vs 'lying still') are genuinely "
          "indistinguishable in a single frame,\n  so confusion between exactly "
          "those two is expected and is what the stillness\n  timer in "
          "triage_inference_server.py exists to resolve. Confusion between "
          "level 1\n  and level 4 is a real problem and means something is wrong.")
    print(f"\n  next: python triage_inference_server.py --model {exported or best} "
          f"--source http://<ESP32-IP>/stream")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
