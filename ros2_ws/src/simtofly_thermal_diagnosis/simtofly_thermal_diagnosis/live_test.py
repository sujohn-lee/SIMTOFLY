"""Command-line smoke test for continuous TC001 raw capture and decoding."""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np

from .camera.frame_buffer import FrameBuffer
from .camera.tc001_capture import Tc001Capture
from .camera.tc001_decoder import Tc001Decoder


def build_parser():
    parser = argparse.ArgumentParser(
        description="Capture and decode live TC001 640x1024 YUYV frames."
    )
    parser.add_argument("--device", default="/dev/video0")
    parser.add_argument("--frames", type=int, default=60,
                        help="Number of frames; use 0 for continuous capture.")
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--save-dir", default="~/tc001_live_output")
    parser.add_argument("--display", action="store_true",
                        help="Display visible and thermal previews (press q to quit).")
    parser.add_argument("--hotspot-threshold", type=float, default=28.0)
    return parser


def main():
    args = build_parser().parse_args()
    if args.frames < 0:
        raise SystemExit("--frames must be zero or a positive integer")
    output_dir = Path(args.save_dir).expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)

    decoder = Tc001Decoder()
    buffer = FrameBuffer(capacity=4)
    count = 0
    start = time.monotonic()
    previous_temperature = None
    last_decoded = None

    try:
        with Tc001Capture(device=args.device, fps=args.fps) as camera:
            print(f"Opened {args.device}; expecting 640x1024 YUYV at about {args.fps} FPS")
            while args.frames == 0 or count < args.frames:
                raw, timestamp = camera.read()
                decoded = decoder.decode(raw, frame_index=count, timestamp=timestamp)
                is_new = buffer.push(decoded, raw)
                count += 1
                last_decoded = decoded

                temperature = decoded.thermal_frame.temperature_c
                if previous_temperature is None:
                    changed_pixels = 0
                else:
                    changed_pixels = int(np.count_nonzero(temperature != previous_temperature))
                previous_temperature = temperature.copy()

                if count == 1 or count % 15 == 0:
                    elapsed = max(time.monotonic() - start, 1e-6)
                    print(
                        f"frame={count} id={decoded.thermal_frame.frame_id} "
                        f"new={is_new} changed_pixels={changed_pixels} "
                        f"temp[min/mean/max]={temperature.min():.2f}/"
                        f"{temperature.mean():.2f}/{temperature.max():.2f} C "
                        f"rate={count / elapsed:.2f} FPS"
                    )

                if args.display:
                    thermal_u8 = cv2.normalize(
                        temperature, None, 0, 255, cv2.NORM_MINMAX
                    ).astype(np.uint8)
                    thermal_color = cv2.applyColorMap(thermal_u8, cv2.COLORMAP_INFERNO)
                    cv2.imshow("TC001 visible", decoded.visible_bgr)
                    cv2.imshow("TC001 thermal (relative palette)", thermal_color)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
    except KeyboardInterrupt:
        print("\nCapture stopped by user.")
    finally:
        cv2.destroyAllWindows()

    if last_decoded is not None:
        np.save(output_dir / "temperature_latest.npy", last_decoded.thermal_frame.temperature_c)
        np.save(output_dir / "thermal_raw_latest.npy", last_decoded.thermal_raw)
        cv2.imwrite(str(output_dir / "visible_latest.png"), last_decoded.visible_bgr)
        print(f"Saved latest decoded frame to {output_dir}")
    stats = buffer.snapshot()
    print("Capture summary:", stats)
    if count:
        elapsed = max(time.monotonic() - start, 1e-6)
        print(f"Average host capture rate: {count / elapsed:.2f} FPS")


if __name__ == "__main__":
    main()
