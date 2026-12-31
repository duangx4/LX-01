"""LX01 Pi task planning, wrist-camera inspection and chassis transport."""
import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import sys

from . import __version__
from .task_plan import competition_task


def image_source(parser):
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path, help="saved camera image")
    source.add_argument("--camera", type=int, help="OpenCV camera device index")


def read_frame(args):
    import cv2
    if args.image is not None:
        image = cv2.imread(str(args.image))
        if image is None:
            raise ValueError(f"could not read image {args.image}")
        return image
    device = cv2.VideoCapture(args.camera)
    try:
        ok, image = device.read()
        if not ok or image is None:
            raise OSError(f"no frame from camera {args.camera}")
        return image
    finally:
        device.release()


def main(argv=None):
    parser = argparse.ArgumentParser(prog="lx01-pi", description=__doc__)
    parser.add_argument('--version', action='version', version=f'%(prog)s {__version__}')
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser('self-test', help='test seven Pi commands and RX faults in memory, without hardware')
    verify = commands.add_parser('verify-bundle', help='compare both archives and the running Pi modules')
    verify.add_argument('directory', type=Path, help='directory containing the two ZIP files and SHA256.json')
    verify.add_argument('--manifest-sha256', help='expected SHA256.json digest from the acceptance record')
    verify.add_argument('--readback-bin', type=Path,
                        help='compare a saved raw Flash export from 0x08000000; requires the digest')
    plan = commands.add_parser("plan", help="parse a competition four-group task")
    plan.add_argument("task")
    qr = commands.add_parser("qr", help="read one competition task QR image")
    image_source(qr)
    qr.add_argument("--display-png", type=Path, help="save the confirmed task and initial field counts as a display frame")
    detect = commands.add_parser("detect", help="locate a material by colour in one BGR image")
    image_source(detect)
    detect.add_argument("--code", required=True, type=int, choices=range(1, 7))
    drive = commands.add_parser("drive", help="send a timed body velocity to a capture or F405 UART")
    target = drive.add_mutually_exclusive_group(required=True)
    target.add_argument("--capture", type=Path, help="create a raw UART byte capture")
    target.add_argument("--uart", help="send to physical F405 USART2 at 115200 8N1")
    drive.add_argument("--vx-mm-s", type=int, required=True)
    drive.add_argument("--vy-mm-s", type=int, required=True)
    drive.add_argument("--wz-mrad-s", type=int, required=True)
    drive.add_argument("--duration-ms", type=int, required=True)
    wheels = commands.add_parser("wheels", help="read measured wheel positions and odometry increments")
    feedback = wheels.add_mutually_exclusive_group(required=True)
    feedback.add_argument("--capture", type=Path, help="raw F405 output file")
    feedback.add_argument("--uart", help="F405 USART2 TX serial device")
    wheels.add_argument("--duration-ms", type=int, default=1000, help="live observation duration")
    check = commands.add_parser('check-link', help='observe F405 wheel feedback without transmitting')
    source = check.add_mutually_exclusive_group(required=True)
    source.add_argument('--uart', help='read-only observation of F405 USART2 TX')
    source.add_argument('--replay', type=Path, help='recheck a complete check-link CSV without hardware')
    check.add_argument('--record', type=Path, help='new CSV for a live observation')
    check.add_argument('--duration-ms', type=int, help='live observation duration, default 10000')
    check.add_argument('--max-span-counts', type=int,
                       help='also reject any wheel count range above this explicit limit')
    args = parser.parse_args(argv)
    try:
        if args.command == "plan":
            result = competition_task(args.task)
        elif args.command == 'self-test':
            from .self_test import self_test
            result = self_test()
        elif args.command == 'verify-bundle':
            from .bundle import verify_bundle
            result = verify_bundle(args.directory, args.manifest_sha256, readback_bin=args.readback_bin)
        elif args.command == 'check-link':
            from .link_check import check_duration, check_span_limit, observe, replay
            check_span_limit(args.max_span_counts)
            if args.replay is not None:
                if args.record is not None or args.duration_ms is not None:
                    raise ValueError('--record and --duration-ms require --uart')
                with args.replay.open(encoding='utf-8-sig', newline='') as source:
                    result = replay(source, max_span_counts=args.max_span_counts)
            else:
                duration = 10000 if args.duration_ms is None else args.duration_ms
                check_duration(duration)
                import serial
                output = (args.record.open('x', encoding='utf-8', newline='')
                          if args.record is not None else nullcontext())
                with output as record, serial.Serial(args.uart, 115200, timeout=0, exclusive=True) as stream:
                    result = observe(stream, duration, record, max_span_counts=args.max_span_counts)
            print(json.dumps(result, allow_nan=False))
            return 0 if result['ok'] else 1
        elif args.command == "wheels":
            from .wheel_feedback import read_reports, body_increment, NODES
            if args.duration_ms <= 0:
                raise ValueError("duration_ms must be positive")
            if args.capture is not None:
                stream = args.capture.open("rb")
            else:
                import serial
                stream = serial.Serial(args.uart, 115200, timeout=.02, exclusive=True)
                stream.reset_input_buffer()
            previous = None
            with stream:
                for report in read_reports(stream, live=args.uart is not None,
                                           duration_s=args.duration_ms / 1000):
                    print(json.dumps({"sequence": report.sequence, "stm_ms": report.time_ms,
                                      "nodes": NODES, "counts": report.counts,
                                      "ages_ms": report.ages_ms,
                                      "body_delta_m_m_rad": body_increment(
                                          previous, report, report.received_ms)}), flush=True)
                    previous = report
            if previous is None:
                print(json.dumps({"available": False, "reason": "no_valid_wheel_reports"}))
                return 1
            if args.uart is not None:
                import time
                if all(c is None for c in previous.fresh_counts(int(time.monotonic()*1000))):
                    print(json.dumps({"available": False, "reason": "no_recent_wheel_positions"}))
                    return 1
            return 0
        elif args.command == "drive":
            from .bridge_wire import encode_motion
            from .drive import DriveLink
            velocity = args.vx_mm_s, args.vy_mm_s, args.wz_mrad_s
            encode_motion(0, 0, *velocity)
            if args.duration_ms <= 0:
                raise ValueError("duration_ms must be positive")
            if args.capture is not None:
                stream = args.capture.open("xb")
            else:
                import serial
                stream = serial.Serial(args.uart, 115200, timeout=0, write_timeout=0.02,
                                       exclusive=True)
            with stream, DriveLink(stream, capture=args.capture is not None) as link:
                count = link.drive_for(velocity, args.duration_ms)
            result = {"motion_frames_written": count, "stop_written": True}
        else:
            from .vision import decode_task, detect_blocks
            image = read_frame(args)
            if args.command == "qr":
                result = decode_task(image, quarter_turn=True)
                if result is None or result["format"] != "competition-four-group":
                    print(json.dumps({"found": False}))
                    return 1
                if args.display_png is not None:
                    if args.display_png.suffix.lower() != ".png":
                        raise ValueError("--display-png requires a PNG path")
                    import cv2
                    from .task_display import render_task
                    if not cv2.imwrite(str(args.display_png), render_task(result["text"])):
                        raise OSError("could not save task display frame")
            else:
                result = {"detections": detect_blocks(image, args.code)}
        print(json.dumps(result, allow_nan=False))
        return 0
    except (OSError, ValueError, ImportError) as exc:
        print(f"lx01-pi: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
