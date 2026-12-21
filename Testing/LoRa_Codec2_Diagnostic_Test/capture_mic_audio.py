"""Receive MICPCM1 serial audio from the ESP32 and save a standard PCM WAV."""

import argparse
from array import array
from dataclasses import dataclass
import math
from pathlib import Path
import struct
import sys
import time
import wave
import zlib


MARKER = b"MICPCM1\n"
HEADER = struct.Struct("<IIIIQII")
MAX_PCM_BYTES = 2 * 1024 * 1024
DEVICE_ERRORS = (b"# Capture aborted", b"# Capture start failed", b"# ADC initialization failed", b"# Cannot allocate")
BOOT_STATUS = (b"# Boot reset_reason=", b"rst:", b"Brownout detector")


class CaptureError(Exception):
    """The stream timed out or violated the capture protocol."""


@dataclass(frozen=True)
class Capture:
    samples: int
    sample_rate: int
    duration_us: int
    adc_clips: int
    pcm_clips: int
    payload: bytes


def wait_for_marker(port, timeout):
    line = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        byte = port.read(1)
        if byte:
            line.extend(byte)
            if len(line) > 256:
                del line[0]
            if byte == b"\n":
                if line.endswith(MARKER):
                    return
                if line.startswith(DEVICE_ERRORS):
                    raise CaptureError(line.decode("ascii", errors="replace").strip())
                if line.startswith(BOOT_STATUS):
                    print(line.decode("ascii", errors="replace").strip(), flush=True)
                line.clear()
    raise CaptureError("Timed out waiting for MICPCM1. Check the port, mode and Button 1.")


def read_exact(port, length, timeout):
    data = bytearray()
    deadline = time.monotonic() + timeout
    while len(data) < length and time.monotonic() < deadline:
        data.extend(port.read(min(4096, length - len(data))))
    if len(data) != length:
        raise CaptureError(f"Incomplete transfer: received {len(data)} of {length} bytes.")
    return bytes(data)


def receive_capture(port, baud, wait_timeout):
    wait_for_marker(port, wait_timeout)
    raw_header = read_exact(port, HEADER.size, 5)
    count, rate, length, expected_crc, duration_us, adc_clips, pcm_clips = HEADER.unpack(raw_header)
    if count == 0 or length != count * 2 or length > MAX_PCM_BYTES:
        raise CaptureError(f"Invalid PCM length: {length} bytes for {count} samples.")
    if not 1000 <= rate <= 48000 or duration_us == 0:
        raise CaptureError(f"Invalid sample rate or capture duration: {rate} Hz, {duration_us} us.")

    # 8N1 USB serial sends ten bits for every byte, plus host scheduling overhead.
    payload = read_exact(port, length, 10 + length * 10 / baud)
    calculated_crc = zlib.crc32(payload)
    if calculated_crc != expected_crc:
        raise CaptureError(f"CRC32 mismatch: received {expected_crc:08X}, calculated {calculated_crc:08X}.")
    return Capture(count, rate, duration_us, adc_clips, pcm_clips, payload)


def save_wav(path, capture):
    with wave.open(str(path), "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(capture.sample_rate)
        wav.writeframes(capture.payload)


def show_statistics(capture):
    pcm = array("h")
    pcm.frombytes(capture.payload)
    if sys.byteorder != "little":
        pcm.byteswap()
    nominal_seconds = capture.samples / capture.sample_rate
    actual_seconds = capture.duration_us / 1_000_000
    mean = sum(pcm) / capture.samples
    rms = math.sqrt(sum(sample * sample for sample in pcm) / capture.samples)
    pcm_rails = sum(sample in (-32768, 32767) for sample in pcm)
    print(f"{capture.samples} samples, {capture.sample_rate} Hz WAV, {nominal_seconds:.3f} s")
    print(f"Measured capture {actual_seconds:.3f} s, effective PCM rate {capture.samples / actual_seconds:.2f} Hz")
    print(f"PCM min {min(pcm)}, max {max(pcm)}, RMS {rms:.2f}, DC offset {mean:.2f} counts")
    print(f"ADC rail hits {capture.adc_clips}, PCM saturations {capture.pcm_clips}, PCM rail hits {pcm_rails}")
    return pcm


def read_ready_status(port, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = port.readline(256).strip()
        if line == b"# Ready for Button 1" or line.endswith(b" | Ready"):
            return "ESP32 reported Ready after export."
        if line.startswith(BOOT_STATUS) or line.endswith(b" | Playback failed"):
            return line.decode("ascii", errors="replace")
    return "PCM received, but the ESP32 did not report Ready while the port was open."


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="ESP32 USB serial port, for example COM3")
    parser.add_argument("--baud", type=int, default=115200, help="Match SERIAL_BAUD in config.h")
    parser.add_argument("--wait-timeout", type=float, default=120, help="Seconds to wait for the ESP32 recording")
    parser.add_argument("--output", type=Path, default=Path("mic_capture.wav"), help="Output WAV filename")
    parser.add_argument("--no-plot", action="store_true", help="Save the WAV and print statistics")
    parser.add_argument("--captures", type=int, default=1, help="Record multiple WAVs without reopening the serial port")
    parser.add_argument("--check-ready", action="store_true", help="Check the ESP32 status after each WAV transfer")
    args = parser.parse_args()
    if args.baud <= 0 or not math.isfinite(args.wait_timeout) or args.wait_timeout <= 0 or args.captures < 1:
        parser.error("--baud, --wait-timeout and --captures must be positive")
    return args


def main():
    args = parse_args()
    try:
        import serial
    except ImportError:
        print("Install pyserial with python -m pip install pyserial.", file=sys.stderr)
        return 1

    try:
        port = serial.Serial(baudrate=args.baud, timeout=0.2)
        # ESP32 development boards can use DTR/RTS for automatic reset.
        port.dtr = port.rts = False
        port.port = args.port
        with port:
            print(f"Listening on {args.port} at {args.baud} baud. Wait for the board to settle, then press Button 1.",
                  flush=True)
            for index in range(1, args.captures + 1):
                if index > 1:
                    print(f"Press Button 1 for capture {index}/{args.captures} when the board is ready.", flush=True)
                capture = receive_capture(port, args.baud, args.wait_timeout)
                output = args.output
                if args.captures > 1:
                    output = output.with_name(f"{output.stem}_{index}{output.suffix}")
                save_wav(output, capture)
                pcm = show_statistics(capture)
                print(f"Saved {output.resolve()}")
                if args.check_ready:
                    print(read_ready_status(port))
    except (CaptureError, OSError, serial.SerialException) as error:
        print(f"Capture failed: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130

    if not args.no_plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("Install matplotlib with python -m pip install matplotlib to view the saved waveform.", file=sys.stderr)
            return 0
        times = [i / capture.sample_rate for i in range(capture.samples)]
        plt.plot(times, pcm, linewidth=0.7)
        plt.xlabel("Time (s)")
        plt.ylabel("Signed PCM counts")
        plt.title("MAX4466 microphone capture")
        plt.tight_layout()
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())

