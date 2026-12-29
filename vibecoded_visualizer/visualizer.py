"""Stream the Pico's LED frames to a local browser."""

import argparse
from http import HTTPStatus
from pathlib import Path
from threading import Condition, Thread

import serial
from serial.tools import list_ports
from websockets.exceptions import ConnectionClosed
from websockets.protocol import State
from websockets.sync.server import serve


FRAME_SIZE = 60 * 8 * 4
HEADER = b"\x55\xee\xaa" + FRAME_SIZE.to_bytes(2, "big")
HOST = "127.0.0.1"


def read_frames(port):
    buffer = bytearray()
    while True:
        # Block for the first byte only, then drain what's already available.
        buffer.extend(port.read(max(1, port.in_waiting)))
        latest = None
        while True:
            start = buffer.find(HEADER)
            if start < 0:
                # A partial header may straddle two reads.
                del buffer[: -(len(HEADER) - 1)]
                break
            end = start + len(HEADER) + FRAME_SIZE
            if end > len(buffer):
                del buffer[:start]
                break
            latest = bytes(buffer[start + len(HEADER) : end])
            del buffer[:end]
        if latest is not None:
            yield latest


class Ring:
    def __init__(self):
        self.page = Path(__file__).with_name("index.html").read_text(encoding="utf-8")
        self.updated = Condition()
        self.frame = None

    def request(self, connection, request):
        if request.path == "/frames":
            return None  # Continue the WebSocket handshake.
        if request.path != "/":
            return connection.respond(HTTPStatus.NOT_FOUND, "")
        response = connection.respond(HTTPStatus.OK, self.page)
        response.headers["Content-Type"] = "text/html; charset=utf-8"
        response.headers["Cache-Control"] = "no-store"
        return response

    def publish(self, frame):
        with self.updated:
            self.frame = frame
            self.updated.notify_all()

    def stream(self, connection):
        # Each viewer picks up the newest frame, even if its last send stalled.
        previous = None
        try:
            while connection.state is State.OPEN:
                with self.updated:
                    if self.frame is previous:
                        self.updated.wait(timeout=1)
                        continue
                    previous = self.frame
                connection.send(previous)
        except ConnectionClosed:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="Serial device, e.g. COM3 or /dev/ttyACM0")
    parser.add_argument("--list-ports", action="store_true", help="List serial devices and exit")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--http-port", type=int, default=8000)
    args = parser.parse_args()
    if args.list_ports:
        for device in sorted(list_ports.comports()):
            print(device)
        return
    if not args.port:
        parser.error("Specify a serial port. Use --list-ports to see available devices.")

    ring = Ring()
    url = f"http://{HOST}:{args.http_port}"
    with serial.Serial(args.port, args.baud, timeout=0.1) as port, serve(
        ring.stream,
        HOST,
        args.http_port,
        process_request=ring.request,
        origins=[url, f"http://localhost:{args.http_port}"],
        compression=None,
    ) as server:
        Thread(target=server.serve_forever, daemon=True).start()
        print(f"Open {url} in your browser. Press Ctrl+C to stop.", flush=True)
        for frame in read_frames(port):
            ring.publish(frame)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, serial.SerialException, ValueError) as error:
        raise SystemExit(str(error)) from error
