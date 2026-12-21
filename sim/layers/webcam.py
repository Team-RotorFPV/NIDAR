"""A Gazebo camera as a video address that OpenCV opens like a camera."""

import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node


class Webcam:
    def __init__(self, topic: str, port: int, size: tuple[int, int], host: str = "127.0.0.1"):
        self._size = size
        self._new, self._jpeg, self._count = threading.Condition(), b"", 0
        self._node = Node()
        if not self._node.subscribe(Image, topic, self._from_gazebo):
            raise RuntimeError(f"Cannot listen to {topic}")
        webcam = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                webcam._stream(self.wfile)

            def log_message(self, *args):
                pass

        self._server = ThreadingHTTPServer((host, port), Handler)
        self._server.daemon_threads = True
        threading.Thread(target=self._server.serve_forever, daemon=True).start()

    def _from_gazebo(self, image) -> None:
        pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
        # Render at half resolution, restore the calibrated pixel coordinates before encoding.
        bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        jpeg = cv2.imencode(".jpg", cv2.resize(bgr, self._size), [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
        with self._new:
            self._jpeg, self._count = jpeg, self._count + 1
            self._new.notify_all()

    def _stream(self, out) -> None:
        """Always the newest image. Images that a slow program misses are skipped, as on a real camera."""
        seen = 0
        try:
            while True:
                with self._new:
                    self._new.wait_for(lambda: self._count > seen)
                    jpeg, seen = self._jpeg, self._count
                out.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg) + jpeg + b"\r\n")
        except OSError:
            pass  # the program closed the camera
