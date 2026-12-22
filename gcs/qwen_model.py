"""The laptop's picture check with Qwen, a vision language model run locally by Ollama.

It takes the place of the bigger YOLO model and answers one question: is there a person at the reported spot
in this picture. Ollama has to run on this laptop with the model pulled
(`ollama pull qwen3.6:35b-a3b`); nothing goes to the internet.
"""

from __future__ import annotations

import base64
import json
import os
import urllib.error
import urllib.request
from typing import Any, Callable

OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://127.0.0.1:11434").rstrip("/")
LOAD_S = 900.0  # the first answer loads the whole model into memory
ANSWER_S = 15.0

TARGET_PROMPT = (
    "Look at the object in the center. Is there a person wearing a "
    "clearly visible shirt and pants, with a distinct head, torso, arms and legs? Require identifiable clothing. "
    "An irregular dark shape without clear clothing is not a person. "
    "A small quadcopter with four arms or propellers on a landing pad is not a person. "
    "Ignore vegetation, shadows, traffic cones and aircraft. Reply only person or other."
)

Post = Callable[[str, dict[str, Any], float], dict[str, Any]]


def post(url: str, body: dict[str, Any], timeout: float) -> dict[str, Any]:
    request = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=timeout) as reply:
        return json.load(reply)


def get(url: str, timeout: float) -> dict[str, Any]:
    with urllib.request.urlopen(url, timeout=timeout) as reply:
        return json.load(reply)


class QwenModel:
    """Classifies the reported spot as person or other: {"person": bool, "confidence": None, "label": str}."""

    def __init__(self, name: str, url: str = OLLAMA_URL, send: Post = post, fetch: Callable[..., Any] = get):
        self.name, self._url, self._send = name, url, send
        try:
            pulled = [m["name"] for m in fetch(f"{url}/api/tags", 10)["models"]]
        except (OSError, urllib.error.URLError) as problem:
            raise RuntimeError(f"Ollama does not answer at {url}: start Ollama on this laptop") from problem
        if name not in pulled:
            raise RuntimeError(f"Ollama has no model {name}: run `ollama pull {name}`")
        # Load it now, so "Picture model ready" means the first real picture is answered quickly
        import cv2
        import numpy as np

        self._ask(cv2.imencode(".jpg", np.full((8, 8, 3), 128, np.uint8))[1].tobytes(), LOAD_S, TARGET_PROMPT)

    def _ask(self, jpeg: bytes, timeout: float, prompt: str) -> str:
        body = {
            "model": self.name, "stream": False, "think": False, "keep_alive": -1, "options": {"temperature": 0, "num_ctx": 4096},
            "messages": [{"role": "user", "content": prompt, "images": [base64.b64encode(jpeg).decode()]}],
        }
        return self._send(f"{self._url}/api/chat", body, timeout)["message"]["content"]

    def check_target(self, image: Any, px: int, py: int, min_confidence: float) -> dict[str, Any]:
        """Classify the reported spot. A categorical answer has no numerical confidence."""
        height, width = image.shape[:2]
        x, y = round(px), round(py)
        if not (0 <= x < width and 0 <= y < height):
            raise ValueError("Reported location outside the photograph")
        # A plant can look like a person in one crop, so it has to look like one in all three
        for shift in (0, -16, 16):
            label = self._look(image, min(max(x + shift, 0), width - 1), y)
            if label != "person":
                break
        return {"person": label == "person", "confidence": None, "label": label}

    def _look(self, image: Any, x: int, y: int) -> str:
        import cv2

        height, width = image.shape[:2]
        # Keep the same point at the centre even for detections against a frame edge.
        radius = 96
        crop = image[max(0, y-radius):y+radius, max(0, x-radius):x+radius]
        crop = cv2.copyMakeBorder(crop, max(0, radius-y), max(0, y+radius-height),
                                  max(0, radius-x), max(0, x+radius-width), cv2.BORDER_CONSTANT)
        ok, jpeg = cv2.imencode(".jpg", cv2.resize(crop, (288, 288)))
        if not ok:
            raise ValueError("Cannot encode the reported location")
        label = self._ask(jpeg.tobytes(), ANSWER_S, TARGET_PROMPT).strip().lower()
        if label not in {"person", "other"}:
            raise ValueError(f"Unrecognized target classification: {label[:80]!r}")
        return label
