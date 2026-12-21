"""The laptop's picture check with Qwen, a vision language model run locally by Ollama.

It takes the place of the bigger YOLO model and answers the same way: is there a person in this picture,
and how sure. It also gives a box for each person. Ollama has to run on this laptop with the model pulled
(`ollama pull qwen3.6:35b-a3b`); nothing goes to the internet.
"""

from __future__ import annotations

import base64
import json
import os
import re
import urllib.error
import urllib.request
from typing import Any, Callable

OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://127.0.0.1:11434").rstrip("/")
LOAD_S = 900.0  # the first answer loads the whole model into memory
ANSWER_S = 15.0

PROMPT = (
    "This photo was taken straight down from a drone about 30 m above a field, during a search and rescue mission. "
    "Is there a human being anywhere in it: a real person or a human-shaped rescue dummy, standing, sitting or lying? "
    "Bushes, shrubs, rocks, shadows, drones, chairs, boxes, cones and other objects are not people. "
    'Reply with JSON only, exactly in this form: {"person": true, "confidence": 0.9, "boxes": [[x1, y1, x2, y2]]}. '
    "confidence is how sure you are that a person is there, from 0 to 1. Give one box per person. "
    'If there is nobody, reply {"person": false, "confidence": 0.9, "boxes": []}.'
)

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


def read_answer(text: str, width: int, height: int) -> dict[str, Any]:
    """The model's reply to {person, confidence, boxes in pixels}. ValueError if it is not that, never "nobody"."""
    found = re.search(r"\{.*\}", text, re.DOTALL)
    try:
        answer = json.loads(found.group(0)) if found else None
    except json.JSONDecodeError:
        answer = None
    if not isinstance(answer, dict) or not isinstance(answer.get("person"), bool):
        raise ValueError(f"Qwen did not answer the question: {text[:200]!r}")
    confidence = answer.get("confidence")
    if not isinstance(confidence, (int, float)) or not 0 <= confidence <= 1:
        raise ValueError(f"Qwen gave no usable confidence: {text[:200]!r}")
    boxes = []
    for box in answer.get("boxes") or []:
        if isinstance(box, list) and len(box) == 4 and all(isinstance(v, (int, float)) for v in box):
            # Qwen gives positions from 0 to 1000 across the picture, whatever its size
            boxes.append([box[0] * width / 1000, box[1] * height / 1000, box[2] * width / 1000, box[3] * height / 1000])
    return {"person": answer["person"], "confidence": float(confidence), "boxes": boxes}


class QwenModel:
    """Answers like YOLO did: {"person": bool, "confidence": float}, plus "boxes" in pixels."""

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

        self._ask(cv2.imencode(".jpg", np.full((8, 8, 3), 128, np.uint8))[1].tobytes(), LOAD_S)

    def _ask(self, jpeg: bytes, timeout: float, prompt: str = PROMPT) -> str:
        body = {
            "model": self.name, "stream": False, "think": False, "keep_alive": -1, "options": {"temperature": 0, "num_ctx": 4096},
            "messages": [{"role": "user", "content": prompt, "images": [base64.b64encode(jpeg).decode()]}],
        }
        return self._send(f"{self._url}/api/chat", body, timeout)["message"]["content"]

    def check_target(self, image: Any, px: int, py: int, min_confidence: float) -> dict[str, Any]:
        """Classify the reported spot. A categorical answer has no numerical confidence."""
        import cv2

        height, width = image.shape[:2]
        x, y = round(px), round(py)
        if not (0 <= x < width and 0 <= y < height):
            raise ValueError("Reported location outside the photograph")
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
        return {"person": label == "person", "confidence": None, "label": label}

    def check(self, pixels: Any, min_confidence: float) -> dict[str, Any]:
        import cv2

        ok, jpeg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise ValueError("Cannot encode the picture")
        height, width = pixels.shape[:2]
        answer = read_answer(self._ask(jpeg.tobytes(), ANSWER_S), width, height)
        person = answer["person"] and answer["confidence"] >= min_confidence
        return {"person": person, "confidence": answer["confidence"] if person else 0.0, "boxes": answer["boxes"]}
