import base64

import cv2
import numpy as np
import pytest

from gcs.qwen_model import ANSWER_S, LOAD_S, QwenModel, TARGET_PROMPT


def test_qwen_verifies_only_the_reported_spot_even_at_the_image_edge():
    requests = []
    replies = iter(["ready", "person", "person", "person", "other", "person", "other", "probably a person"])

    def send(url, body, timeout):
        requests.append((body, timeout))
        return {"message": {"content": next(replies)}}

    name = "qwen3.5:4b"
    model = QwenModel(name, send=send, fetch=lambda *_: {"models": [{"name": name}]})
    assert len(requests) == 1  # warmed up before the first real picture
    assert requests[0][1] == LOAD_S and requests[0][0]["messages"][0]["content"] == TARGET_PROMPT
    assert requests[0][0]["messages"][0]["images"] and requests[0][0]["options"]["temperature"] == 0
    frame = np.zeros((720, 1280, 3), np.uint8)
    frame[:12, :12] = 255
    frame[:, 320:] = 255
    assert ANSWER_S == 15.0
    assert model.check_target(frame, 5, 5, 0.25)["person"]
    assert len(requests) == 4  # three crops, a few pixels apart
    body, timeout = requests[1]
    question = body["messages"][0]
    assert timeout == 15.0
    assert body["model"] == name and body["options"]["temperature"] == 0
    assert question["content"] == TARGET_PROMPT
    crop = cv2.imdecode(np.frombuffer(base64.b64decode(question["images"][0]), np.uint8), 0)
    assert crop.shape == (288, 288)
    assert crop[144, 144] > 240 and crop[:, 180:].max() < 10
    assert not model.check_target(frame, 5, 5, 0.25)["person"] and len(requests) == 5
    assert not model.check_target(frame, 5, 5, 0.25)["person"] and len(requests) == 7  # one crop without a person is enough
    with pytest.raises(ValueError, match="classification"):
        model.check_target(frame, 5, 5, 0.25)
    with pytest.raises(ValueError, match="outside"):
        model.check_target(frame, 1280, 0, 0.25)
    with pytest.raises(RuntimeError, match="ollama pull"):
        QwenModel(name, send=send, fetch=lambda *_: {"models": []})

    def no_ollama(url, timeout):
        raise OSError("refused")

    with pytest.raises(RuntimeError, match="start Ollama"):
        QwenModel(name, send=send, fetch=no_ollama)
