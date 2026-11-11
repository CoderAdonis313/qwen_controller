import base64
import json

import cv2
from openai import OpenAI


MODEL = "Qwen/Qwen2.5-VL-3B-Instruct-AWQ"
API_URL = "http://127.0.0.1:8000/v1"
CAMERA_INDEX = 0


def encode_frame(frame):
    success, encoded = cv2.imencode(
        ".jpg",
        frame,
        [cv2.IMWRITE_JPEG_QUALITY, 90],
    )
    if not success:
        raise RuntimeError("Could not encode camera frame")

    return base64.b64encode(encoded).decode("utf-8")


def parse_detections(text):
    """Extract a JSON array even if Qwen adds Markdown fences."""
    start = text.find("[")
    end = text.rfind("]")

    if start == -1 or end == -1:
        raise ValueError(f"No JSON array found in response:\n{text}")

    detections = json.loads(text[start : end + 1])

    if not isinstance(detections, list):
        raise ValueError("Detection response is not a list")

    return detections


# def prompts(key):
#     match key:
#         case 'find_all':



def detect_objects(client, frame, targets):
    image_base64 = encode_frame(frame)
    target_text = ", ".join(targets)

    prompt = f"""
Find every visible instance of these objects: {target_text}.

Return only a JSON array in this format:
[
  {{"label": "object name", "bbox": [x1, y1, x2, y2]}}
]

Rules:
- The origin is the top-left corner.
- Include every visible instance.
- Do not include objects outside the requested list.
- Return [] when none are visible.
- Do not use Markdown or add explanations.
""".strip()

    response = client.chat.completions.create(
        model=MODEL,
        messages=[
            {
                "role": "user",
                "content": [
                    {
                        "type": "image_url",
                        "image_url": {
                            "url": f"data:image/jpeg;base64,{image_base64}"
                        },
                    },
                    {"type": "text", "text": prompt},
                ],
            }
        ],
        temperature=0,
        max_tokens=512,
    )

    result = response.choices[0].message.content
    print("Qwen response:", result)
    return parse_detections(result)


def draw_detections(frame, detections):
    height, width = frame.shape[:2]

    for detection in detections:
        label = str(detection.get("label", "object"))
        bbox = detection.get("bbox")

        if not isinstance(bbox, list) or len(bbox) != 4:
            continue

        try:
            x1, y1, x2, y2 = map(float, bbox)
        except (TypeError, ValueError):
            continue

        # Convert Qwen's normalized 0–1000 coordinates to pixels.
        # Qwen2.5-VL returns coordinates in the image's pixel scale.
        x1 = int(round(x1))
        y1 = int(round(y1))
        x2 = int(round(x2))
        y2 = int(round(y2))

        x1 = max(0, min(x1, width - 1))
        y1 = max(0, min(y1, height - 1))
        x2 = max(0, min(x2, width - 1))
        y2 = max(0, min(y2, height - 1))

        if x2 <= x1 or y2 <= y1:
            continue

        color = (0, 255, 0)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 3)

        (text_width, text_height), _ = cv2.getTextSize(
            label,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            2,
        )

        label_top = max(0, y1 - text_height - 10)
        cv2.rectangle(
            frame,
            (x1, label_top),
            (x1 + text_width + 8, y1),
            color,
            -1,
        )
        cv2.putText(
            frame,
            label,
            (x1 + 4, y1 - 5),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 0),
            2,
        )

    return frame


def main():
    targets = [
        item.strip()
        for item in input(
            "Objects to detect, separated by commas: "
        ).split(",")
        if item.strip()
    ]

    if not targets:
        raise RuntimeError("Enter at least one object")

    client = OpenAI(
        base_url=API_URL,
        api_key="local",
    )

    camera = cv2.VideoCapture(CAMERA_INDEX)
    if not camera.isOpened():
        raise RuntimeError(f"Could not open camera {CAMERA_INDEX}")

    print("Press t to detect objects; press q or Esc to quit.")

    try:
        while True:
            success, frame = camera.read()
            if not success:
                print("Could not read camera frame")
                continue

            preview = frame.copy()
            cv2.putText(
                preview,
                "T: detect   Q/Esc: quit",
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2,
            )
            cv2.imshow("Camera", preview)

            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break

            if key == ord("t"):
                print("Detecting...")
                try:
                    detections = detect_objects(
                        client,
                        frame,
                        targets,
                    )
                    annotated = draw_detections(
                        frame.copy(),
                        detections,
                    )

                    cv2.imshow("Qwen detections", annotated)
                    cv2.imwrite("qwen_detection.jpg", annotated)
                    print(
                        f"Found {len(detections)} object(s). "
                        "Saved qwen_detection.jpg"
                    )
                except Exception as error:
                    print(f"Detection failed: {error}")
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()