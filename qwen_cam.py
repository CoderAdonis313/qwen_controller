import base64
import time
import cv2
from openai import OpenAI
import os
from dotenv import load_dotenv


################################# LOAD CREDENTIALS ######################################
load_dotenv()
MODEL = "Qwen/Qwen2.5-VL-3B-Instruct-AWQ"
API_URL = "http://127.0.0.1:8000/v1"
API_KEY = os.getenv('QWEN_API_KEY')


def capture_image(camera_index=0):
    camera = cv2.VideoCapture(camera_index)

    if not camera.isOpened():
        raise RuntimeError(f"Could not open camera {camera_index}")

    success = False
    frame = None

    try:
        # Allow exposure and autofocus to settle.
        for _ in range(10):
            success, frame = camera.read()
            time.sleep(0.05)

        if not success:
            raise RuntimeError("Could not capture camera frame")

        success, encoded = cv2.imencode(
            ".jpg",
            frame,  # type: ignore
            [cv2.IMWRITE_JPEG_QUALITY, 85],
        )

        if not success:
            raise RuntimeError("Could not encode camera frame")

        return base64.b64encode(encoded).decode("utf-8")
    finally:
        camera.release()


def main():
    image_base64 = capture_image()

    client = OpenAI(
        base_url=API_URL,
        api_key=API_KEY,
    )

    response = client.chat.completions.create(
        model=MODEL,
        messages=[
            {
                "role": "user",
                "content": [
                    {
                        "type": "image_url",
                        "image_url": {"url": f"data:image/jpeg;base64,{image_base64}"},
                    },
                    {
                        "type": "text",
                        "text": "Describe this image clearly and concisely.",
                    },
                ],
            }
        ],
        max_tokens=150,
        temperature=0.2,
    )

    print(response.choices[0].message.content)


if __name__ == "__main__":
    main()
