"""Small standard-library client for the existing vLLM chat endpoint."""

import json
import os
import urllib.error
import urllib.request


def request_plan(command, snapshot, config):
    api_url = os.environ.get("QWEN_API_URL", "http://127.0.0.1:8000/v1").rstrip("/")
    api_key = os.environ.get("QWEN_API_KEY")
    if not api_key:
        raise ValueError("Set QWEN_API_KEY to the key used by your running vLLM server")
    model = os.environ.get("QWEN_MODEL", "Qwen/Qwen2.5-VL-3B-Instruct-AWQ")
    system = """You plan a small TurtleBot demo. Return ONE JSON object, no prose:
{"action":"navigate","goals":[{"robot":"bot1","x":1.0,"y":1.0}],"reason":"short explanation"}
Or {"action":"stop","goals":[],"reason":"why you cannot safely satisfy the request"}.
Use only the supplied robot IDs and arena coordinates in metres. yaw_rad is radians.
Goals execute IN ORDER, ONE ROBOT AT A TIME; the other robots remain stationary.
You may give a robot multiple intermediate waypoints (maximum 16 goals total).
Each segment is straight: do not route through other robots. Allow separation of
both footprint radii + clearance + twice distance_tolerance. Keep each robot's
radius + boundary_margin away from arena edges. All listed robots occupy space,
including ones the user did not mention. Do not invent obstacles or observations.
Use a comfortably spaced line/square for formation requests. The centre is the
midpoint of the supplied bounds. If direction/reference is ambiguous, request
clarification using action stop and reason. Do not emit velocities, code, shell
commands, new configuration, or extra JSON fields. Never claim a move succeeded;
these are proposed goals and actual completion comes from the ROS controller."""
    context = {"instruction": command, "poses": snapshot, "arena_frame": config["arena_frame"],
               "bounds": config["bounds"], "boundary_margin": config["boundary_margin"],
               "clearance": config["clearance"], "distance_tolerance": config["distance_tolerance"],
               "radii": {name: spec["radius"] for name, spec in config["robots"].items()}}
    body = {"model": model, "messages": [{"role": "system", "content": system},
            {"role": "user", "content": json.dumps(context, allow_nan=False)}],
            "temperature": 0, "max_tokens": 1024, "response_format": {"type": "json_object"}}
    request = urllib.request.Request(api_url + "/chat/completions",
                                     data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json", "Authorization": "Bearer " + api_key})
    try:
        with urllib.request.urlopen(request, timeout=30) as response:
            data = json.load(response)
        choice = data["choices"][0]
        if choice.get("finish_reason") != "stop":
            raise ValueError("Qwen did not finish a complete response")
        content = choice["message"]["content"]
        if not isinstance(content, str):
            raise ValueError("Qwen returned no text plan")
        return content
    except urllib.error.HTTPError as error:
        raise ValueError(f"Qwen HTTP {error.code}; check the server, model and matching QWEN_API_KEY") from error

