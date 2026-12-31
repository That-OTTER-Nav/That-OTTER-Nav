"""Turns VIO on and waits until it tracks, as the web page's own live data shows it: watch-vio.py <seconds>."""

import json
import sys
import time
import urllib.request

import msgpack
import websocket

url = "http://127.0.0.1:5800/api/vio"
settings = json.load(urllib.request.urlopen(url, timeout=30))["settings"]
settings["enabled"] = True
request = urllib.request.Request(
    url + "/settings", json.dumps(settings).encode(), {"Content-Type": "application/json"}
)
print("turned on:", urllib.request.urlopen(request, timeout=30).read().decode())

end = time.time() + float(sys.argv[1])
seen, frames, last = set(), set(), {}
ws = websocket.create_connection("ws://127.0.0.1:5800/websocket_data", timeout=30)
while time.time() < end and len(frames) < 20:
    try:
        data = ws.recv()
    except websocket.WebSocketTimeoutException:
        continue
    except websocket.WebSocketConnectionClosedException:  # The web page connects again, too
        time.sleep(1)
        ws = websocket.create_connection("ws://127.0.0.1:5800/websocket_data", timeout=30)
        continue
    if not isinstance(data, bytes):
        continue
    vio = msgpack.unpackb(data, strict_map_key=False).get("vio")
    if not vio:
        continue
    last = vio
    frame = vio.get("frame") or {}
    seen.add(str(frame.get("status")))
    if frame.get("status") == "running" and frame.get("features", 0) > 0:
        frames.add(str(frame))
with open("/w/vio.log", "w") as f:
    f.write(f"VIO: {len(frames)} tracked updates, states seen {sorted(seen)}\nlast: {last}\n")
sys.exit(len(frames) < 20)
