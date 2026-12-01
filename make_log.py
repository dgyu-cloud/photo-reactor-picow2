"""Save Photoreactor MQTT telemetry as one CSV file per reactor per run."""

import csv
import json
import re
import sys
from datetime import datetime
from itertools import count
from pathlib import Path

import paho.mqtt.client as mqtt


BROKER = "192.168.10.2"
PORT = 1883
TOPIC_PREFIX = "labauto/pp/photoreactor/"
LOG_DIR = Path(__file__).resolve().parent / "logs"
FIELDS = (
    "is_running",
    "temp_pv",
    "temp_sp",
    "o2_conc",
    "peltier_pwm",
    "moisture",
    "temp_air",
)


def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code.is_failure:
        print(f"MQTT connection refused: {reason_code}", file=sys.stderr, flush=True)
        return

    topic = TOPIC_PREFIX + "+"
    client.subscribe(topic, qos=1)
    print(f"Listening on {topic} | CSV directory: {LOG_DIR}", flush=True)


def on_connect_fail(client, userdata):
    print(f"Cannot reach MQTT broker {BROKER}:{PORT}. Retrying.", file=sys.stderr, flush=True)


def create_log(reactor, started_at, row):
    for number in count(1):
        suffix = "" if number == 1 else f"_{number}"
        path = LOG_DIR / f"mqtt_{reactor}_{started_at}{suffix}.csv"
        try:
            with path.open("x", encoding="utf-8", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(("received_at", *FIELDS))
                writer.writerow(row)
        except FileExistsError:
            continue
        return path


def on_message(client, userdata, message):
    if message.retain or not message.topic.startswith(TOPIC_PREFIX):
        return
    reactor = message.topic[len(TOPIC_PREFIX):]
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", reactor):
        return

    received_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
    try:
        payload = json.loads(message.payload)
    except (UnicodeDecodeError, json.JSONDecodeError):
        print(f"Invalid MQTT JSON on {message.topic}", file=sys.stderr, flush=True)
        return
    if isinstance(payload, dict) and "moisture" not in payload and "humidity" in payload:
        payload["moisture"] = payload["humidity"]
    if not isinstance(payload, dict) or not any(field in payload for field in FIELDS):
        print(f"Invalid telemetry on {message.topic}", file=sys.stderr, flush=True)
        return

    started_at, log_paths = userdata
    row = (received_at, *(payload.get(field) for field in FIELDS))
    path = log_paths.get(reactor)
    if path is None:
        log_paths[reactor] = create_log(reactor, started_at, row)
    else:
        with path.open("a", encoding="utf-8", newline="") as file:
            csv.writer(file).writerow(row)


def main():
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    started_at = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, userdata=(started_at, {}))
    client.on_connect = on_connect
    client.on_connect_fail = on_connect_fail
    client.on_message = on_message
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    client.connect_async(BROKER, PORT, keepalive=60)

    try:
        client.loop_forever(retry_first_connection=True)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        client.disconnect()


if __name__ == "__main__":
    main()
