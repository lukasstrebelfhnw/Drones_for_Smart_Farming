import json
from typing import Callable
import websocket
import threading
import logging


class EdgefluxWsClient:
    def __init__(self, uri: str):
        self.uri = uri
        self.ws = None
        self._send_lock = threading.Lock()
        self._cb_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._rx_thread = None
        self._callbacks: dict[str, list[Callable[[dict], None]]] = {}
        self._subscribed: set[str] = set()
        self._connected = False


    def connect(self):
        logging.info(f"Connecting to Edgeflux WS: {self.uri}")
        self.ws = websocket.create_connection(self.uri)
        self._connected = True
        self._stop_event.clear()
        self._rx_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._rx_thread.start()

    def close(self):
        if self.ws:
            self.ws.close()
            self.ws = None
            self._connected = False
            self._stop_event.set()
            if self._rx_thread:
                self._rx_thread.join()
                self._rx_thread = None

    def publish(self, topic: str, msg: dict):
        payload = {
            "op": "publish",
            "topic": topic,
            "msg": msg,
        }
        with self._send_lock:
            if not self.ws:
                raise ConnectionError("WebSocket not connected")
            self.ws.send(json.dumps(payload)) # Send the message as a JSON string --> send is a method of the websocker object

    def subscribe(self, topic: str, callback: Callable[[dict], None]):

        need_remote_subscribe = False

        
        with self._cb_lock:
            if topic not in self._callbacks:
                self._callbacks[topic] = []

            if callback not in self._callbacks[topic]:
                self._callbacks[topic].append(callback)

            if topic not in self._subscribed:
                self._subscribed.add(topic)
                need_remote_subscribe = True

        if need_remote_subscribe:
            payload = {
                "op": "subscribe",
                "topic": topic,
            }
            with self._send_lock:
                if not self.ws:
                    raise ConnectionError("WebSocket not connected")
                self.ws.send(json.dumps(payload))

    def unsubscribe(self, topic: str, callback: Callable[[dict], None] | None = None):

        need_remote_unsubscribe = False

        with self._cb_lock:
            if topic not in self._callbacks:
                return

            if callback is None:
                self._callbacks[topic].clear() # remove all callbacks
            else:
                if callback in self._callbacks[topic]:
                    self._callbacks[topic].remove(callback)

            if not self._callbacks[topic]:
                del self._callbacks[topic]
                if topic in self._subscribed:
                    self._subscribed.remove(topic)
                    need_remote_unsubscribe = True

        if need_remote_unsubscribe:
            payload = {
                "op": "unsubscribe",
                "topic": topic,
            }
            with self._send_lock:
                if not self.ws:
                    raise ConnectionError("WebSocket not connected")
                self.ws.send(json.dumps(payload))

    def _recv_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                raw = self.ws.recv()   # blocking read, no send lock!
            except Exception:
                logging.exception("WS recv failed (connection closed?)")
                break

            if not raw:
                continue

            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                logging.warning("Invalid JSON from WS: %r", raw)
                continue

            
            op = msg.get("op")
            if op not in ("publish", "message"):
                continue

            topic = msg.get("topic")
            payload = msg.get("msg")

            if not topic:
                continue
            if payload is None:
                payload = {}

            # optional: falls payload nochmal gewrappt ist (manche Bridges senden payload.msg)
            if isinstance(payload, dict) and "msg" in payload and isinstance(payload["msg"], dict):
                payload = payload["msg"]

            self._dispatch(topic, payload)

        self._connected = False

    def _dispatch(self, topic: str, payload: dict):
        with self._cb_lock:
            callbacks = list(self._callbacks.get(topic, []))
        if callbacks == []:
            return
        for cb in callbacks:
            try:
                cb(payload)
            except Exception:
                logging.exception("Callback for topic %r failed", topic)

        