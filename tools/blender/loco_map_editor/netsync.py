"""HTTP link to loco_lab's dev server, off Blender's main thread.

The main thread only queues requests (`send`) and reads finished replies (`poll`); a worker thread
does the network. A request that waits for the game never freezes the viewport, and when the game
is closed the worker keeps knocking on /health once a second and reports when it is back.

Requests with a `coalesce` key replace an older queued request with the same key (the camera, the
outgoing pull): only the newest matters.
"""

import json
import queue
import threading
import time
import urllib.error
import urllib.request


class Reply:
    __slots__ = ("tag", "ok", "status", "data", "error", "sent_at", "done_at", "context")

    def __init__(self, tag, ok, status, data, error, sent_at, done_at, context):
        self.tag = tag
        self.ok = ok
        self.status = status
        self.data = data
        self.error = error
        self.sent_at = sent_at
        self.done_at = done_at
        self.context = context


class Link:
    def __init__(self):
        self.host = "127.0.0.1"
        self.port = 7890
        self.online = False
        self.last_health = {}
        self.last_error = ""
        self._jobs = []  # list of dicts, guarded by _cv
        self._cv = threading.Condition()
        self._replies = queue.Queue()
        self._thread = None
        self._stop = False
        self._watch = False  # keep checking /health while offline
        self._next_health = 0.0
        self.sent = 0
        self.failed = 0

    # -------------------------------------------------------------- main thread
    def start(self, host: str, port: int, watch: bool = True):
        self.host, self.port = host, int(port)
        self._watch = watch
        self._next_health = 0.0
        if self._thread is None or not self._thread.is_alive():
            self._stop = False
            self._thread = threading.Thread(target=self._run, name="loco-live-link", daemon=True)
            self._thread.start()
        with self._cv:
            self._cv.notify()

    def stop(self):
        self._watch = False
        self._stop = True
        with self._cv:
            self._jobs.clear()
            self._cv.notify()
        self.online = False

    def send(self, method: str, path: str, payload=None, tag: str = "", timeout: float = 2.0, coalesce: str = "", context=None):
        job = {
            "method": method,
            "path": path,
            "payload": payload,
            "tag": tag or path,
            "timeout": timeout,
            "coalesce": coalesce,
            "context": context,
            "queued": time.perf_counter(),
        }
        with self._cv:
            if coalesce:
                self._jobs = [j for j in self._jobs if j["coalesce"] != coalesce]
            self._jobs.append(job)
            self._cv.notify()

    def pending(self) -> int:
        with self._cv:
            return len(self._jobs)

    def poll(self, limit: int = 256) -> list:
        out = []
        while len(out) < limit:
            try:
                out.append(self._replies.get_nowait())
            except queue.Empty:
                break
        return out

    def request_now(self, method: str, path: str, payload=None, timeout: float = 2.0):
        """Blocking request for operators and tests (never from timers or handlers)."""
        return self._http(method, path, payload, timeout)

    # -------------------------------------------------------------- worker
    def _http(self, method, path, payload, timeout):
        url = f"http://{self.host}:{self.port}{path}"
        data = json.dumps(payload).encode("utf-8") if payload is not None else None
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8")
            return resp.status, (json.loads(raw) if raw.strip() else {})

    def _run(self):
        while not self._stop:
            job = None
            with self._cv:
                if not self._jobs:
                    wait = 0.25
                    if self._watch and not self.online:
                        wait = max(0.0, min(wait, self._next_health - time.perf_counter()))
                    self._cv.wait(timeout=wait)
                if self._jobs and (self.online or self._jobs[0]["tag"] == "health"):
                    job = self._jobs.pop(0)
                elif self._jobs and not self.online:
                    # The game is gone: drop what cannot be delivered; a full resync follows reconnection.
                    self._jobs.clear()
            if self._stop:
                break
            if job is None:
                if self._watch and not self.online and time.perf_counter() >= self._next_health:
                    self._next_health = time.perf_counter() + 1.0
                    self._do({"method": "GET", "path": "/health", "payload": None, "tag": "health", "timeout": 0.5, "context": None, "queued": time.perf_counter()})
                continue
            self._do(job)

    def _do(self, job):
        sent = time.perf_counter()
        try:
            status, data = self._http(job["method"], job["path"], job["payload"], job["timeout"])
            self.sent += 1
            was = self.online
            self.online = True
            if job["tag"] == "health":
                self.last_health = data
            self._replies.put(Reply(job["tag"], True, status, data, "", job["queued"], time.perf_counter(), job["context"]))
            if not was:
                self._replies.put(Reply("connected", True, status, self.last_health, "", sent, time.perf_counter(), None))
        except urllib.error.HTTPError as exc:
            # The game answered: it is online, the request itself was refused.
            self.failed += 1
            try:
                body = json.loads(exc.read().decode("utf-8") or "{}")
            except Exception:
                body = {}
            self._replies.put(Reply(job["tag"], False, exc.code, body, body.get("error", str(exc)), job["queued"], time.perf_counter(), job["context"]))
        except Exception as exc:
            self.failed += 1
            self.last_error = str(exc)
            if self.online:
                self.online = False
                self._replies.put(Reply("disconnected", False, 0, {}, str(exc), sent, time.perf_counter(), None))
            self._next_health = time.perf_counter() + 1.0
            if job["tag"] != "health":
                self._replies.put(Reply(job["tag"], False, 0, {}, str(exc), job["queued"], time.perf_counter(), job["context"]))


LINK = Link()
