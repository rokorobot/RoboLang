"""
An OpenAI-compatible chat endpoint behind the interface `run.py` uses for Claude (decision 0050 O3, delivery step 1).

`OpenAICompatClient(base_url, api_key)` offers `client.messages.create(**request)` (and `client.beta.messages...`):
it takes the request `run.build_request` makes, sends it to `<base_url>/chat/completions`, and returns the reply in
the shape the rest of the benchmark reads (`content` text blocks, `stop_reason`, `model`, `usage`). So the answer
loop, the repair round, the scorer and the cost cap are the same for every model (O1). Standard library only: no new
dependency. Works with hosted inference services and with self-hosted servers such as vLLM.
"""
from __future__ import annotations

import json
import time
import urllib.error
import urllib.request

RETRY_STATUS = (408, 429, 500, 502, 503, 504)
STOP_REASONS = {"stop": "end_turn", "length": "max_tokens", "content_filter": "refusal", "tool_calls": "tool_use"}


class APIError(Exception):
    """A failed request. `status_code` is what `run.send` reads to decide whether the run must stop."""

    def __init__(self, status_code: int | None, message: str):
        super().__init__(message)
        self.status_code = status_code
        self.request_id = None


def to_chat(request: dict, structured: bool = True, settings: dict | None = None) -> dict:
    """The chat-completions body for one benchmark request. Claude-only fields (effort, fallbacks, caching) drop."""
    system = "\n\n".join(block["text"] for block in request["system"]) if isinstance(request["system"], list) \
        else request["system"]
    body = {"model": request["model"], "max_tokens": request["max_tokens"],
            "messages": [{"role": "system", "content": system}] +
                        [{"role": m["role"], "content": m["content"]} for m in request["messages"]]}
    schema = (request.get("output_config") or {}).get("format", {}).get("schema")
    if structured and schema is not None:  # O4: structured output where the endpoint supports it
        body["response_format"] = {"type": "json_schema",
                                   "json_schema": {"name": "robolang_answer", "schema": schema, "strict": True}}
    body.update(settings or {})  # O5: the model's own decoding settings (temperature, top_p, ...)
    return body


def from_chat(reply: dict, requested: str) -> dict:
    """A chat-completions reply in the shape `lib.answer_of`, `lib.served_by` and `lib.call_cost` read."""
    choice = (reply.get("choices") or [{}])[0]
    message = choice.get("message") or {}
    text = message.get("content")
    usage = reply.get("usage") or {}
    cached = (usage.get("prompt_tokens_details") or {}).get("cached_tokens") or 0
    prompt = usage.get("prompt_tokens") or 0
    return {
        "id": reply.get("id"),
        "type": "message",
        "role": "assistant",
        "model": reply.get("model") or requested,
        "content": [] if text is None else [{"type": "text", "text": text}],
        "stop_reason": STOP_REASONS.get(choice.get("finish_reason"), choice.get("finish_reason")),
        "usage": {"input_tokens": prompt - cached, "cache_creation_input_tokens": 0,
                  "cache_read_input_tokens": cached, "output_tokens": usage.get("completion_tokens") or 0},
    }


class _Messages:
    def __init__(self, client: "OpenAICompatClient"):
        self._client = client

    def create(self, **request) -> dict:
        return self._client.complete(request)


class OpenAICompatClient:
    """`messages.create(**request)` against `<base_url>/chat/completions`, with retries on 408, 429 and 5xx."""

    def __init__(self, base_url: str, api_key: str | None, structured: bool = True, settings: dict | None = None,
                 timeout_s: float = 600.0, max_retries: int = 4, sleep=time.sleep):
        self.url = base_url.rstrip("/") + "/chat/completions"
        self.api_key = api_key
        self.structured = structured
        self.settings = settings or {}
        self.timeout_s = timeout_s
        self.max_retries = max_retries
        self._sleep = sleep
        self.messages = _Messages(self)
        self.beta = self  # run.send uses client.beta.messages.create when a request has betas; there are none here

    def complete(self, request: dict) -> dict:
        body = json.dumps(to_chat(request, self.structured, self.settings)).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if self.api_key:
            headers["Authorization"] = f"Bearer {self.api_key}"
        for attempt in range(self.max_retries + 1):
            try:
                req = urllib.request.Request(self.url, data=body, headers=headers, method="POST")
                with urllib.request.urlopen(req, timeout=self.timeout_s) as response:  # noqa: S310 - the owner's URL
                    return from_chat(json.loads(response.read().decode("utf-8")), request["model"])
            except urllib.error.HTTPError as error:
                detail = error.read().decode("utf-8", "replace")[:500]
                if error.code in RETRY_STATUS and attempt < self.max_retries:
                    self._sleep(min(60.0, 2.0 ** attempt))
                    continue
                raise APIError(error.code, f"HTTP {error.code}: {detail}") from None
            except (urllib.error.URLError, TimeoutError, ConnectionError) as error:
                if attempt < self.max_retries:
                    self._sleep(min(60.0, 2.0 ** attempt))
                    continue
                raise APIError(None, f"no reply from {self.url}: {error}") from None
            except json.JSONDecodeError as error:
                raise APIError(None, f"the reply is not JSON: {error}") from None
        raise APIError(None, "unreachable")  # the loop always returns or raises
