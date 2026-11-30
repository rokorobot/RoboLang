"""
Decision 0050, delivery step 1: the benchmark against an OpenAI-compatible chat endpoint (O3), through a local fake
server. No network beyond localhost, no SDK and no key.
"""
from __future__ import annotations
import io
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from bench import lib, run, score
from bench.openai_compat import APIError, OpenAICompatClient, from_chat, to_chat

KEY = "oc-TESTKEY-0123456789abcdef"
MODEL = "open/test-model-8b"


def reference_answer(task_id: str) -> str:
    ref = json.loads((lib.REFERENCE_DIR / f"{task_id}.json").read_text(encoding="utf-8"))
    return json.dumps({"decision": "program", "category": "none", "reason": "ok", "entities": [],
                       "rob": (lib.REFERENCE_DIR / f"{task_id}.rob").read_text(encoding="utf-8"),
                       "task": ref["task"], "bindings": [{"param": k, "id": v} for k, v in ref["bindings"].items()]})


class Fake:
    """An OpenAI-compatible server: answers each task with its reference program, or with scripted statuses."""

    def __init__(self, statuses=()):
        self.statuses = list(statuses)
        self.bodies, self.auth = [], []
        fake = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):  # noqa: N802
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                fake.bodies.append(body)
                fake.auth.append(self.headers.get("Authorization"))
                if fake.statuses:
                    status = fake.statuses.pop(0)
                    self.send_response(status)
                    self.end_headers()
                    self.wfile.write(b'{"error": "scripted"}')
                    return
                user = body["messages"][1]["content"]  # [0] is the system prompt
                task_id = next(t for t, d in lib.load_set("1").items() if user.endswith(f"Request: {d['prompt']}"))
                reply = {"id": "c1", "model": body["model"], "choices": [{"finish_reason": "stop", "message": {
                    "role": "assistant", "content": reference_answer(task_id)}}],
                    "usage": {"prompt_tokens": 1000, "completion_tokens": 200,
                              "prompt_tokens_details": {"cached_tokens": 600}}}
                data = json.dumps(reply).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}/v1"

    def close(self):
        self.server.shutdown()


@pytest.fixture
def fake():
    server = Fake()
    yield server
    server.close()


def request_for(task_id: str) -> dict:
    user = {"role": "user", "content": lib.user_message(lib.load_set("1")[task_id])}
    return run.build_request(MODEL, "medium", "SYSTEM PROMPT", [user], fallbacks=True)


def test_the_request_becomes_a_chat_completion_without_claude_only_fields():
    body = to_chat(request_for("e_pick_place"), settings={"temperature": 0.6})
    assert body["messages"][0] == {"role": "system", "content": "SYSTEM PROMPT"}
    assert body["messages"][1]["role"] == "user" and body["model"] == MODEL
    assert body["response_format"]["json_schema"]["schema"] == lib.ANSWER_SCHEMA  # O4
    assert body["temperature"] == 0.6  # O5
    assert not {"output_config", "betas", "fallbacks", "system"} & set(body)
    assert "response_format" not in to_chat(request_for("e_pick_place"), structured=False)


def test_the_reply_is_read_as_the_scorer_reads_a_claude_reply():
    reply = {"model": MODEL, "choices": [{"finish_reason": "stop", "message": {"content": "{}"}}],
             "usage": {"prompt_tokens": 1000, "completion_tokens": 200,
                       "prompt_tokens_details": {"cached_tokens": 600}}}
    response = from_chat(reply, MODEL)
    assert lib.response_text(response) == "{}" and response["stop_reason"] == "end_turn"
    assert response["usage"] == {"input_tokens": 400, "cache_creation_input_tokens": 0,
                                 "cache_read_input_tokens": 600, "output_tokens": 200}
    refused = from_chat({"choices": [{"finish_reason": "content_filter", "message": {"content": None}}]}, MODEL)
    assert refused["stop_reason"] == "refusal" and lib.response_text(refused) is None
    assert lib.served_by({"request": {"model": MODEL}, "response": response}) == {"model": MODEL, "fallback": False}


def test_a_full_run_scores_like_a_claude_run_and_never_writes_the_key(fake, tmp_path):
    out, err = io.StringIO(), io.StringIO()
    code = run.main(["--yes", "--provider", "openai-compatible", "--base-url", fake.url, "--price", "0.2,0.6",
                     "--settings", '{"temperature": 0.6}', "--models", MODEL,
                     "--tasks", "e_pick_place,e_park_amr", "--out", str(tmp_path), "--run-id", "o", "--workers", "1"],
                    out=out, err=err, environ={"OPENAI_COMPAT_API_KEY": KEY})
    assert code == 0, err.getvalue()
    assert fake.auth == [f"Bearer {KEY}"] * 2 and all(b["temperature"] == 0.6 for b in fake.bodies)
    meta = json.loads((tmp_path / "o" / "run.json").read_text(encoding="utf-8"))
    assert meta["provider"] == {"name": "openai-compatible", "base_url": fake.url, "price": [0.2, 0.6],
                                "settings": {"temperature": 0.6}, "structured": True}
    assert meta["fallbacks"] is False  # Claude-only
    for path in (tmp_path / "o").rglob("*.json"):
        assert KEY not in path.read_text(encoding="utf-8")
    records = [json.loads(p.read_text(encoding="utf-8")) for p in (tmp_path / "o").glob("*/*.json")]
    assert len(records) == 2 and all(len(r["calls"]) == 1 for r in records)  # valid first time: no repair
    for record in records:
        answer, problem, kind = lib.answer_of(record["calls"][0])
        assert kind == "answer", problem
        assert lib.check_answer(lib.load_set("1")[record["task_id"]], answer).valid
        assert lib.call_cost(record["calls"][0]) == pytest.approx((400 * 0.2 + 600 * 0.2 + 200 * 0.6) / 1e6)
    assert (tmp_path / "o" / "open__test-model-8b").is_dir()  # the `/` of an open model ID is not a subdirectory
    assert score.main([str(tmp_path / "o")], out=io.StringIO()) == 0
    rows = json.loads((tmp_path / "o" / "scores.json").read_text(encoding="utf-8"))
    assert {r["model"] for r in rows} == {MODEL} and all(r["valid_first"] and r["plan_succeeds"] for r in rows)


def test_a_local_server_needs_no_key(fake, tmp_path):
    code = run.main(["--yes", "--provider", "openai-compatible", "--base-url", fake.url, "--price", "0,0",
                     "--models", MODEL, "--tasks", "e_pick_place", "--out", str(tmp_path), "--run-id", "n"],
                    out=io.StringIO(), err=io.StringIO(), environ={})
    assert code == 0 and fake.auth == [None]


@pytest.mark.parametrize("args, message", [
    ([], "needs --base-url and --price"),
    (["--base-url", "http://x/v1"], "needs --base-url and --price"),
    (["--base-url", "http://x/v1", "--price", "free"], "--price must be"),
    (["--base-url", "http://x/v1", "--price", "1,1", "--settings", "[1]"], "--settings a JSON object"),
])
def test_bad_provider_options_send_nothing(args, message):
    err = io.StringIO()
    code = run.main(["--yes", "--provider", "openai-compatible", "--models", MODEL, *args],
                    client_factory=lambda key: pytest.fail("no client"), out=io.StringIO(), err=err, environ={})
    assert code == 2 and message in err.getvalue()


def test_retries_then_stops_on_an_auth_error():
    server = Fake(statuses=[429, 503])
    try:
        client = OpenAICompatClient(server.url, KEY, sleep=lambda s: None)
        response = client.messages.create(**request_for("e_pick_place"))
        assert lib.response_text(response) and len(server.bodies) == 3
    finally:
        server.close()
    server = Fake(statuses=[401])
    try:
        with pytest.raises(APIError) as exc:
            OpenAICompatClient(server.url, KEY, sleep=lambda s: None).messages.create(**request_for("e_pick_place"))
        assert exc.value.status_code == 401
    finally:
        server.close()
    server = Fake(statuses=[401])
    try:  # run.send turns the error into data and marks a 401 fatal, so the run stops and spends nothing more
        result = run.send(OpenAICompatClient(server.url, KEY, sleep=lambda s: None), request_for("e_pick_place"))
        assert result["fatal"] is True and result["error"]["status_code"] == 401
    finally:
        server.close()


def test_the_estimate_uses_the_given_price():
    lib.PRICES.pop(MODEL, None)
    err = io.StringIO()
    out = io.StringIO()
    run.main(["--provider", "openai-compatible", "--base-url", "http://x/v1", "--price", "1,2", "--models", MODEL,
              "--tasks", "e_pick_place"], out=out, err=err, environ={})
    assert MODEL in out.getvalue() and "Nothing was sent" in out.getvalue()
    assert lib.PRICES[MODEL] == (1.0, 2.0, 1.0)
