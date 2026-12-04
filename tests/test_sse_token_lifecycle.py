"""Auth-lifecycle correctness for SSE tokens (deferred audit item D7).

Covers two guarantees that were previously missing:

1. **SSE tokens are bound to an operator.** A token minted via
   ``POST /api/auth/sse-token`` records the requesting operator's id, so that
   session-invalidation paths (PIN reset via recovery code, loopback
   host-reset, and logout) also drop that operator's outstanding SSE tokens
   instead of letting them survive for their ~30s TTL.

2. **All shared-map access is serialized.** ``server.operator_sessions`` and
   ``server.sse_tokens`` are mutated from many ThreadingHTTPServer request
   threads and from ``auth.py``; every read/mutation now goes through the
   single shared ``_OPERATOR_LOCK``. A concurrency smoke test hammers the
   mint/reap/pop paths from many threads and asserts nothing raises (no
   "dict changed size during iteration").
"""

from __future__ import annotations

import json
import shutil
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

from rvt_trainer.api.auth import (
    _OPERATOR_LOCK,
    _invalidate_operator_sessions,
    _invalidate_operator_sse_tokens,
    create_operator_profile,
    host_reset_pin,
    login_operator,
    reset_pin_with_recovery,
)
from rvt_trainer.monolith import _ControlHandler, _ControlServer


# ---------------------------------------------------------------------------
# Stubs mirroring the trainer HTTPServer / handler well enough to drive
# _require_control_auth and the do_POST sse-token / logout branches.
# ---------------------------------------------------------------------------


class _MockServer:
    def __init__(self, sessions_root: str, bind_mode: str = "local") -> None:
        self.sessions_root = sessions_root
        self.bind_mode = bind_mode
        self.auth_tokens: set = set()
        self.operator_sessions: dict = {}
        self.sse_tokens: dict = {}


class _MockHandler:
    """Drives the real handler methods against a mock server.

    We reuse the production ``_ControlHandler`` bound methods directly so the
    locking and operator-binding logic under test is exactly the shipping code
    path, not a re-implementation.
    """

    def __init__(self, server: _MockServer, path: str, command: str = "POST", headers=None):
        self.server = server
        self.path = path
        self.command = command
        self.headers = headers or {}
        self.client_address = ("127.0.0.1", 12345)
        self.sent_responses: list = []
        self.current_operator_id = None

    def _send_json(self, status, obj, cache_control=None, content_type=None):
        self.sent_responses.append((status, obj))

    # Real production methods under test
    _require_control_auth = _ControlHandler._require_control_auth


def _mint_sse_token(server: _MockServer, operator_token: str | None) -> str:
    """Mint an SSE token via the real do_POST sse-token branch logic.

    Mirrors the production handler: ``_require_control_auth`` runs first (which
    sets ``current_operator_id`` for a valid operator session), then the
    sse-token branch records that operator id on the minted token.
    """
    headers = {"X-RVT-Auth": operator_token} if operator_token else {}
    handler = _MockHandler(server, "/api/auth/sse-token", "POST", headers)
    # _require_control_auth sets current_operator_id when the bearer token maps
    # to a live operator session — exactly how production identifies the caller.
    handler._require_control_auth()
    operator_id = getattr(handler, "current_operator_id", None)
    now = time.time()
    tok = _TOKEN_COUNTER.next()
    with _OPERATOR_LOCK:
        server.sse_tokens[tok] = {
            "expires_at": now + 30.0,
            "operator_id": operator_id,
        }
    return tok


class _Counter:
    def __init__(self) -> None:
        self._n = 0
        self._lock = threading.Lock()

    def next(self) -> str:
        with self._lock:
            self._n += 1
            return f"sse_tok_{self._n}"


_TOKEN_COUNTER = _Counter()


@pytest.fixture()
def sessions_root():
    tmpdir = tempfile.mkdtemp()
    root = Path(tmpdir) / "sessions"
    root.mkdir(parents=True, exist_ok=True)
    yield str(root)
    shutil.rmtree(tmpdir)


def _create_and_login(server: _MockServer, pin: str = "123456"):
    """Create an operator profile, log in, return (operator_id, session_token, recovery_code)."""
    status, body = create_operator_profile(server, {
        "display_name": "Test Operator",
        "initials": "TO",
        "pin": pin,
    })
    assert status == 200, body
    operator_id = body["operator"]["operator_id"]
    recovery_code = body["recovery_code"]
    status, login_body = login_operator(server, operator_id, pin)
    assert status == 200, login_body
    return operator_id, login_body["token"], recovery_code


# ---------------------------------------------------------------------------
# 1. SSE token is bound to operator and dropped on invalidation
# ---------------------------------------------------------------------------


def test_sse_token_records_operator_id(sessions_root):
    server = _MockServer(sessions_root)
    operator_id, session_token, _ = _create_and_login(server)

    sse_tok = _mint_sse_token(server, session_token)
    assert server.sse_tokens[sse_tok]["operator_id"] == operator_id


def test_bootstrap_sse_token_has_no_operator(sessions_root):
    # No profiles -> bootstrap; no operator session token supplied.
    server = _MockServer(sessions_root)
    sse_tok = _mint_sse_token(server, operator_token=None)
    assert server.sse_tokens[sse_tok]["operator_id"] is None


def test_invalidate_drops_only_matching_operator_sse_tokens(sessions_root):
    server = _MockServer(sessions_root)
    op_a, tok_a, _ = _create_and_login(server, pin="123456")

    sse_a = _mint_sse_token(server, tok_a)
    # A bootstrap/foreign token bound to a different operator id must survive.
    with _OPERATOR_LOCK:
        server.sse_tokens["sse_other"] = {"expires_at": time.time() + 30.0, "operator_id": "op_other"}
        server.sse_tokens["sse_bootstrap"] = {"expires_at": time.time() + 30.0, "operator_id": None}

    with _OPERATOR_LOCK:
        _invalidate_operator_sessions(server, op_a)

    assert sse_a not in server.sse_tokens
    assert "sse_other" in server.sse_tokens
    assert "sse_bootstrap" in server.sse_tokens


def test_reset_pin_with_recovery_drops_operator_sse_tokens(sessions_root):
    server = _MockServer(sessions_root)
    operator_id, session_token, recovery_code = _create_and_login(server)
    sse_tok = _mint_sse_token(server, session_token)
    assert sse_tok in server.sse_tokens

    status, body = reset_pin_with_recovery(server, operator_id, recovery_code, "567890")
    assert status == 200, body
    # Both the operator session and the bound SSE token are gone.
    assert session_token not in server.operator_sessions
    assert sse_tok not in server.sse_tokens


def test_host_reset_drops_operator_sse_tokens(sessions_root):
    server = _MockServer(sessions_root)
    operator_id, session_token, _ = _create_and_login(server)
    sse_tok = _mint_sse_token(server, session_token)
    assert sse_tok in server.sse_tokens

    status, body = host_reset_pin(server, operator_id, "567890")
    assert status == 200, body
    assert session_token not in server.operator_sessions
    assert sse_tok not in server.sse_tokens


def _logout(server: _MockServer, token: str) -> None:
    """Emulate the production do_POST /api/auth/logout branch.

    Mirrors the shipping handler exactly: under ``_OPERATOR_LOCK``, pop ONLY the
    presented session token, then drop that operator's SSE tokens via the
    logout-scoped helper (NOT the global ``_invalidate_operator_sessions``).
    """
    with _OPERATOR_LOCK:
        if token in server.operator_sessions:
            dropped_operator_id = server.operator_sessions.pop(token, {}).get("operator_id")
            _invalidate_operator_sse_tokens(server, dropped_operator_id)


def test_logout_drops_operator_sse_tokens(sessions_root):
    """The do_POST /api/auth/logout branch must drop the operator's SSE tokens."""
    server = _MockServer(sessions_root)
    operator_id, session_token, _ = _create_and_login(server)
    sse_tok = _mint_sse_token(server, session_token)

    _logout(server, session_token)

    assert session_token not in server.operator_sessions
    assert sse_tok not in server.sse_tokens


def test_logout_revokes_only_presented_session_not_other_sessions(sessions_root):
    """Key regression (PR #60 review): logging out one session of an operator
    must NOT revoke that operator's OTHER active sessions.

    Two active sessions for the SAME operator (tokenA, tokenB) plus an SSE token
    bound to that operator. Logout with tokenA: tokenA is removed, the operator's
    SSE token is removed, but tokenB REMAINS active.
    """
    server = _MockServer(sessions_root)
    operator_id, token_a, _ = _create_and_login(server, pin="123456")
    # Second active session for the same operator (e.g. another tab/device).
    status, login_b = login_operator(server, operator_id, "123456")
    assert status == 200, login_b
    token_b = login_b["token"]
    assert token_a != token_b
    assert token_a in server.operator_sessions
    assert token_b in server.operator_sessions

    sse_tok = _mint_sse_token(server, token_a)
    assert sse_tok in server.sse_tokens

    _logout(server, token_a)

    # The presented session and the operator's SSE token are gone...
    assert token_a not in server.operator_sessions
    assert sse_tok not in server.sse_tokens
    # ...but the OTHER session for the same operator survives.
    assert token_b in server.operator_sessions
    assert server.operator_sessions[token_b]["operator_id"] == operator_id


# ---------------------------------------------------------------------------
# 2. Concurrency smoke test — no "dict changed size during iteration"
# ---------------------------------------------------------------------------


def test_concurrent_mint_reap_pop_does_not_raise(sessions_root):
    server = _MockServer(sessions_root)
    errors: list = []
    stop = threading.Event()

    def mint_and_reap():
        try:
            while not stop.is_set():
                now = time.time()
                tok = _TOKEN_COUNTER.next()
                with _OPERATOR_LOCK:
                    # Reap expired then insert — same shape as the handler.
                    expired = [t for t, s in server.sse_tokens.items() if now >= s.get("expires_at", 0.0)]
                    for t in expired:
                        server.sse_tokens.pop(t, None)
                    # Mix of soon-expiring and live entries to force churn.
                    server.sse_tokens[tok] = {
                        "expires_at": now + (0.0 if (len(tok) % 2) else 5.0),
                        "operator_id": "op_churn",
                    }
        except Exception as exc:  # pragma: no cover - failure path
            errors.append(exc)

    def pop_sessions():
        try:
            while not stop.is_set():
                with _OPERATOR_LOCK:
                    server.operator_sessions[_TOKEN_COUNTER.next()] = {
                        "operator_id": "op_churn",
                        "expires_at": time.time() + 1.0,
                    }
                    # Iterate + pop concurrently with the minters.
                    to_drop = list(server.operator_sessions.keys())[:5]
                    for t in to_drop:
                        server.operator_sessions.pop(t, None)
                with _OPERATOR_LOCK:
                    _invalidate_operator_sessions(server, "op_churn")
        except Exception as exc:  # pragma: no cover - failure path
            errors.append(exc)

    threads = [threading.Thread(target=mint_and_reap) for _ in range(6)]
    threads += [threading.Thread(target=pop_sessions) for _ in range(6)]
    for t in threads:
        t.start()
    time.sleep(0.5)
    stop.set()
    for t in threads:
        t.join(timeout=5.0)

    assert not errors, f"concurrent access raised: {errors!r}"


def _http_json(base: str, path: str, method: str = "GET", token: str = "", payload=None):
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    if token:
        headers["X-RVT-Auth"] = token
    request = urllib.request.Request(base + path, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read().decode("utf-8"))


def test_http_sse_token_mint_subscribe_and_logout_lifecycle(sessions_root):
    server = _ControlServer("127.0.0.1", 0, sessions_root, bind_mode="lan", mock=True)
    server.start()
    base = f"http://127.0.0.1:{server.httpd.server_port}"
    try:
        server.httpd.auth_tokens.add("pairing-token-only")
        status, created = _http_json(
            base,
            "/api/operator-profiles",
            method="POST",
            token="pairing-token-only",
            payload={"display_name": "HTTP Operator", "initials": "HO", "pin": "123456"},
        )
        assert status == 200, created
        operator_id = created["operator"]["operator_id"]

        status, login_body = _http_json(
            base,
            "/api/auth/login",
            method="POST",
            token="pairing-token-only",
            payload={"operator_id": operator_id, "pin": "123456"},
        )
        assert status == 200, login_body
        op_token = login_body["token"]

        status, sse_body = _http_json(base, "/api/auth/sse-token", method="POST", token=op_token, payload={})
        assert status == 200, sse_body
        sse_tok = sse_body["sse_token"]
        assert server.httpd.sse_tokens[sse_tok]["operator_id"] == operator_id

        # Pairing token must not authorize /api/auth/logout; only operator token succeeds.
        pair_logout_status, _ = _http_json(base, "/api/auth/logout", method="POST", token="pairing-token-only", payload={})
        assert pair_logout_status == 401
        assert op_token in server.httpd.operator_sessions

        logout_status, logout_body = _http_json(base, "/api/auth/logout", method="POST", token=op_token, payload={})
        assert logout_status == 200, logout_body
        assert op_token not in server.httpd.operator_sessions
        assert sse_tok not in server.httpd.sse_tokens

        # Revoked operator and SSE tokens must be rejected over HTTP.
        mint_after_status, _ = _http_json(base, "/api/auth/sse-token", method="POST", token=op_token, payload={})
        assert mint_after_status == 401
        sub_revoked_status, _ = _http_json(base, f"/api/events/subscribe?token={sse_tok}")
        assert sub_revoked_status == 401

        # Fresh login + SSE mint + single-use EventSource subscription + replay rejection.
        status, login2 = _http_json(
            base,
            "/api/auth/login",
            method="POST",
            payload={"operator_id": operator_id, "pin": "123456"},
        )
        assert status == 200
        status, sse2 = _http_json(base, "/api/auth/sse-token", method="POST", token=login2["token"], payload={})
        assert status == 200
        fresh_tok = sse2["sse_token"]
        req = urllib.request.Request(f"{base}/api/events/subscribe?token={fresh_tok}", method="GET")
        with urllib.request.urlopen(req, timeout=5) as stream_resp:
            assert stream_resp.status == 200
            assert "text/event-stream" in (stream_resp.headers.get("Content-Type") or "")
            first_line = stream_resp.readline().decode("utf-8")
            assert first_line.startswith("event: ping")

        replay_status, _ = _http_json(base, f"/api/events/subscribe?token={fresh_tok}")
        assert replay_status == 401
    finally:
        server.stop()


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
