import uuid


def new_session_id() -> str:
    """Stable per-process identifier so peers can detect restarts."""
    return uuid.uuid4().hex[:12]
