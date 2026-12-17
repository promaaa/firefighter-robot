"""What every API call returns."""


class Result:
    """Outcome of one call. Use it like a bool; on failure read .code (stable, for programs) and .reason (for people).

    ok       True if the call did what it was asked to do
    code     "OK" or one of the codes in README.md ("Result codes")
    reason   text for people, "" when ok
    state    robot state after the call ("offline", "connected", "aligned", "rising", "standing", "balancing", "moving")
    data     extra values of the call, for example {"yaw_deg": 31.2}; also readable as attributes: r.yaw_deg
    """

    def __init__(self, ok, code="OK", reason="", state="", **data):
        self.ok = bool(ok)
        self.code = code
        self.reason = reason
        self.state = state
        self.data = data

    def __bool__(self):
        return self.ok

    def __getattr__(self, name):            # only called when the normal lookup fails
        data = self.__dict__.get("data", {})
        if name in data:
            return data[name]
        raise AttributeError(f"this result has no '{name}' (available: {', '.join(sorted(data)) or 'none'})")

    def __repr__(self):
        extra = "".join(f", {k}={v!r}" for k, v in self.data.items())
        return f"Result(ok={self.ok}, code={self.code!r}, reason={self.reason!r}, state={self.state!r}{extra})"

    def to_dict(self):
        return {"ok": self.ok, "code": self.code, "reason": self.reason, "state": self.state, "data": self.data}

    @classmethod
    def from_dict(cls, d):
        return cls(d.get("ok", False), d.get("code", "INTERNAL"), d.get("reason", ""), d.get("state", ""),
                   **(d.get("data") or {}))
