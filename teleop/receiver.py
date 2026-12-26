"""PICO receiver ported from the local ece2b9b phase5_pico, including IP filtering."""
from contextvars import ContextVar
import math
import time
from uuid import uuid4

ASSET_ROUTE = "/robot_assets/{file_path:path}"
SESSION = ContextVar("pico_socket")


class Session:
    """Per-connection clock. Compare elapsed times, not unsynchronized wall clocks."""

    def __init__(self):
        self.id = uuid4().hex
        self.received = 0.0
        self.last_ms = 0.0
        self.best_offset_ms = math.inf
        self.dropped = 0

    def accept(self, timestamp):
        if (type(timestamp) not in (float, int) or not 0 < timestamp < 1e15
                or timestamp <= self.last_ms):
            self.dropped += 1
            return False
        self.last_ms = timestamp
        offset = self.received * 1000 - timestamp
        self.best_offset_ms = min(self.best_offset_ms, offset)
        if offset - self.best_offset_ms > 200:
            self.dropped += 1
            return False
        return True


class SocketSession:
    """Keep the server's connection identity through TeleopXR's synchronous callback."""

    def __init__(self, app, peer, disconnected):
        self.app, self.peer, self.disconnected = app, peer, disconnected

    async def __call__(self, scope, receive, send):
        # Limit the optional single-headset deployment to the configured peer.
        peer = self.peer
        if peer and scope["type"] in ("http", "websocket") and (scope.get("client") or ("",))[0] != peer:
            if scope["type"] == "websocket":
                await send({"type": "websocket.close", "code": 1008})
            else:
                await send({"type": "http.response.start", "status": 403, "headers": []})
                await send({"type": "http.response.body", "body": b"Only the configured PICO may connect."})
            return
        if scope["type"] != "websocket":
            return await self.app(scope, receive, send)
        session = Session()
        token = SESSION.set(session)

        async def timestamped_receive():
            event = await receive()
            session.received = time.monotonic()
            return event

        try:
            await self.app(scope, timestamped_receive, send)
        finally:
            self.disconnected(session.id)
            SESSION.reset(token)


def create_teleop(host, port, urdf, peer, controller):
    from fastapi import HTTPException
    from fastapi.responses import Response
    from fastapi.routing import APIRoute
    from teleop_xr import Teleop
    from teleop_xr.config import RobotVisConfig, TeleopSettings

    class ControllerOnlyTeleop(Teleop):
        async def _start_video_session(self, websocket):
            # PICO rejects the empty WebRTC offer produced with no camera views.
            return

    # Optional optical passthrough: keep the existing controller receiver and
    # robot safety logic; send neither meshes nor a joint overlay to the HMD.
    no_model = urdf is None
    teleop = ControllerOnlyTeleop(TeleopSettings(
        host=host, port=port, input_mode="controller", camera_views={},
        robot_vis=None if no_model else RobotVisConfig(urdf_path="/robot_assets/robot.urdf"),
    ))
    teleop.app.add_middleware(SocketSession, peer=peer, disconnected=controller.disconnect)

    async def asset(file_path: str):
        if file_path == "robot.urdf" and urdf is not None:
            return Response(urdf, media_type="application/xml")
        raise HTTPException(status_code=404)

    # A model consisting entirely of primitives never needs a filesystem handler.
    routes = teleop.app.router.routes
    matches = [i for i, r in enumerate(routes) if getattr(r, "path", None) == ASSET_ROUTE]
    if len(matches) > 1 or (not no_model and not matches):
        raise RuntimeError("Unexpected TeleopXR asset route")
    for i in matches:
        routes[i] = APIRoute(ASSET_ROUTE, asset, methods=["GET"])

    def incoming(_pose, data):
        session = SESSION.get()
        if session.accept(data.get("timestamp_unix_ms")):
            controller.receive(data, session.id, session.received)
        else:
            controller.dropped = session.dropped

    teleop.subscribe(incoming)
    return teleop
