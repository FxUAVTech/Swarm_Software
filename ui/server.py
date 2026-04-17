"""
FxUAV Operator UI Server (Phase 1)

FastAPI app exposing:
  REST:
    GET  /api/fleet              – full fleet state
    GET  /api/mesh               – mesh health (link quality, last-seen, packet loss)
    GET  /api/missions           – all mission states
    GET  /api/conflicts          – active conflicts
    POST /api/command/{drone_id} – send command to drone
    POST /api/mission/{drone_id} – upload mission (JSON body)
    POST /api/emergency/{action} – hold_all | rtl_all | land_all
    POST /api/role/{drone_id}    – change drone role

  WebSocket:
    WS   /ws                     – push real-time updates (JSON messages)

UI does NOT contain mission, safety, or transport logic.
"""

import asyncio
import json
import logging
from typing import Any, Dict, Optional, Set

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from fastapi.responses import HTMLResponse, JSONResponse
from pydantic import BaseModel

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Pydantic request models
# ---------------------------------------------------------------------------

class CommandRequest(BaseModel):
    command: str
    params: Dict[str, Any] = {}
    priority: Optional[str] = None


class MissionRequest(BaseModel):
    waypoints: list


class RoleRequest(BaseModel):
    role: str
    reason: Optional[str] = None


# ---------------------------------------------------------------------------
# WebSocket connection manager
# ---------------------------------------------------------------------------

class ConnectionManager:
    def __init__(self):
        self._active: Set[WebSocket] = set()

    async def connect(self, ws: WebSocket) -> None:
        await ws.accept()
        self._active.add(ws)
        logger.info("WS client connected (total=%d)", len(self._active))

    def disconnect(self, ws: WebSocket) -> None:
        self._active.discard(ws)
        logger.info("WS client disconnected (total=%d)", len(self._active))

    async def broadcast(self, data: Dict[str, Any]) -> None:
        dead: Set[WebSocket] = set()
        payload = json.dumps(data)
        for ws in list(self._active):
            try:
                await ws.send_text(payload)
            except Exception:
                dead.add(ws)
        for ws in dead:
            self._active.discard(ws)


# ---------------------------------------------------------------------------
# App factory
# ---------------------------------------------------------------------------

def create_app(
    broker,
    fleet_manager,
    mission_manager,
    safety_engine,
    collision_manager,
    transport_adapter,
    static_dir: str,
) -> FastAPI:
    app = FastAPI(title="FxUAV Swarm GCS", version="1.0.0-phase1")
    ws_manager = ConnectionManager()

    # Mount static files
    app.mount("/static", StaticFiles(directory=static_dir), name="static")

    # ------------------------------------------------------------------
    # WebSocket push loop – broker → UI clients
    # ------------------------------------------------------------------

    @app.on_event("startup")
    async def _start_ws_pusher():
        async def _broker_to_ws(topic: str, data: Any) -> None:
            if isinstance(data, dict):
                await ws_manager.broadcast(data)
        broker.subscribe("ui_push", _broker_to_ws)

    # ------------------------------------------------------------------
    # WebSocket endpoint
    # ------------------------------------------------------------------

    @app.websocket("/ws")
    async def websocket_endpoint(ws: WebSocket):
        await ws_manager.connect(ws)
        # Send initial state on connect
        await ws.send_text(json.dumps({
            "type": "fleet_update",
            "drones": fleet_manager.get_fleet_dict(),
        }))
        await ws.send_text(json.dumps({
            "type": "mission_update",
            "missions": mission_manager.get_all_missions(),
        }))
        try:
            while True:
                # Accept any inbound messages from UI (future use)
                try:
                    text = await asyncio.wait_for(ws.receive_text(), timeout=30.0)
                    logger.debug("WS inbound: %s", text)
                except asyncio.TimeoutError:
                    # Send keepalive ping
                    await ws.send_text(json.dumps({"type": "ping"}))
        except WebSocketDisconnect:
            ws_manager.disconnect(ws)
        except Exception as exc:
            logger.error("WS error: %s", exc)
            ws_manager.disconnect(ws)

    # ------------------------------------------------------------------
    # REST: serve index.html at root
    # ------------------------------------------------------------------

    @app.get("/", response_class=HTMLResponse)
    async def index():
        with open(f"{static_dir}/index.html", "r", encoding="utf-8") as f:
            return f.read()

    # ------------------------------------------------------------------
    # REST: Fleet
    # ------------------------------------------------------------------

    @app.get("/api/fleet")
    async def get_fleet():
        return JSONResponse(fleet_manager.get_fleet_dict())

    # ------------------------------------------------------------------
    # REST: Mesh health
    # ------------------------------------------------------------------

    @app.get("/api/mesh")
    async def get_mesh():
        health = transport_adapter.get_all_node_health()
        return JSONResponse(health)

    # ------------------------------------------------------------------
    # REST: Missions
    # ------------------------------------------------------------------

    @app.get("/api/missions")
    async def get_missions():
        return JSONResponse(mission_manager.get_all_missions())

    # ------------------------------------------------------------------
    # REST: Active conflicts
    # ------------------------------------------------------------------

    @app.get("/api/conflicts")
    async def get_conflicts():
        return JSONResponse({
            "active_conflicts": collision_manager.get_active_conflicts(),
            "sector_map": collision_manager.get_sector_map(),
            "launch_queue": collision_manager.get_launch_queue(),
        })

    # ------------------------------------------------------------------
    # REST: Send command to drone
    # ------------------------------------------------------------------

    @app.post("/api/command/{drone_id}")
    async def send_command(drone_id: str, req: CommandRequest):
        from protocol.messages import Priority as P
        prio_map = {
            "emergency": P.EMERGENCY,
            "control": P.CONTROL,
            "mission": P.MISSION,
        }
        priority = prio_map.get(req.priority or "mission", P.MISSION)
        msg_id = await mission_manager.send_command(
            drone_id=drone_id,
            command=req.command,
            params=req.params,
            priority=priority,
        )
        await broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": f"CMD '{req.command}' → {drone_id}",
        })
        return {"ok": True, "msg_id": msg_id}

    # ------------------------------------------------------------------
    # REST: Upload mission to drone
    # ------------------------------------------------------------------

    @app.post("/api/mission/{drone_id}")
    async def upload_mission(drone_id: str, req: MissionRequest):
        mission = mission_manager.create_mission(drone_id, req.waypoints)
        await mission_manager.upload_mission(mission)
        return {"ok": True, "mission_id": mission.mission_id}

    # ------------------------------------------------------------------
    # REST: Emergency actions (fleet-wide)
    # ------------------------------------------------------------------

    @app.post("/api/emergency/{action}")
    async def emergency_action(action: str):
        if action == "hold_all":
            await safety_engine.emergency_hold_all("operator: hold all")
        elif action == "rtl_all":
            await safety_engine.emergency_rtl_all("operator: RTL all")
        elif action == "land_all":
            await safety_engine.emergency_land_all("operator: land all")
        else:
            return JSONResponse({"ok": False, "error": "unknown action"}, status_code=400)
        return {"ok": True, "action": action}

    # ------------------------------------------------------------------
    # REST: Change drone role
    # ------------------------------------------------------------------

    @app.post("/api/role/{drone_id}")
    async def set_role(drone_id: str, req: RoleRequest):
        from protocol.messages import RoleChangeMessage, Priority as P
        msg = RoleChangeMessage(
            source_id="GCS-001",
            target_id=drone_id,
            new_role=req.role,
            reason=req.reason or "operator role change",
            priority=P.CONTROL,
        )
        await broker.publish("transport_out", msg)
        fleet_manager.assign_role(drone_id, req.role)
        return {"ok": True}

    # ------------------------------------------------------------------
    # REST: Request launch for drone
    # ------------------------------------------------------------------

    @app.post("/api/launch/{drone_id}")
    async def request_launch(drone_id: str):
        can_launch, position = collision_manager.request_launch(drone_id)
        if can_launch:
            collision_manager.confirm_launched(drone_id)
            await mission_manager.send_command(drone_id, "arm", priority=0)
            await asyncio.sleep(0.3)
            await mission_manager.send_command(drone_id, "takeoff", priority=0)
        return {
            "ok": True,
            "can_launch_now": can_launch,
            "queue_position": position,
        }

    return app
