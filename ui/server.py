"""
FxUAV Operator UI Server (Phase 1 + Phase 2)

FastAPI app exposing:
  REST:
    GET  /api/fleet                              – full fleet state
    GET  /api/mesh                               – mesh health
    GET  /api/missions                           – all mission states
    GET  /api/conflicts                          – active conflicts
    POST /api/command/{drone_id}                 – send command to drone
    POST /api/mission/{drone_id}                 – upload mission
    POST /api/emergency/{action}                 – hold_all | rtl_all | land_all
    POST /api/role/{drone_id}                    – change drone role
    POST /api/launch/{drone_id}                  – request launch

    Phase 2:
    GET  /api/patrol/zones                       – all patrol zones + coverage
    GET  /api/patrol/suggestions                 – pending reassignment suggestions
    POST /api/patrol/suggest/{sid}/confirm       – operator confirms reassignment
    POST /api/patrol/suggest/{sid}/dismiss       – operator dismisses suggestion
    GET  /api/formation                          – current formation state
    POST /api/formation                          – set formation
    POST /api/formation/leader                   – change leader (operator confirm)
    GET  /api/corridors                          – active corridor reservations
    POST /api/reroute/{sid}/accept               – accept a reroute suggestion

  WebSocket:
    WS   /ws                                     – push real-time updates

UI does NOT contain mission, safety, or transport logic.
"""

import asyncio
import json
import logging
from typing import Any, Dict, List, Optional, Set, Tuple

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


class SetFormationRequest(BaseModel):
    formation_type: str                       # spread | leader_follow | relay_chain
    leader_id: str
    follower_ids: List[str] = []
    relay_id: Optional[str] = None
    offsets: Optional[Dict[str, List[float]]] = None   # drone_id → [north_m, east_m, alt_m]


class ChangeLeaderRequest(BaseModel):
    new_leader_id: str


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
    patrol_manager=None,
    formation_manager=None,
) -> FastAPI:
    app = FastAPI(title="FxUAV Swarm GCS", version="2.0.0-phase2")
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
        if patrol_manager is not None:
            await ws.send_text(json.dumps({
                "type": "zone_update",
                "zones": patrol_manager.get_all_zones(),
                "coverage": patrol_manager.get_coverage_status(),
            }))
        if formation_manager is not None:
            await ws.send_text(json.dumps({
                "type": "formation_update",
                "formation": formation_manager.get_formation(),
            }))
            await ws.send_text(json.dumps({
                "type": "corridor_update",
                "corridors": collision_manager.get_corridors(),
            }))

        try:
            while True:
                try:
                    text = await asyncio.wait_for(ws.receive_text(), timeout=30.0)
                    logger.debug("WS inbound: %s", text)
                except asyncio.TimeoutError:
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
        return JSONResponse(transport_adapter.get_all_node_health())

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

    # ══════════════════════════════════════════════════════════════════
    # Phase 2 – Patrol endpoints
    # ══════════════════════════════════════════════════════════════════

    @app.get("/api/patrol/zones")
    async def get_patrol_zones():
        if patrol_manager is None:
            return JSONResponse({"error": "patrol manager not available"}, status_code=503)
        return JSONResponse({
            "zones": patrol_manager.get_all_zones(),
            "coverage": patrol_manager.get_coverage_status(),
        })

    @app.get("/api/patrol/suggestions")
    async def get_patrol_suggestions():
        if patrol_manager is None:
            return JSONResponse({"error": "patrol manager not available"}, status_code=503)
        return JSONResponse({"suggestions": patrol_manager.get_pending_suggestions()})

    @app.post("/api/patrol/suggest/{suggestion_id}/confirm")
    async def confirm_patrol_suggestion(suggestion_id: str):
        if patrol_manager is None:
            return JSONResponse({"error": "patrol manager not available"}, status_code=503)
        ok = await patrol_manager.confirm_reassignment(suggestion_id)
        if not ok:
            return JSONResponse({"ok": False, "error": "suggestion not found"}, status_code=404)
        return {"ok": True, "suggestion_id": suggestion_id}

    @app.post("/api/patrol/suggest/{suggestion_id}/dismiss")
    async def dismiss_patrol_suggestion(suggestion_id: str):
        if patrol_manager is None:
            return JSONResponse({"error": "patrol manager not available"}, status_code=503)
        await patrol_manager.dismiss_suggestion(suggestion_id)
        return {"ok": True, "suggestion_id": suggestion_id}

    # ══════════════════════════════════════════════════════════════════
    # Phase 2 – Formation endpoints
    # ══════════════════════════════════════════════════════════════════

    @app.get("/api/formation")
    async def get_formation():
        if formation_manager is None:
            return JSONResponse({"error": "formation manager not available"}, status_code=503)
        return JSONResponse(formation_manager.get_formation())

    @app.post("/api/formation")
    async def set_formation(req: SetFormationRequest):
        if formation_manager is None:
            return JSONResponse({"error": "formation manager not available"}, status_code=503)

        # Convert offsets list → tuple
        offsets = None
        if req.offsets:
            offsets = {
                did: tuple(v) for did, v in req.offsets.items()
            }

        await formation_manager.set_formation(
            formation_type=req.formation_type,
            leader_id=req.leader_id,
            follower_ids=req.follower_ids,
            relay_id=req.relay_id,
            offsets=offsets,
        )
        await broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": (
                f"Formation set: {req.formation_type.upper()} "
                f"| leader={req.leader_id}"
                + (f" | relay={req.relay_id}" if req.relay_id else "")
            ),
        })
        return {"ok": True, "formation": formation_manager.get_formation()}

    @app.post("/api/formation/leader")
    async def change_leader(req: ChangeLeaderRequest):
        if formation_manager is None:
            return JSONResponse({"error": "formation manager not available"}, status_code=503)
        await formation_manager.change_leader(req.new_leader_id)
        return {"ok": True, "new_leader": req.new_leader_id}

    # ══════════════════════════════════════════════════════════════════
    # Phase 2 – Corridor / reroute endpoints
    # ══════════════════════════════════════════════════════════════════

    @app.get("/api/corridors")
    async def get_corridors():
        return JSONResponse({"corridors": collision_manager.get_corridors()})

    @app.post("/api/reroute/{suggestion_id}/accept")
    async def accept_reroute(suggestion_id: str):
        """
        Operator accepts a reroute suggestion.
        In Phase 2, the drone that triggered the suggestion will auto-accept
        after auto_accept_after_s, but the operator can confirm early here.
        """
        await broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": f"Reroute suggestion {suggestion_id} accepted by operator",
        })
        return {"ok": True, "suggestion_id": suggestion_id}

    return app
