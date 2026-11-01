"""API lifecycle: creating a socket does not create another simulation."""

from __future__ import annotations

from fastapi.testclient import TestClient

from backend.app import app


def test_health_and_scenario_list():
    with TestClient(app) as client:
        health = client.get("/api/v1/health")
        assert health.status_code == 200
        scenarios = client.get("/api/v1/scenarios")
        assert any(item["id"] == "hover" for item in scenarios.json())


def test_simulation_snapshot_and_websocket_reuse_the_same_world():
    with TestClient(app) as client:
        created = client.post("/api/v1/simulations", json={"scenario": "hover"})
        assert created.status_code == 200
        simulation_id = created.json()["simulation_id"]
        state = client.get(f"/api/v1/simulations/{simulation_id}/state")
        assert abs(state.json()["position"][2] - 1.2) < 1e-6
        with client.websocket_connect(f"/api/v1/simulations/{simulation_id}/stream") as socket:
            initial = socket.receive_json()
        assert initial["type"] == "initial_snapshot"
        assert initial["simulation_id"] == simulation_id
        again = client.get(f"/api/v1/simulations/{simulation_id}/state")
        assert again.json()["step_index"] == state.json()["step_index"]
        client.delete(f"/api/v1/simulations/{simulation_id}")
