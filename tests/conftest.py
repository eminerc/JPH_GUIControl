import pytest


@pytest.fixture(autouse=True)
def reset_server_state():
    """Reset server state between tests so mock patches are applied cleanly."""
    import server
    server.state._bus = None
    server.state.positions = {i: 2048 for i in server.SERVO_IDS}
    server.state.clients = []
    yield
    server.state._bus = None
    server.state.clients = []
