"""RS_* dialect round-trips through the generated Python codec (same XML the C++ core uses)."""
from rs_common.protocol import DeliveryPhase, deg_to_e7, e7_to_deg, new_mavlink


def _roundtrip(msg):  # encode with one endpoint, decode with another
    tx = new_mavlink(11)
    rx = new_mavlink(255, 190)
    buf = msg.pack(tx)
    out = rx.parse_buffer(buf)
    assert out is not None and len(out) == 1
    return out[0]


def test_target_report_roundtrip_keeps_track_identity():
    tx = new_mavlink(1)
    msg = tx.rs_target_report_encode(1_700_000_000_000_000, deg_to_e7(-35.3632), deg_to_e7(149.1652), 7, 180, 82,
                                     1, 0, 42, 3)

    got = _roundtrip(msg)

    assert (got.get_type(), got.track_id, got.n_obs, got.report_seq) == ("RS_TARGET_REPORT", 42, 3, 7)
    assert abs(e7_to_deg(got.lat) - -35.3632) < 1e-7


def test_delivery_task_roundtrip():
    tx = new_mavlink(255, 190)
    msg = tx.rs_delivery_task_encode(9001, deg_to_e7(-35.3631), deg_to_e7(149.1653), 4, 50, 140, 300, 11, 255, 0)

    got = _roundtrip(msg)

    assert (got.task_id, got.target_id, got.drop_alt_dm, got.cruise_alt_dm, got.target_system) == (9001, 4, 50, 140, 11)


def test_delivery_status_roundtrip():
    tx = new_mavlink(11)
    msg = tx.rs_delivery_status_encode(9001, DeliveryPhase.RELEASED, 0b10, 0)

    got = _roundtrip(msg)

    assert (got.task_id, DeliveryPhase(got.phase), got.kits) == (9001, DeliveryPhase.RELEASED, 2)


def test_module_status_roundtrip():
    tx = new_mavlink(11)
    msg = tx.rs_module_status_encode(120, 100, 2, 0b1011, 3)

    got = _roundtrip(msg)

    assert (got.uptime_s, got.role, got.health, got.state) == (120, 2, 0b1011, 3)
