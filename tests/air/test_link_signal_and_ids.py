"""Wi-Fi level reading and the GCS ID rs_air listens to and relays."""
from types import SimpleNamespace

import pytest
from fake_fc import FakeFc
from rs_air.agent import Agent
from rs_air.fc.mavlink import MavlinkFci
from rs_air.link import RouterLink
from rs_air.store import StateStore
from rs_air.wifi import read_wifi_dbm
from rs_common.config import AirConfig
from rs_common.protocol import new_mavlink
from test_survey_and_agent import FRAME, ORIGIN, SCOUT, Clock, FakeLink, FixedSource

HEADER = ("Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE\n"
          " face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22\n")


@pytest.mark.parametrize(("body", "dbm"), [
    (" wlan0: 0000   55.  -55.  -256        0      0      0      0      0        0\n", -55.0),
    (("  mon0: 0000    0.    0.     0        0      0      0      0      0        0\n"
      " wlan1: 0000   40.  -70.  -256        0      0      0      0      0        0\n"), -70.0),
    (" wlan0: 0000   60    190     0        0      0      0      0      0        0\n", None),  # relative scale
    (" wlan0: garbage\n", None),
    ("", None),
])
def test_wifi_level_is_read_from_the_kernel_table(tmp_path, body, dbm):
    f = tmp_path / "wireless"
    f.write_text(HEADER + body)

    assert read_wifi_dbm(f) == dbm


def test_missing_kernel_table_means_unknown(tmp_path):
    assert read_wifi_dbm(tmp_path / "none") is None


@pytest.mark.parametrize(("level", "sent"), [(-61.0, [("WIFI_RSSI", -61.0)]), (None, [])])
def test_agent_sends_the_wifi_level_with_its_status(level, sent):
    link = FakeLink()
    agent = Agent(SCOUT, AirConfig(), FRAME, FakeFc(), link, StateStore(None), Clock(), lambda: 0.0,
                  frame_source=FixedSource([]), wifi_dbm=lambda: level)

    agent.tick()

    assert [(m.name, m.value) for m in link.sent if m.get_type() == "NAMED_VALUE_FLOAT"] == sent


@pytest.mark.parametrize(("sender", "heard"), [(254, True), (255, False)])
def test_router_link_listens_to_the_configured_gcs_id(sender, heard):
    fci = SimpleNamespace(observers=[])
    link = RouterLink(fci, clock=lambda: 7.0, gcs_sysid=254)
    got = []
    link.on_gcs_message(got.append)
    task = new_mavlink(254).rs_target_ack_encode(1, 2, 3, 1, 0)
    msg = new_mavlink(1).parse_buffer(task.pack(new_mavlink(sender, 190)))[0]

    fci.observers[0](msg)

    assert bool(got) is heard
    assert (link.last_gcs_rx == 7.0) is heard


def test_relayed_gcs_heartbeat_has_the_configured_gcs_id():
    fci = MavlinkFci("udpout:127.0.0.1:9", 1, ORIGIN, gcs_sysid=254)
    sent = []
    fci.conn.write = sent.append
    try:
        fci.proxy_gcs_heartbeat()
        fci.companion_heartbeat()
    finally:
        fci.conn.close()

    assert [new_mavlink(1).parse_buffer(bytes(b))[0].get_srcSystem() for b in sent] == [254, 1]
