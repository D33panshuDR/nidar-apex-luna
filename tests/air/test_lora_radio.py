"""LoRa radios: the localhost UDP simulation, and the tarang_core C API against tarang's module simulator."""
import pytest
from rs_air.lora.radio import DEFAULT_LIB, RadioError, TarangRadio, UdpSimRadio, open_radio, sim_eui

BASE = 47900  # far from the vehicle UDP ports and the e2e simulation (47000)


@pytest.fixture
def pair():
    root = UdpSimRadio(0, BASE, peers=(11, 12))
    drone = UdpSimRadio(11, BASE)
    other = UdpSimRadio(12, BASE)
    yield root, drone, other
    for r in (root, drone, other):
        r.close()


def drain(radio: UdpSimRadio, want: int = 1, tries: int = 200) -> list:
    out: list = []
    for _ in range(tries):  # localhost delivery is immediate but not synchronous with sendto
        out += radio.receive()
        if len(out) >= want:
            break
    return out


def test_drone_frame_reaches_the_root_with_the_sender_address(pair) -> None:
    root, drone, _ = pair

    drone.send(b"\x15hello")

    rx = drain(root)
    assert [(f.data, f.source) for f in rx] == [(b"\x15hello", sim_eui(11))]


def test_root_unicast_reaches_only_that_drone_without_an_address(pair) -> None:
    root, drone, other = pair

    root.send_to(b"cmd", sim_eui(11))

    assert [(f.data, f.source) for f in drain(drone)] == [(b"cmd", None)]
    assert drain(other, tries=20) == []


def test_root_broadcast_reaches_every_peer(pair) -> None:
    root, drone, other = pair

    root.send_to(b"beacon", None)

    assert [f.data for f in drain(drone)] == [b"beacon"]
    assert [f.data for f in drain(other)] == [b"beacon"]


def test_port_in_use_is_a_radio_error(pair) -> None:
    with pytest.raises(RadioError, match="cannot bind"):
        UdpSimRadio(11, BASE)


@pytest.mark.parametrize("device", ["sim:", "sim:abc"])
def test_bad_sim_device_is_a_radio_error(device: str) -> None:
    with pytest.raises(RadioError):
        open_radio(device, 11, {})


def test_missing_native_library_is_a_radio_error(tmp_path) -> None:
    with pytest.raises(RadioError, match="lora-native"):
        TarangRadio("/dev/null", lib_path=tmp_path / "missing.so")


needs_lib = pytest.mark.skipif(not DEFAULT_LIB.exists(), reason="build/lora-native/libtarang_c.so not built "
                                                                "(pixi run lora-native)")


@needs_lib
def test_tarang_simulator_echoes_a_sent_frame_through_the_c_api() -> None:
    r = TarangRadio("sim", {"role": "ROOT", "confirm": "0"}, simulate=True)

    ok = r.send(b"\x90\x0b\x01\x01\x07", dest=bytes.fromhex("3CC1F60500000002"))
    rx = []
    for _ in range(100):
        rx += r.receive()
        if rx:
            break
    r.close()

    assert ok
    assert [(f.data, f.source) for f in rx] == [(b"\x90\x0b\x01\x01\x07", bytes.fromhex("3CC1F60500000002"))]


@needs_lib
def test_tarang_refuses_an_unknown_setting() -> None:
    with pytest.raises(RadioError, match="refused settings"):
        TarangRadio("sim", {"no_such_setting": "1"}, simulate=True)
