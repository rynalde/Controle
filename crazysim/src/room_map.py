"""The room's base station map (config/lighthouse.yaml): read it from a drone, compare it, write it."""
import threading
import time

import numpy as np

from cflib.crazyflie.mem import LighthouseMemHelper, MemoryElement
from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager, LighthouseConfigWriter

from drone import ROOT

ROOM_MAP = ROOT / 'config' / 'lighthouse.yaml'   # the room's base station map, the same for every drone


def read_map(cf):
    """The drone's base station geometry and calibration (valid entries only)."""
    end = time.time() + 5.0
    while not cf.mem.get_mems(MemoryElement.TYPE_LH):  # the memory list arrives after connecting
        if time.time() > end:
            raise RuntimeError("Lighthouse deck memory not found: is the deck mounted?")
        time.sleep(0.05)
    helper, result = LighthouseMemHelper(cf), []
    for read in (helper.read_all_geos, helper.read_all_calibs):
        done, data = threading.Event(), {}
        read(lambda d: (data.update(d), done.set()))
        if not done.wait(10.0):
            raise RuntimeError("Timeout while reading the base station map from the drone.")
        result.append({bs: item for bs, item in data.items() if item.valid})
    return result


def write_map(cf, geos, calibs=None):
    """Write the geometry (and calibration, if given) to the drone and save it to flash (survives power-off),
    with Bitcraze's writer. Without calibration the drone keeps what it received from the base stations."""
    # cflib assumes 16 slots; the deck has fewer (bsAvailable = 0b1111 -> 4) and writing the others fails.
    slots = int(cf.param.get_value('lighthouse.bsAvailable')).bit_length()
    done, ok, saved = threading.Event(), [], []

    def on_persist(packet):  # cflib's writer ignores the drone's "saved to flash" result; keep it
        if packet.type == cf.loc.LH_PERSIST_DATA:
            saved.append(packet.data)

    cf.loc.receivedLocationPacket.add_callback(on_persist)
    try:
        LighthouseConfigWriter(cf, nr_of_base_stations=slots).write_and_store_config(
            lambda success: (ok.append(success), done.set()), geos=geos, calibs=calibs)
        if not done.wait(15.0):
            raise RuntimeError("Writing the base station map to the drone timed out.")
    finally:
        cf.loc.receivedLocationPacket.remove_callback(on_persist)
    if not ok[0] or not saved or not saved[0]:
        raise RuntimeError("The drone reported a failure while saving the base station map.")


def same_map(drone, room):
    """True if the drone has exactly the room's base stations, each within 1 mm / 0.001 of rotation
    (the drone stores float32, so an exact match is not possible)."""
    return drone.keys() == room.keys() and all(
        np.allclose(drone[bs].origin, geo.origin, atol=1e-3)
        and np.allclose(drone[bs].rotation_matrix, geo.rotation_matrix, atol=1e-3) for bs, geo in room.items())


def use_room_map(cf):
    """Give the drone the room map if its own map differs (written only then, to spare the flash)."""
    try:
        room, room_calibs, _system_type = LighthouseConfigFileManager.read(str(ROOM_MAP))
    except Exception as e:
        raise RuntimeError(f"No room map in config/lighthouse.yaml ({e}). Save the map of a drone whose square "
                           "flight went right: python3 tools/lh_geometry.py <its radio://...> --save")

    def has_room_map(drone_geos, drone_calibs):  # calibration compared by base station uid
        return same_map(drone_geos, room) and \
            {bs: c.uid for bs, c in drone_calibs.items()} == {bs: c.uid for bs, c in room_calibs.items()}

    if has_room_map(*read_map(cf)):
        print("Base station map: the room map.")
        return
    print("Base station map differs from the room map: copying config/lighthouse.yaml to the drone ...")
    write_map(cf, room, room_calibs)  # as Bitcraze's examples/lighthouse/upload_geos.py: geometry + calibration
    if not has_room_map(*read_map(cf)):
        raise RuntimeError("The base station map read back from the drone is not the room map.")
    print("Base station map: the room map (written, read back and saved to flash).")
