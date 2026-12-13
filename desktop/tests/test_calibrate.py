import json

from gimbal_hmi.link import SimLink


def test_one_gimbal_calibrate_does_not_move_the_others():
    lines = []
    sim = SimLink(lines.append)
    sim.armed = True
    sim.send({"cmd": "stepper", "gimbal": 1, "op": "calibrate", "dir": 0, "speed_rpm": 100})
    text = "\n".join(lines)
    payloads = [json.loads(line) for line in lines if line.startswith("{")]
    gimbals = {item.get("gimbal") for item in payloads}
    stations = {item.get("station") for item in payloads if "station" in item}
    assert gimbals == {1}
    assert stations <= {1, 11}
    assert 12 not in stations and 2 not in stations
    assert "请先设置零位" in text
    assert "servo_moved" in text
    assert all(item.get("servo_moved") is not True for item in payloads)


def test_set_center_is_only_the_selected_servo():
    lines = []
    sim = SimLink(lines.append)
    sim.armed = True
    sim.send({"cmd": "servo", "gimbal": 2, "op": "set_center"})
    payloads = [json.loads(line) for line in lines if line.startswith("{")]
    ack = next(item for item in payloads if item.get("op") == "set_center")
    assert ack["gimbal"] == 2
    assert ack["station"] == 12
    readback = next(item for item in payloads if item.get("evt") == "reg_read")
    assert readback["gimbal"] == 2
    assert readback["station"] == 12
    assert readback["reg"] == 257
    assert readback["values"] == [2048]
    assert all(item.get("gimbal") != 1 for item in payloads if item.get("op") == "set_center")
