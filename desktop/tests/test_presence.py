from gimbal_hmi.presence import classify, command_block_reason, event_for_online_platforms
from gimbal_hmi.script import GimbalFacts, parse_script, preflight


def test_platform_classification():
    assert classify("online", "online") == "online"
    assert classify("offline", "offline") == "absent"
    assert classify("online", "offline") == "fault"
    assert classify("offline", "online") == "fault"
    assert classify("unknown", "offline") == "unknown"
    assert classify("offline", "unconfigured") == "unknown"
    assert command_block_reason(2, "absent") == "G2 未接入，不下发运动、校准或设置零位"
    assert command_block_reason(3, "fault") == "G3 只有一台设备应答，接线或站号异常，已锁定"
    assert command_block_reason(1, "online") is None
    assert command_block_reason(1, "unknown") is None


def test_sim_event_pairs_platforms():
    event = event_for_online_platforms({1, 3})
    assert event["online"] == [1, 11, 3, 13]
    assert event["offline"] == [2, 12, 4, 14]
    states = {item["gimbal"]: item["state"] for item in event["platforms"]}
    assert states == {1: "online", 2: "absent", 3: "online", 4: "absent"}
    assert event["probe"]["stepper_fc"] == 4
    assert event["probe"]["stepper_reg"] == 0x2F
    assert event["probe"]["servo_fc"] == 3


def test_script_rejects_offline_and_fault_platforms():
    script = parse_script("gscr 1\nHOME G2\nMOVE G4 rail=10\nWAIT_IDLE G1\n")
    facts = [GimbalFacts() for _ in range(4)]
    reason = preflight(
        script,
        facts,
        connected=True,
        armed=True,
        platforms={1: "online", 2: "absent", 3: "online", 4: "fault"},
    )
    assert reason == "G2 未接入、G4 异常，拒绝开始脚本"
    allowed = preflight(
        script,
        facts,
        connected=True,
        armed=True,
        platforms={1: "online", 2: "online", 3: "online", 4: "online"},
    )
    assert allowed != reason
    assert allowed is None or "拒绝开始脚本" not in allowed
