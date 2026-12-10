from gimbal_hmi.geometry import plan_servo_return_zero, theta_to_counts


def _plan(**overrides):
    args = dict(
        connected=True,
        armed=True,
        platform_state="online",
        zero_set=True,
        target_reg=128,
        zero_counts=1000,
        counts_per_rev=4096,
    )
    args.update(overrides)
    return plan_servo_return_zero(**args)


def test_return_zero_uses_this_gimbal_zero_counts_not_2048():
    assert theta_to_counts(0, 1000, 4096) == 1000
    assert theta_to_counts(0, 3000, 4096) == 3000
    planned, reason = _plan()
    assert reason is None
    assert planned == {"theta_deg": 0, "counts": 1000, "target_reg": 128}
    assert planned["counts"] != 2048


def test_return_zero_refuses_until_ready():
    cases = [
        (dict(connected=False), "未连接"),
        (dict(armed=False), "请先解锁"),
        (dict(platform_state="absent"), "未接入"),
        (dict(platform_state="fault"), "异常"),
        (dict(target_reg=None), "未配置"),
        (dict(zero_counts=None), "未配置"),
        (dict(counts_per_rev=None), "未配置"),
        (dict(counts_per_rev=0), "未配置"),
        (dict(zero_set=False), "请先设置零位"),
        (dict(zero_counts=-1), "0–65535"),
        (dict(zero_counts=65536), "0–65535"),
    ]
    for overrides, snippet in cases:
        planned, reason = _plan(**overrides)
        assert planned is None
        assert reason is not None and snippet in reason
        assert "武装" not in reason
