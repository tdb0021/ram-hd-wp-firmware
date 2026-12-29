#!/usr/bin/env python3
"""Synthetic host tests for the Ram HD ramped WP firmware."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
HARNESS_SRC = os.path.join(HERE, "harness_ramped.c")
HARNESS_BIN = os.path.join(HERE, "h_ramped")

TARGET_RAW = 8320  # 65.0 kph * 128
MPH_TO_RAW = 1.609344 * 128.0
EXPECTED_RATE_MPH_S = 80.0
RATE_TOL = 0.05  # +/-5%
MAX_STEP_RAW = 330  # per 50 Hz frame

results = {}


def P(*args):
    print(" ".join(str(x) for x in args), flush=True)


def fca_crc(data):
    checksum = 0xFF
    for j in range(len(data) - 1):
        curr = data[j]
        shift = 0x80
        for _ in range(8):
            bit_sum = curr & shift
            temp = checksum & 0x80
            if bit_sum:
                bit_sum = 0x1C
                if temp:
                    bit_sum = 1
                checksum = (checksum << 1) & 0xFF
                temp2 = checksum | 1
                bit_sum ^= temp2
            else:
                if temp:
                    bit_sum = 0x1D
                checksum = (checksum << 1) & 0xFF
                bit_sum ^= checksum
            checksum = bit_sum
            shift >>= 1
    return (~checksum) & 0xFF


def mk_11c(raw_spd, ctr, b0_3=(0, 0, 0, 0)):
    raw_spd = int(round(raw_spd)) & 0xFFFF
    d = [b0_3[0], b0_3[1], b0_3[2], b0_3[3], (raw_spd >> 8) & 0xFF, raw_spd & 0xFF, (ctr & 0xF) << 4, 0]
    d[7] = fca_crc(d)
    return bytes(d).hex()


def mk_276(ctrl_bit, torq, req, ctr):
    torq = int(torq) & 0x7FF
    d = [
        0x00,
        (torq >> 8) & 0x07,
        torq & 0xFF,
        ctrl_bit & 0x07,
        0x01 if req else 0x00,
        0x00,
        (ctr & 0xF) << 4,
        0,
    ]
    d[7] = fca_crc(d)
    return bytes(d).hex()


def raw_of_11c(h):
    return (int(h[8:10], 16) << 8) | int(h[10:12], 16)


def parse_276(h):
    b = bytes.fromhex(h)
    torq = ((b[1] & 0x07) << 8) | b[2]
    ctrl = b[3] & 0x07
    req = b[4] & 0x01
    crc_valid = fca_crc(b) == b[7]
    return dict(ctrl=ctrl, torq=torq, req=req, b4=b[4], b5=b[5], ctr=b[6] >> 4, crc_ok=crc_valid)


def parse_4ff(h):
    if h == "-":
        return None
    b = bytes.fromhex(h)
    assert len(b) == 4
    return dict(magic=b[0], state=b[1], spd_raw=(b[2] << 8) | b[3])


def build_harness():
    subprocess.run(
        ["gcc", "-O2", "-Wall", "-Wextra", "-o", HARNESS_BIN, HARNESS_SRC],
        check=True,
        cwd=REPO,
    )


def run_harness(lines):
    data = "".join(lines)
    proc = subprocess.run([HARNESS_BIN], input=data, capture_output=True, text=True, check=True)
    return [line.split() for line in proc.stdout.splitlines()]


def check_common_invariants(rows, label, expect_no_steps=True):
    crc_bad = 0
    req_leaked = 0
    bad_4ff = 0
    below_real = 0
    max_step = 0
    prev_fwd = None
    prev_real = None
    ctr_bad = 0
    n_11c = 0
    n_276 = 0
    for r in rows:
        addr = int(r[1])
        st = int(r[3])
        inh = r[4]
        outh = r[5]
        crc_ok = int(r[6])
        w4 = parse_4ff(r[7])
        if addr == 284:
            n_11c += 1
            if crc_ok != 1:
                crc_bad += 1
            if outh[:8] != inh[:8] or outh[12:14] != inh[12:14]:
                ctr_bad += 1
            real_r = raw_of_11c(inh)
            fwd_r = raw_of_11c(outh)
            if fwd_r < real_r:
                below_real += 1
            if prev_fwd is not None and expect_no_steps:
                real_delta = abs(real_r - prev_real)
                fwd_delta = abs(fwd_r - prev_fwd)
                if fwd_delta > max(MAX_STEP_RAW, real_delta):
                    max_step = max(max_step, fwd_delta)
            prev_fwd = fwd_r
            prev_real = real_r
            if w4 is None or w4["magic"] != 0xA5 or w4["state"] != st or w4["spd_raw"] != fwd_r:
                bad_4ff += 1
        elif addr == 630:
            n_276 += 1
            if crc_ok != 1:
                crc_bad += 1
            p_out = parse_276(outh)
            if p_out["req"] != 0:
                req_leaked += 1
            if w4 is not None:
                if w4["magic"] != 0xA5 or w4["state"] != st:
                    bad_4ff += 1
    ok = crc_bad == 0 and req_leaked == 0 and bad_4ff == 0 and below_real == 0 and max_step == 0 and ctr_bad == 0
    if not ok:
        P(
            f"  [INVARIANT FAIL {label}] crc_bad={crc_bad} req_leaked={req_leaked} "
            f"bad_4ff={bad_4ff} below_real={below_real} max_step={max_step} ctr_bad={ctr_bad}"
        )
    return ok, dict(n_11c=n_11c, n_276=n_276)


def gen_stream(steps):
    lines = []
    t = 0.0
    c11 = 0
    c27 = 0
    for n_frames, spd, req, ctrl, torq, send_276 in steps:
        for i in range(n_frames):
            mph = spd(i) if callable(spd) else spd
            raw = int(round(mph * MPH_TO_RAW))
            if send_276:
                lines.append(f"{t:.6f} 0 630 {mk_276(ctrl, torq, req, c27)}\n")
                c27 = (c27 + 1) & 0xF
            lines.append(f"{t + 0.0005:.6f} 0 284 {mk_11c(raw, c11)}\n")
            c11 = (c11 + 1) & 0xF
            t += 0.02
    return lines


def main():
    build_harness()
    P("=== Synthetic scenarios ===")

    # Engage at 0 mph, 25 mph, and 50 mph
    for mph in (0.0, 25.0, 50.0):
        stream = gen_stream([
            (25, mph, 0, 0, 1024, True),
            (150, mph, 1, 0, 1024, True),
            (150, mph, 0, 0, 1024, True),
        ])
        rows = run_harness(stream)
        inv_ok, _ = check_common_invariants(rows, f"engage_{int(mph)}mph")
        r11 = [r for r in rows if int(r[1]) == 284]
        up_rows = [r for r in r11 if int(r[3]) == 1]
        ready_rows = [r for r in r11 if int(r[3]) == 2]
        down_rows = [r for r in r11 if int(r[3]) == 3]

        if mph >= 40.4:
            ok = (
                inv_ok
                and len(up_rows) == 0
                and len(down_rows) == 0
                and len(ready_rows) == 150
                and all(raw_of_11c(r[5]) == raw_of_11c(r[4]) for r in r11)
            )
            results[f"engage_{int(mph)}mph"] = ok
            P(
                f"  Engage at {mph:.0f} mph: immediate READY ({len(ready_rows)} frames), "
                f"0 ramp-up/down frames, real speed passed through -> {'PASS' if ok else 'FAIL'}"
            )
        else:
            i_start = next(i for i, r in enumerate(r11) if int(r[3]) == 1)
            i_ready = next(i for i, r in enumerate(r11) if int(r[3]) == 2)
            dt_up = float(r11[i_ready][0]) - float(r11[i_start - 1][0])
            dv_up_mph = (raw_of_11c(r11[i_ready][5]) - raw_of_11c(r11[i_start - 1][5])) / MPH_TO_RAW
            rate_up = dv_up_mph / dt_up

            i_dstart = next(i for i, r in enumerate(r11) if int(r[3]) == 3)
            i_idle2 = next(i for i in range(i_dstart, len(r11)) if int(r11[i][3]) == 0)
            dt_dn = float(r11[i_idle2][0]) - float(r11[i_dstart - 1][0])
            dv_dn_mph = (raw_of_11c(r11[i_dstart - 1][5]) - raw_of_11c(r11[i_idle2][5])) / MPH_TO_RAW
            rate_dn = dv_dn_mph / dt_dn

            rate_up_ok = abs(rate_up - EXPECTED_RATE_MPH_S) / EXPECTED_RATE_MPH_S <= RATE_TOL
            rate_dn_ok = abs(rate_dn - EXPECTED_RATE_MPH_S) / EXPECTED_RATE_MPH_S <= RATE_TOL
            hold_ok = all(raw_of_11c(r[5]) == TARGET_RAW for r in ready_rows)
            expected_dt = 0.50 if mph == 0.0 else 0.20
            time_ok = abs(dt_up - expected_dt) <= 0.021 and abs(dt_dn - expected_dt) <= 0.021
            ok = inv_ok and rate_up_ok and rate_dn_ok and hold_ok and time_ok and len(ready_rows) > 0
            results[f"engage_{int(mph)}mph"] = ok
            P(
                f"  Engage at {mph:.0f} mph: ramp-up {dt_up:.2f}s ({rate_up:.2f} mph/s), "
                f"held 65.0 kph ({len(ready_rows)} frames), ramp-down {dt_dn:.2f}s ({rate_dn:.2f} mph/s) "
                f"-> {'PASS' if ok else 'FAIL'}"
            )

    # Request held through a stop (50 mph -> 0 mph stop -> 20 mph)
    def stop_profile(i):
        if i < 100:
            return 50.0 * (1.0 - i / 100.0)
        if i < 150:
            return 0.0
        return 20.0 * ((i - 150) / 50.0)

    stream_stop = gen_stream([
        (10, 50.0, 0, 0, 1024, True),
        (200, stop_profile, 1, 2, 1060, True),
        (120, 20.0, 0, 0, 1024, True),
    ])
    rows = run_harness(stream_stop)
    inv_ok, _ = check_common_invariants(rows, "held_through_stop")
    r11 = [r for r in rows if int(r[1]) == 284]
    eng = r11[10:210]
    all_ready = all(int(r[3]) == 2 for r in eng)
    all_ge_65 = all(raw_of_11c(r[5]) == max(raw_of_11c(r[4]), TARGET_RAW) for r in eng)
    stopped_frames = [r for r in eng if raw_of_11c(r[4]) == 0]
    stop_ok = len(stopped_frames) == 51 and all(raw_of_11c(r[5]) == TARGET_RAW for r in stopped_frames)
    ok = inv_ok and all_ready and all_ge_65 and stop_ok
    results["held_through_stop"] = ok
    P(
        f"  Request held through stop (50->0->20 mph): READY on all {len(eng)} engaged frames, "
        f"held 65.0 kph on all {len(stopped_frames)} stopped frames -> {'PASS' if ok else 'FAIL'}"
    )

    # Release with LKAS_CONTROL_BIT still on, then off
    stream_rel = gen_stream([
        (10, 25.0, 0, 0, 1024, True),
        (60, 25.0, 1, 0, 1024, True),
        (20, 25.0, 1, 2, 1080, True),
        (25, 25.0, 0, 2, 1080, True),
        (80, 25.0, 0, 0, 1024, True),
    ])
    rows = run_harness(stream_rel)
    inv_ok, _ = check_common_invariants(rows, "release_ctrl_on_then_off")
    r11 = [r for r in rows if int(r[1]) == 284]
    r276 = [r for r in rows if int(r[1]) == 630]
    hold_window = r11[90:115]
    hold_276 = r276[90:115]
    after_off = r11[115:]
    still_ready = all(int(r[3]) == 2 and raw_of_11c(r[5]) == TARGET_RAW for r in hold_window)
    steer_kept = all(parse_276(r[5])["ctrl"] == 2 and parse_276(r[5])["torq"] == 1080 for r in hold_276)
    ramped_down = (
        int(after_off[0][3]) == 3
        and int(after_off[-1][3]) == 0
        and raw_of_11c(after_off[-1][5]) == raw_of_11c(after_off[-1][4])
    )
    ok = inv_ok and still_ready and steer_kept and ramped_down
    results["release_ctrl_on_then_off"] = ok
    P(
        f"  Release with ctrl bit on then off: held READY+65kph during 25 ctrl=2 frames ({still_ready}), "
        f"steer intact ({steer_kept}), ramped down after ctrl=0 ({ramped_down}) -> {'PASS' if ok else 'FAIL'}"
    )

    # Re-request during ramp-down
    stream_rereq = gen_stream([
        (10, 0.0, 0, 0, 1024, True),
        (115, 0.0, 1, 0, 1024, True),
        (10, 0.0, 0, 0, 1024, True),
        (60, 0.0, 1, 0, 1024, True),
        (120, 0.0, 0, 0, 1024, True),
    ])
    rows = run_harness(stream_rereq)
    inv_ok, _ = check_common_invariants(rows, "rerequest_mid_rampdown")
    r11 = [r for r in rows if int(r[1]) == 284]
    mid_spd_before = raw_of_11c(r11[134][5])
    mid_spd_after = raw_of_11c(r11[135][5])
    re_ready_idx = next(i for i in range(135, 195) if int(r11[i][3]) == 2)
    ok = (
        inv_ok
        and int(r11[134][3]) == 3
        and int(r11[135][3]) == 1
        and (mid_spd_after - mid_spd_before) == MAX_STEP_RAW
        and raw_of_11c(r11[re_ready_idx][5]) == TARGET_RAW
        and int(r11[-1][3]) == 0
    )
    results["rerequest_mid_rampdown"] = ok
    P(
        f"  Re-request mid ramp-down: turned around at {mid_spd_before / 128:.1f} kph -> "
        f"{mid_spd_after / 128:.1f} kph (+{mid_spd_after - mid_spd_before} raw), "
        f"reached READY in {re_ready_idx - 134} frames -> {'PASS' if ok else 'FAIL'}"
    )

    # Stale 0x276
    stream_stale = gen_stream([
        (10, 20.0, 0, 0, 1024, True),
        (70, 20.0, 1, 0, 1024, True),
        (20, 20.0, 1, 2, 1070, True),
        (120, 20.0, 0, 0, 1024, False),
    ])
    rows = run_harness(stream_stale)
    inv_ok, _ = check_common_invariants(rows, "stale_276")
    r11 = [r for r in rows if int(r[1]) == 284]
    i_rdown = next(i for i in range(100, len(r11)) if int(r11[i][3]) == 3)
    timeout_s = float(r11[i_rdown][0]) - float(r11[99][0])
    i_idle_end = next(i for i in range(i_rdown, len(r11)) if int(r11[i][3]) == 0)
    ok = (
        inv_ok
        and (0.45 <= timeout_s <= 0.60)
        and int(r11[-1][3]) == 0
        and raw_of_11c(r11[-1][5]) == raw_of_11c(r11[-1][4])
    )
    results["stale_276"] = ok
    P(
        f"  Stale 0x276: timed out after {timeout_s:.2f}s ({i_rdown - 99} frames), "
        f"ramped smoothly back to 20 mph and IDLE at frame {i_idle_end} -> {'PASS' if ok else 'FAIL'}"
    )

    # Early steer frame during ramp gets neutralized
    stream_early = gen_stream([
        (10, 20.0, 0, 0, 1024, True),
        (80, 20.0, 1, 2, 1100, True),
        (40, 20.0, 0, 0, 1024, True),
    ])
    rows = run_harness(stream_early)
    inv_ok, _ = check_common_invariants(rows, "early_steer_neutralized")
    r276 = [r for r in rows if int(r[1]) == 630]
    eng_276 = r276[10:90]
    ramp_276 = [r for r in eng_276 if int(r[3]) != 2]
    ready_276 = [r for r in eng_276 if int(r[3]) == 2]
    all_neutral = all(
        parse_276(r[5])["ctrl"] == 0
        and parse_276(r[5])["torq"] == 1024
        and parse_276(r[5])["req"] == 0
        and parse_276(r[5])["crc_ok"]
        for r in ramp_276
    )
    all_passed_when_ready = all(
        parse_276(r[5])["ctrl"] == 2
        and parse_276(r[5])["torq"] == 1100
        and parse_276(r[5])["req"] == 0
        and parse_276(r[5])["crc_ok"]
        for r in ready_276
    )
    # 20 mph -> 65 kph at 330 raw/frame takes ceil((target-start)/step) frames
    expected_ramp = -(-(TARGET_RAW - int(round(20.0 * MPH_TO_RAW))) // MAX_STEP_RAW)
    ok = inv_ok and len(ramp_276) == expected_ramp and len(ready_276) > 20 and all_neutral and all_passed_when_ready
    results["early_steer_neutralized"] = ok
    P(
        f"  Early steer during ramp: {len(ramp_276)} ramping frames neutralized "
        f"(ctrl=0, torq=1024, req=0, CRC ok: {all_neutral}); {len(ready_276)} READY frames "
        f"passed with steer intact ({all_passed_when_ready}) -> {'PASS' if ok else 'FAIL'}"
    )

    # Neutralized 0x276 has the expected inactive steering payload
    test_stream = [
        f"0.000000 0 284 {mk_11c(20.0 * MPH_TO_RAW, 0)}\n",
        f"0.020000 0 630 {mk_276(2, 1120, 1, 1)}\n",
    ]
    r_match = [r for r in run_harness(test_stream) if int(r[1]) == 630][0]
    parsed = parse_276(r_match[5])
    ok_match = parsed["ctrl"] == 0 and parsed["torq"] == 1024 and parsed["req"] == 0 and parsed["crc_ok"]
    results["neutralized_inactive_payload"] = ok_match
    P(
        f"  Neutralized 0x276 payload: out={r_match[5]} ctrl={parsed['ctrl']} "
        f"torq={parsed['torq']} req={parsed['req']} crc_ok={parsed['crc_ok']} -> {'PASS' if ok_match else 'FAIL'}"
    )

    # Dynamic acceleration during ramp-up and ramp-down (never below real speed)
    stream_accel = gen_stream([
        (10, 10.0, 0, 0, 1024, True),
        (50, lambda i: min(50.0, 10.0 + i * 2.0), 1, 0, 1024, True),  # accelerate at 100 mph/s (> 80 mph/s ramp)
        (30, 50.0, 1, 2, 1050, True),
        (40, lambda i: 50.0 - i * 0.75, 1, 2, 1050, True),  # slow to 20 mph while held
        (30, lambda i: 20.0 + i * 0.5, 0, 0, 1024, True),  # release and accelerate into ramp-down
        (40, 35.0, 0, 0, 1024, True),
    ])
    rows = run_harness(stream_accel)
    inv_ok, _ = check_common_invariants(rows, "dynamic_accel_never_below_real")
    r11 = [r for r in rows if int(r[1]) == 284]
    never_below = all(raw_of_11c(r[5]) >= raw_of_11c(r[4]) for r in r11)
    ends_idle = int(r11[-1][3]) == 0 and raw_of_11c(r11[-1][5]) == raw_of_11c(r11[-1][4])
    ok = inv_ok and never_below and ends_idle
    results["dynamic_accel_never_below_real"] = ok
    P(
        f"  Dynamic accel during ramp-up/down: never below real ({never_below}), "
        f"ends IDLE ({ends_idle}) -> {'PASS' if ok else 'FAIL'}"
    )

    # No request bit: pass through 0x11C and 0x276, stay idle
    stream_idle = gen_stream([
        (40, 20.0, 0, 2, 1080, True),
    ])
    rows = run_harness(stream_idle)
    inv_ok, inv = check_common_invariants(rows, "no_request_passthrough", expect_no_steps=False)
    mod_11c = sum(1 for r in rows if int(r[1]) == 284 and r[5] != r[4])
    mod_276 = sum(1 for r in rows if int(r[1]) == 630 and r[5] != r[4])
    states = set(int(r[3]) for r in rows)
    ok = inv_ok and mod_11c == 0 and mod_276 == 0 and states == {0}
    results["no_request_passthrough"] = ok
    P(
        f"  No request bit: 0x11C={inv['n_11c']} (mod={mod_11c}), 0x276={inv['n_276']} "
        f"(mod={mod_276}), states={states} -> {'PASS' if ok else 'FAIL'}"
    )

    P("")
    P("RESULTS: " + ", ".join(f"{k}={'PASS' if v else 'FAIL'}" for k, v in results.items()))
    all_pass = all(results.values())
    P("ALL PASS" if all_pass else "SOME FAILED")
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
