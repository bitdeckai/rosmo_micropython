"""Thonny F5 only. Stop Swarm/WebServer first; never save as main.py.
Raise all wheels, use a current-limited supply and keep a physical cutoff ready.
Type TEST, then FR 10 for one wheel or ALL 14 for one four-wheel pulse. Q exits.
"""
import json
import time

from RosMo_Wheels import Wheels


ORDER = ("RL", "RR", "FL", "FR")
LEVELS = (10, 12, 14, 16, 18, 20)
PULSE_MS = 300


def pulse(drive, index, percent):
    if index not in range(4) or percent not in LEVELS:
        raise ValueError("Invalid wheel or duty")
    return _measure(drive, (index,), percent)[0][:4]


def _measure(drive, indices, percent):
    if drive.fault or (len(indices) > 1 and percent != 14):
        raise ValueError("Invalid pulse or driver fault")
    # Use the driver's calibrated inputs and 50 Hz legacy outputs, not its PID tick.
    wheels = drive._wheels
    baseline = [w.count for w in wheels]
    time.sleep_ms(200)
    if any(w.count != n for w, n in zip(wheels, baseline)):
        raise RuntimeError("Encoder changed at rest; check wheels and wiring")
    reasons = [""] * 4
    moving_samples = [0] * 4
    counts = [0] * 4
    first_ms = [None] * 4
    checkpoint = [0] * 4
    checkpoint_ms = None
    start = time.ticks_ms()
    try:
        for i in indices:
            wheels[i].pwm = percent / 100
            wheels[i].write()
        while True:
            remaining = PULSE_MS - time.ticks_diff(time.ticks_ms(), start)
            if remaining > 0:
                time.sleep_ms(min(10, remaining))
            for i, wheel in enumerate(wheels):
                delta = wheel.count - baseline[i]
                if i not in indices and delta:
                    reasons[indices[0]] = "OTHER_WHEEL"
                elif delta < counts[i]:
                    reasons[i] = "REVERSE"
                elif delta > counts[i]:
                    moving_samples[i] += 1
                    if first_ms[i] is None:
                        first_ms[i] = time.ticks_diff(time.ticks_ms(), start)
                counts[i] = delta
            elapsed = time.ticks_diff(time.ticks_ms(), start)
            if any(reasons) or elapsed >= PULSE_MS:
                break
            if checkpoint_ms is None and elapsed >= 200:
                checkpoint_ms = elapsed
                checkpoint[:] = counts
    finally:
        drive.stop()
    if drive.fault:
        raise RuntimeError("Motor stop failed: " + drive.fault)
    results = []
    for i in indices:
        reason = reasons[i]
        if not reason:
            if any(reasons):
                reason = "ABORTED"
            else:
                reason = "START" if moving_samples[i] >= 3 else ("TWITCH" if counts[i] else "NO_COUNTS")
        rpm = counts[i] * 60000 / (wheels[i].cpr * elapsed)
        results.append((reason, counts[i], elapsed, rpm, first_ms[i], checkpoint_ms, checkpoint[i]))
    return results


def result_line(name, percent, result):
    reason, count, ms, rpm = result[:4]
    line = "%s %d%%  %d ms  count=%d  avg=%.1f RPM  %s" % (
        name, percent, ms, count, rpm, reason)
    if len(result) > 4:
        first, sample_ms, sample_count = result[4:]
        line += "  first=" + ("--" if first is None else "%dms" % first)
        if sample_ms is not None:
            line += "  count@%dms=%d" % (sample_ms, sample_count)
    return line


def main():
    with open("swarm.json") as stream:
        config = json.load(stream)
    settings = config["wheels"]
    if (config.get("drive") is not True or config.get("encoder_only")
            or settings.get("layout") != "legacy"):
        raise ValueError("Requires confirmed legacy drive and calibrated encoders")
    print("BENCH ONLY: wheels raised, current limit, physical cutoff ready.")
    print("Stop Swarm/WebServer. No remote emergency stop during this test.")
    if input("Type TEST to confirm: ").strip() != "TEST":
        print("Cancelled")
        return
    drive = Wheels(settings, "pid")
    results = []
    try:
        print("At the first FR prompt, ALL 14 runs all four forward once (300 ms) and exits.")
        for name in ("FR", "RL", "RR", "FL"):
            suggested = LEVELS[0]
            commands = {"%s %d" % (name, level): level for level in LEVELS}
            while True:
                answer = input("%s: type %s %d or choose %s; S skip, Q quit: " %
                               (name, name, suggested, LEVELS)).strip().upper()
                if answer == "S":
                    break
                if answer == "Q":
                    print("Stopped")
                    return
                if answer == "ALL 14" and name == "FR" and not results:
                    samples = _measure(drive, range(4), 14)
                    for label, sample in zip(ORDER, samples):
                        results.append(result_line(label, 14, sample))
                    return
                if answer not in commands:
                    print("No pulse. Use a command for this wheel:", ", ".join(commands))
                    continue
                percent = commands[answer]
                sample = pulse(drive, ORDER.index(name), percent)
                result = sample[0]
                line = result_line(name, percent, sample)
                results.append(line)
                print(line)
                if result in ("REVERSE", "OTHER_WHEEL"):
                    print("Check motor direction and encoder wiring before retesting.")
                    return
                time.sleep_ms(1500)
                if result == "START" or percent == LEVELS[-1]:
                    break
                suggested = LEVELS[LEVELS.index(percent) + 1]
    finally:
        drive.deinit()
        if drive.fault != "closed":
            print("Driver fault:", drive.fault)
        print("Test ended. Cut motor power. Results:")
        for line in results:
            print(line)


if __name__ == "__main__":
    main()
