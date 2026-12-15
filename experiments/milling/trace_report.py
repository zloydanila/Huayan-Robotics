"""Read-only replay of a milling ZIP. No SDK, network, extraction or motion commands."""
import argparse
import collections
import json
import math
from pathlib import Path
import zipfile


def report(path):
    """Align pose read midpoint to local stream time. This is not a controller clock."""
    events = collections.Counter()
    pending = {}
    starts = {}
    gap = largest = previous = None
    peak = aligned = sent = 0
    worst = None
    max_latency = {}
    sum_sq = 0.
    with zipfile.ZipFile(path) as archive:
        summary = json.loads(archive.read("summary.json"))
        if summary["version"] != 1:
            raise ValueError("Неизвестный формат")
        with archive.open("events.jsonl") as stream:
            for line in stream:
                item = json.loads(line)
                kind, t = item["event"], item["t"]
                ci = item.get("chunk")
                events[kind] += 1
                if "latency_s" in item:
                    max_latency[kind] = max(max_latency.get(kind, 0), round(item["latency_s"]*1000, 3))
                if kind == "start":
                    starts[ci] = (t, item["period_s"])
                elif kind == "end":
                    starts.pop(ci, None)
                    pending.clear()
                elif kind == "buffer" and ci in starts:
                    state = item["feedback"]
                    if state and len(state) == 3:
                        value = int(state[2])-int(state[1])
                        gap = min(gap, value) if gap is not None else value
                elif kind == "push":
                    for i, q in enumerate(item["joints"]):
                        pending[ci, item["first"] + i] = (q, item["commands"][i])
                    sent += len(item["joints"])
                elif kind == "pose" and ci in starts:
                    if previous is not None and previous[0] == ci:
                        largest = max(largest or 0, t-previous[1])
                    previous = ci, t
                    t0, dt = starts[ci]
                    k = math.floor((t - .5*item["latency_s"] - t0) / dt + 1e-8)
                    # Packets arrive in increasing order and cover only the lookahead.
                    while pending and next(iter(pending)) < (ci, k):
                        del pending[next(iter(pending))]
                    if (ci, k) in pending and item["joints"]:
                        q, cmd = pending[ci, k]
                        delta = [abs(a-b) for a,b in zip(item["joints"], q, strict=True)]
                        aligned += 1
                        sum_sq += sum(d*d for d in delta)
                        if not worst or max(delta) > peak:
                            peak = max(delta)
                            worst = dict(t=t, chunk=ci, sample=k, command=cmd, axis=delta.index(peak)+1)
    return dict(summary=summary, events=dict(events), sent=sent, aligned=aligned,
                min_buffer_samples=gap, largest_pose_gap_s=largest, max_latency_ms=max_latency,
                estimated_peak_axis_deg=round(peak, 6) if aligned else None,
                estimated_rms_deg=round(math.sqrt(sum_sq/(6*aligned)), 6) if aligned else None, worst=worst)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    print(json.dumps(report(parser.parse_args().archive), ensure_ascii=False, indent=2))
