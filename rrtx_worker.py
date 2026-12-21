"""Windows-spawn compatible persistent planning worker; no Qt/motor access."""
from __future__ import annotations
import queue
import time
from rrtx_planner import IncrementalRRTX, smooth_detour, path_suffix, blend_rejoin


def run_rrtx_worker(input_queue,output_queue,static_grid,ready=None):
    planner=IncrementalRRTX(static_grid)
    if ready is not None:
        ready.set()
    while True:
        message=input_queue.get()
        if message is None:
            break
        # Drop obsolete requests before doing expensive planning.
        while True:
            try:
                newer=input_queue.get_nowait()
                if newer is None:
                    return
                message=newer
            except queue.Empty:
                break
        t0=time.perf_counter()
        response={k:message[k] for k in ('session','request','scan_id','scan_time')}
        response['route_revision'] = message.get('route_revision')
        try:
            path = executable = rejoin = None
            candidates = message.get("rejoin_candidates")
            if candidates is None:
                candidates = [message["rejoin"]]
            for candidate in candidates[:3]:
                raw = planner.plan(message["start"], candidate,
                                   message["obstacles"], message.get("predicted", ()))
                detour = smooth_detour(raw, planner.field) if raw else None
                if not detour:
                    continue
                suffix = path_suffix(message.get("global_path", [candidate]), candidate)
                merged = blend_rejoin(detour, suffix, planner.field)
                if merged:
                    path, executable, rejoin = detour, merged, candidate
                    break
            response.update(path=path,executable=executable,error=None,rejoin=rejoin,
                            graph_vertices=len(planner.nodes),
                            graph_builds=planner.graph_builds,
                            repaired_edges=planner.changed_edges,
                            repairs=planner.repairs,
                            reused_vertices=planner.reused_vertices)
        except Exception as exc:
            response.update(path=None,error=repr(exc))
        response['elapsed_ms']=(time.perf_counter()-t0)*1000.
        try:
            output_queue.put_nowait(response)
        except queue.Full:
            try:
                output_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                output_queue.put_nowait(response)
            except queue.Full:
                pass
