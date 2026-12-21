"""One in-flight scan and one newest pending scan; no GUI blocking waits."""
import multiprocessing
import queue
import threading
import time
from manual_slam import prepare_scan, ScanNotReady, worker_main


def _shutdown(process, incoming, outgoing):
    try:
        process.join(timeout=.5)
        if process.is_alive():
            process.terminate()
            process.join(timeout=.5)
    finally:
        for channel in (incoming, outgoing):
            channel.cancel_join_thread()
            channel.close()


class ManualMappingSession:
    def __init__(self):
        ctx = multiprocessing.get_context('spawn')
        self.incoming = ctx.Queue(maxsize=1)
        self.outgoing = ctx.Queue(maxsize=2)
        self.process = ctx.Process(target=worker_main,args=(self.incoming,self.outgoing),daemon=True)
        self.ready = False
        self.pending = None
        self.inflight = None
        self.sent_at = None
        self.commit_scan_id = None
        self.needs_fresh_match = False
        self.last_scan_end = None
        self.started_at = time.monotonic()
        self.error = None
        self.status = 'STARTING SCAN MATCHER'
        self.process.start()

    def offer(self, scan, points):
        if self.process is not None and self.error is None:
            self.pending = (scan, points)
            self.last_scan_end = scan.end_time

    def confirm_applied(self, result):
        self.commit_scan_id = result['scan_id']
        self.needs_fresh_match = False

    def poll(self, history, initial_pose_at, now=None):
        now = time.monotonic() if now is None else now
        if self.process is None or self.error is not None:
            return None
        try:
            result = self.outgoing.get_nowait()
        except queue.Empty:
            result = None
        if result is not None and result.get('ready'):
            self.ready = True
            self.status = 'WAITING FOR VALID SCAN'
            result = None
        elif result is not None:
            if result['scan_id'] != self.inflight:
                self.error = 'scan/result mismatch; restart mapping'
                return None
            self.inflight = None
            if result.get('fatal'):
                self.error = result['reason']
                return None
            age = now - result['end_time']
            if age > 1.0:
                self.needs_fresh_match = True
                self.status = 'LATE SCAN DISCARDED · MATCHING NEXT FRESH SCAN'
                return dict(scan_id=result['scan_id'], end_time=result['end_time'],
                            accepted=False, reason='late mapping result discarded',
                            age_ms=age * 1000.0)
            self.status = 'TRACKING' if result['accepted'] else 'TRACKING UNCERTAIN: '+result['reason']
        if not self.process.is_alive():
            self.error = 'scan matcher exited; restart mapping'
            return None
        if not self.ready and now-self.started_at > 15:
            self.error = 'scan matcher startup timed out; restart mapping'
            return None
        if self.inflight is not None and now-self.sent_at > 1.5:
            self.error = 'scan matcher timed out; restart mapping'
            return None
        # Do not send the next request before the caller applies this result.
        if result is not None:
            return result
        if (self.ready and self.inflight is None and self.pending is None
                and self.last_scan_end is not None and now-self.last_scan_end > .65):
            self.status = 'WAITING FOR FRESH SCAN'
        if self.ready and self.inflight is None and self.pending is not None:
            scan, points = self.pending
            try:
                request = prepare_scan(scan.scan_id,points,history,
                                       initial_pose_at(scan.end_time),now,scan.coverage_percent)
            except ScanNotReady as exc:
                self.status = str(exc).upper()
                if now-scan.end_time > .4:
                    self.pending = None
                    self.status = 'SCAN SKIPPED: missing scan-end telemetry'
                return None
            except ValueError as exc:
                self.pending = None
                self.status = 'SCAN SKIPPED: '+str(exc)
                return None
            request['commit_scan_id'] = self.commit_scan_id
            try:
                self.incoming.put_nowait(request)
            except queue.Full:
                return None
            self.inflight = scan.scan_id
            self.sent_at = now
            self.commit_scan_id = None
            self.pending = None
        return None

    def close(self):
        process = self.process
        self.process = None
        self.pending = None
        if process is None:
            return
        try:
            self.incoming.put_nowait(None)
        except queue.Full:
            process.terminate()
        threading.Thread(target=_shutdown,args=(process,self.incoming,self.outgoing),daemon=True).start()
