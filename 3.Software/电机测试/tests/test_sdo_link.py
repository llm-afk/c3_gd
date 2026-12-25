"""Run the real Link process with a scripted node. Never opens an adapter."""
from collections import deque
import multiprocessing as mp
from queue import Empty
from time import perf_counter, sleep
import unittest

from app.can_driver import Frame
from app.communication import sdo
from app.communication.drive_status import DISABLE
from app.communication.link import Link, READ_ATTEMPTS
from app.communication.protocol import ACK, command_bytes, target_bytes


class ScriptedBus:
    def __init__(self, responses, receipts=()):
        self.receipts = deque(receipts)
        self.responses = deque(responses)
        self.rx = deque()
        self.tx = mp.Queue()
        self.trace_reads = mp.RawValue("I",0)
        self.mit_writes = mp.RawValue("I",0)

    def __call__(self, **options):
        return self

    def send(self, frame):
        if frame.can_id == 0x103:
            if not getattr(self, "new_seen", False):
                self.tx.put((frame, perf_counter(), self.last_pdo))
                self.new_seen = True
            self.rx.append(Frame(0x193, bytes(20)))
        elif frame.can_id == 0x101:
            self.mit_writes.value += 1
            self.last_pdo = frame.data
            self.rx.append(Frame(0x191, bytes(20)))
        elif frame.can_id == 0x601 and frame.data == sdo.read_request(0x211E):
            if self.receipts:
                state, serial = self.receipts.popleft()
                if state is None:
                    return
            else:
                state, serial = 2, self.ticket
            self.rx.append(Frame(0x581,bytes.fromhex("43 1e 21 00")+bytes([self.code,state,serial,0])))
        elif frame.can_id == 0x401:
            self.trace_reads.value += 1  # deliberately silent old firmware
        else:
            if frame.can_id == 0x601 and frame.data[0] == 0x40 and any(f and f.can_id == 0x581 for f in self.rx):
                raise AssertionError("new read before pending response was consumed")
            if frame.data[:4] == bytes.fromhex("2b 02 20 00"):
                self.code = frame.data[4]
                self.ticket = getattr(self,"ticket",0)+1
            self.tx.put((frame, perf_counter(), self.last_pdo))
            if self.responses:
                self.rx.extend(self.responses.popleft())

    def recv(self, timeout):
        return self.rx.popleft() if self.rx else None

    def close(self):
        pass


class ParameterLinkTests(unittest.TestCase):
    def start(self, *responses, receipts=()):
        self.bus = ScriptedBus(responses, receipts)
        self.link = Link((0,) * 5, factory=self.bus, node=1)
        self.link.start()
        self.addCleanup(self.stop)
        self.event("open")

    def stop(self):
        self.link.closing.set()
        self.link.process.join(3)
        if self.link.process.is_alive():
            self.link.process.terminate()
            self.link.process.join(3)
        try:
            self.assertEqual(self.link.process.exitcode, 0)
            # After join the child feeder is flushed. Catch polling and retries.
            with self.assertRaises(Empty):
                self.bus.tx.get_nowait()
        finally:
            self.link.release()
            self.bus.tx.close()

    def event(self, expected):
        deadline = perf_counter() + 6
        while perf_counter() < deadline:
            kind, data = self.link.events.get(timeout=6)
            if kind not in ("adapter", "initial_fault", "rate"):
                self.assertEqual(kind, expected, data)
                return data
        self.fail(f"missing {expected}")

    def sent(self, payload, expected_pdo=None):
        frame, stamp, pdo = self.bus.tx.get(timeout=2)
        self.assertEqual(frame, Frame(0x601, payload))
        if expected_pdo is not None:
            self.assertEqual(pdo, expected_pdo)
        return stamp

    def feedback(self):
        for _ in range(50):
            rows = self.link.samples.read()
            if rows is not None:
                return rows
            sleep(.002)  # The production ring deliberately skips contended reads.
        self.fail("missing PDO feedback")

    def test_renumber_waits_for_readback_and_resumes_zero(self):
        ack = bytes.fromhex("60 40 20 00 00 00 00 00")
        self.start([Frame(0x581, ack)], [Frame(0x583, bytes.fromhex("4f 40 20 00 01 00 00 00"))],
                   [Frame(0x583, bytes.fromhex("4f 40 20 00 03 00 00 00"))])
        write = sdo.write_request(0x2040, 3)
        self.link.parameter(write)
        stamp = self.sent(write)
        self.assertEqual(self.event("sdo"), (write, ack))
        self.assertEqual(self.event("restarting"), 3)
        count = self.bus.mit_writes.value
        self.link.publish((0, 0, 8, 0, 0))
        for _ in range(2):
            frame, when, _ = self.bus.tx.get(timeout=2)
            self.assertEqual(frame, Frame(0x603, sdo.read_request(0x2040)))
            self.assertGreater(when-stamp, .5)
        self.assertEqual(self.event("address_ready"), 3)
        self.assertEqual(self.bus.mit_writes.value, count)
        self.link.resume_node(3)
        self.assertEqual(self.event("renumbered")[0], 3)
        first = self.bus.tx.get(timeout=2)[0]
        self.assertEqual(first, Frame(0x103, target_bytes((0,)*5), is_fd=True, brs=True))

    def test_renumber_silent_new_node_stops_probing(self):
        self.start([Frame(0x581, bytes.fromhex("60 40 20 00 00 00 00 00"))])
        write = sdo.write_request(0x2040, 3)
        self.link.parameter(write)
        self.sent(write)
        self.event("sdo")
        self.event("restarting")
        count = self.bus.mit_writes.value
        self.assertEqual(self.event("address_failed"), 3)
        self.link.process.join(1)
        self.assertFalse(self.link.process.is_alive())
        self.assertEqual(self.bus.mit_writes.value, count)
        probes = []
        while True:
            try:
                probes.append(self.bus.tx.get_nowait()[0])
            except Empty:
                break
        self.assertTrue(1 <= len(probes) <= 17)
        self.assertTrue(all(f == Frame(0x603, sdo.read_request(0x2040)) for f in probes))

    def test_renumber_missing_ack_never_rewrites(self):
        self.start([])
        write = sdo.write_request(0x2040, 3)
        self.link.parameter(write)
        self.sent(write)
        self.assertEqual(self.event("sdo"), (write, None))
        self.assertIsNone(self.event("address_failed"))

    def test_idle_stream_is_pdo_only(self):
        self.start()
        with self.assertRaises(Empty):
            self.bus.tx.get(timeout=.3)
        self.assertGreater(len(self.feedback()), 10)

    def test_match_read_write_and_rejection(self):
        valid = bytes.fromhex("4b 50 22 00 0c 00 00 00")
        ack = bytes.fromhex("60 50 22 00 00 00 00 00")
        denied = bytes.fromhex("80 50 22 00 00 00 00 00")
        wrong = bytes.fromhex("4b 50 22 00 21 00 00 00")
        self.start([
            Frame(0x582, wrong), Frame(0x581, wrong, is_extended=True),
            Frame(0x581, wrong, is_fd=False), Frame(0x581, wrong[:-1]),
            Frame(0x581, bytes.fromhex("4b 51 22 00 21 00 00 00")),
            Frame(0x581, bytes.fromhex("4b 50 22 01 21 00 00 00")),
            Frame(0x581, bytes.fromhex("43 50 22 00 21 00 00 00")),
            Frame(0x581, ack), Frame(0x581, valid)],
            [Frame(0x581, wrong), Frame(0x581, ack)], [Frame(0x581, denied)])
        read = sdo.read_request(0x2250)
        write = sdo.write_request(0x2250, 13)
        for request, reply in ((read, valid), (write, ack), (write, denied)):
            self.link.parameter(request)
            self.sent(request)
            self.assertEqual(self.event("sdo"), (request, reply))
        with self.assertRaises(sdo.Rejected):
            sdo.decode_response(write, denied)

    def test_stale_success_then_rejected_same_command(self):
        ack = [Frame(0x581, ACK)]
        self.start(ack, ack, receipts=[(2,1), (2,1), (6,2), (4,2)])
        for expected in ("失能已生效", "失能请求被拒绝"):
            self.link.request(DISABLE)
            self.sent(command_bytes(DISABLE))
            self.assertEqual(self.event("done"), expected)

    def test_rejected_ident_does_not_read_prior_trace(self):
        ack = [Frame(0x581, ACK)]
        self.start(ack, ack, receipts=[(6,1), (4,1)])
        self.link.request(0xF2)
        self.sent(command_bytes(0xF2))
        self.assertEqual(self.event("done"), "电机参数辨识请求被拒绝")
        self.assertEqual(self.bus.trace_reads.value, 0)
        self.link.request(DISABLE)
        self.sent(command_bytes(DISABLE))
        self.assertEqual(self.event("done"), "失能已生效")

    def test_receipt_timeout_never_resends_command(self):
        self.start([Frame(0x581, ACK)], receipts=[(None,0)]*40)
        self.link.request(3)
        self.sent(command_bytes(3))
        self.assertIn("执行回执超时", self.event("done"))

    def test_raw_enable_preserves_word_target_and_shutdown(self):
        status = bytes.fromhex("4b 02 20 00 00 00 00 00")
        self.start([Frame(0x581, status), Frame(0x581, ACK)], [Frame(0x581, ACK)])
        request = sdo.write_request(0x2002, 0xAB01)
        target = (1., 2., 3., 4., 5.)
        with self.link.targets._guard:
            self.link.publish(target)
            self.link.parameter(request)
            self.sent(bytes.fromhex("2b 02 20 00 01 ab 00 00"), target_bytes(target))
            self.assertEqual(self.event("sdo"), (request, ACK))
        self.link.closing.set()
        self.sent(command_bytes(DISABLE))
        self.assertEqual(self.event("done"), "失能已生效")

    def test_trace_timeout_and_priority_disable(self):
        self.start([Frame(0x581, ACK)], [Frame(0x581, ACK)])
        self.link.request(0xF2)
        self.sent(command_bytes(0xF2))
        self.assertEqual(self.event("trace_mode"),0xF2)
        self.event("done")
        before = self.bus.mit_writes.value
        sleep(.12)
        self.assertGreater(self.bus.trace_reads.value,0)
        self.assertEqual(before,self.bus.mit_writes.value)
        self.link.request(DISABLE)
        self.sent(command_bytes(DISABLE))
        self.assertEqual(self.event("done"),"失能已生效")
        self.assertIn("message",self.event("trace")[1])
        self.assertEqual(self.event("trace_mode"),0)
        sleep(.05)
        self.assertGreater(self.bus.mit_writes.value,before)

    def test_raw_disable_ack_releases_shutdown_obligation(self):
        self.start([Frame(0x581, ACK)], [Frame(0x581, ACK)])
        for word in (0xF1, 0xAB02):
            request = sdo.write_request(0x2002, word)
            self.link.parameter(request)
            self.sent(request)
            if word == 0xF1:
                self.assertEqual(self.event("trace_mode"),word)
            self.assertEqual(self.event("sdo"), (request, ACK))
        # tearDown checks that closing did not send a second disable.

    def test_disable_preempts_raw_control_without_claiming_old_ack(self):
        self.start([], [Frame(0x581, ACK)], [Frame(0x581, ACK)])
        request = sdo.write_request(0x2002, 0xF2)
        self.link.parameter(request)
        self.sent(request)
        self.link.request(DISABLE)
        self.sent(command_bytes(DISABLE))
        self.assertEqual(self.event("sdo"), (request, None))
        self.assertIn("请确认关桥", self.event("done"))
        self.link.closing.set()
        self.sent(command_bytes(DISABLE))

    def test_close_during_raw_enable_does_not_claim_ack(self):
        self.start([], [Frame(0x581, ACK)])
        self.link.parameter(command_bytes(1))
        self.sent(command_bytes(1))
        self.link.closing.set()
        self.sent(command_bytes(DISABLE))
        self.assertIn("请确认关桥", self.event("status"))

    def test_no_motion_or_automatic_read_after_save_or_control_read(self):
        status = bytes.fromhex("4b 02 20 00 00 ab 00 00")
        saved = bytes.fromhex("60 04 21 00 00 00 00 00")
        self.start([Frame(0x581, ACK), Frame(0x581, status)], [Frame(0x581, saved)])
        for request, reply in ((sdo.read_request(0x2002), status), (sdo.write_request(0x2104, 1), saved)):
            self.link.parameter(request)
            self.sent(request)
            self.assertEqual(self.event("sdo"), (request, reply))

    def test_read_only_write_reaches_device_and_is_not_retried(self):
        request = bytes.fromhex("2b 00 21 00 2a 00 00 00")
        denied = bytes.fromhex("80 00 21 00 00 00 00 00")
        self.start([Frame(0x581, denied)])
        self.link.parameter(sdo.write_request(0x2100, 42))
        self.sent(request)
        self.assertEqual(self.event("sdo"), (request, denied))
        with self.assertRaises(sdo.Rejected):
            sdo.decode_response(request, denied)

    def test_scan_in_order_waits_for_reply_and_skips_rejected_item(self):
        expected = []
        self.assertNotIn(0x2000, sdo.VISIBLE)
        for index in sorted(sdo.VISIBLE):
            request = sdo.read_request(index)
            cs = 0x80 if index == 0x2205 else {1: 0x4f, 2: 0x4b, 4: 0x43}[sdo.ENTRIES[index].size]
            expected.append((request, bytes([cs]) + request[1:]))
        # Empty receives defer replies across several PDO cycles without sleeping.
        self.start(*([None, None, None, Frame(0x581, reply)] for _, reply in expected))
        self.link.read_all()
        for request, reply in expected:
            self.sent(request)
            self.assertEqual(self.event("scan"), (request, reply))
        self.assertEqual(self.event("scan_done"), "complete")

    def test_scan_timeout_stops_at_missing_item(self):
        first, second = map(sdo.read_request, sorted(sdo.VISIBLE)[:2])
        reply = bytes([0x4f]) + first[1:]
        self.start([Frame(0x581, reply)], [])
        self.link.read_all()
        self.sent(first)
        self.assertEqual(self.event("scan"), (first, reply))
        self.sent(second)
        for _ in range(READ_ATTEMPTS - 1):
            self.sent(second)
        self.assertEqual(self.event("scan"), (second, None))
        self.assertEqual(self.event("scan_done"), "timeout")

    def test_read_is_retried_after_a_missed_reply(self):
        request = sdo.read_request(0x2202)
        reply = bytes([0x43]) + request[1:4] + bytes.fromhex("0000c843")
        self.start([], [Frame(0x581, reply)])
        self.link.parameter(request)
        start = self.sent(request)
        self.sent(request)  # only the read is re-issued; the 1 ms target stream continues
        self.assertGreaterEqual(perf_counter() - start, .24)
        self.assertEqual(self.event("sdo"), (request, reply))

    def test_write_is_not_retried_after_a_missed_reply(self):
        request = sdo.write_request(0x2202, 400.0)
        self.start()
        self.link.parameter(request)
        start = self.sent(request)
        self.assertEqual(self.event("sdo"), (request, None))
        self.assertGreaterEqual(perf_counter() - start, .24)
        # The cleanup assertion in stop() fails if the write was sent twice.

    def check_scan_cancel(self, disable):
        request = sdo.read_request(min(sdo.VISIBLE))
        self.start([], [Frame(0x581, bytes.fromhex("60 02 20 00 00 00 00 00"))])
        self.link.read_all()
        self.sent(request)
        if disable:
            self.link.request(DISABLE)
            self.sent(bytes.fromhex("2b 02 20 00 02 00 00 00"))
        else:
            self.link.cancel_read_all()
        # Cancellation has no failed read. Only an actual timeout emits a missing reply.
        self.assertEqual(self.event("scan_done"), "cancelled")
        if disable:
            self.assertEqual(self.event("done"), "失能已生效")

    def test_disable_preempts_scan(self):
        self.check_scan_cancel(disable=True)

    def test_cancel_read_all(self):
        self.check_scan_cancel(disable=False)

    def test_pdo_continues_during_write_timeout(self):
        self.start()
        request = sdo.write_request(0x2252, 120.)
        self.link.parameter(request)
        start = self.sent(request)
        self.assertEqual(self.event("sdo"), (request, None))
        self.assertGreaterEqual(perf_counter() - start, .24)
        rows = self.feedback()
        # Only feedback strictly inside the pending SDO window counts.
        self.assertGreater(((rows[:, 0] > start) & (rows[:, 0] < start + .24)).sum(), 10)

    def test_disable_preempts_missing_reply(self):
        self.start([], [Frame(0x581, bytes.fromhex("60 02 20 00 00 00 00 00"))])
        request = sdo.read_request(0x2250)
        self.link.parameter(request)
        start = self.sent(request)
        self.link.request(DISABLE)
        stop = self.sent(bytes.fromhex("2b 02 20 00 02 00 00 00"))
        self.assertLess(stop - start, .25)
        self.assertEqual(self.event("sdo"), (request, None))
        self.assertEqual(self.event("done"), "失能已生效")


if __name__ == "__main__":
    unittest.main()
