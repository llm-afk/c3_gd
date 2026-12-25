"""C3 PDO5 and explicit control words. One process owns the CAN adapter."""
import multiprocessing as mp
from collections import deque
from enum import Enum, auto
from typing import NamedTuple
from queue import Empty
from time import perf_counter, sleep
from app.communication import sdo
from app.communication.task_trace import TraceReader
from app.communication.iap import McTransfer, Upgrade
from app.communication.drive_status import ENABLE, DISABLE, CALIBRATE, IDENTIFY, NAMES
from app.communication.channels import LatestTarget, SampleRing
from app.communication.protocol import (ACK, FAULT_QUERY, FAULT_HEADER, command_bytes,
                                        feedback, is_control_response, target_bytes)
from app.can_driver import Bus, CanEventError, Frame, open_can


_MOTION = (ENABLE, CALIBRATE, IDENTIFY)
READ_ATTEMPTS = 5  # reads are idempotent: retry a missing SDO reply, never a write


def _control_code(request):
    # Only the low byte of a 16-bit 0x2002 write is an opcode. Send the full word.
    if request and request[:4] == b"\x2b\x02\x20\0":
        return request[4]
    return None


class _StopDuringSwitch(NamedTuple):
    source: int


class _Switch(NamedTuple):
    node: int
    revision: int


def _renumber(request, node):
    return (request and request[:4] == b"\x2f\x40\x20\x00" and request[4] != node)


class _Resume(NamedTuple):
    node: int
    revision: int


def _new_address(bus, node, closing, progress):
    # Keep WinUSB and the working bit timing. Allow Flash commit, reset and
    # Boot to complete without flooding an unacknowledged bus with MIT frames.
    request = sdo.read_request(0x2040)
    start = perf_counter()
    probe = start + .55
    sent = False
    while not closing.is_set() and perf_counter() - start < 3:
        now = progress.value = perf_counter()
        try:
            if now >= probe:
                bus.send(Frame(0x600 + node, request))
                sent = True
                probe = now + .15
            f = bus.recv(timeout=0)
        except CanEventError as exc:
            if exc.frame.can_id & 0x40:
                raise
            sleep(.002)
            continue
        if f is None:
            sleep(.001)
        elif (sent and f.can_id == 0x580 + node and f.is_fd
              and not (f.is_error or f.is_remote or f.is_extended)
              and len(f.data) == 8 and f.data[:4] == b"\x4f\x40\x20\x00"
              and f.data[4] == node):
            return True
    return False


class _Scan(Enum):
    START = auto()
    CANCEL = auto()


class StopFlag:
    # No interprocess lock can be stranded by a forced worker shutdown.
    def __init__(self):
        self.flag = mp.RawValue("b", 0)

    def set(self):
        self.flag.value = 1

    def is_set(self):
        return bool(self.flag.value)


class Link:
    """Separate the 1 ms USB loop from Qt rendering and the GUI's Python GIL."""
    def __init__(self, target, factory=open_can, node=1, serial=None, recovery=None):
        if node is not None and not 1 <= node <= 127:
            raise ValueError("invalid node")
        self.jobs = mp.Queue()  # selection and one-shot actions only
        self.targets = LatestTarget()
        self.events = mp.Queue()
        self.samples = SampleRing()
        self.closing = StopFlag()
        self.progress = mp.RawValue("d", 0)
        self.stop_at = None
        self.forced = False
        self.process = mp.Process(target=run, args=(target, factory, self.targets, self.jobs,
                                  self.events, self.samples, self.closing, self.progress, node, serial, recovery), daemon=True)

    def start(self):
        self.process.start()
        self.started = perf_counter()

    def publish(self, values):
        self.targets.write(values)

    def select_node(self, node):
        self.jobs.put(str(node))

    def switch_node(self, node):
        self.jobs.put(_Switch(node, self.targets.latest[0]))

    def resume_node(self, node):
        self.jobs.put(_Resume(node, self.targets.latest[0]))

    def cancel_switch_and_stop(self, source):
        self.jobs.put(_StopDuringSwitch(source))

    def request(self, code):
        self.jobs.put((code, self.targets.latest if code == ENABLE else None))

    def parameter(self, request):
        sdo.validate_request(request)
        minimum = self.targets.latest if _control_code(request) == ENABLE else None
        self.jobs.put((request, minimum))

    def upgrade(self, node, image):
        self.jobs.put(Upgrade(node, image))

    def read_all(self):
        self.jobs.put(_Scan.START)

    def cancel_read_all(self):
        self.jobs.put(_Scan.CANCEL)

    def supervise(self):
        """Only called from Qt. Never wait for a blocked native USB operation."""
        now = perf_counter()
        last = self.progress.value
        if self.forced:
            return
        if self.closing.is_set():
            if self.stop_at is None:
                self.stop_at = now
            elif now-self.stop_at > 1.5:
                self.forced = True
                self.process.terminate()
                return "通信进程未响应，已请求结束，无法确认失能"
        elif (now-last > 1.5 if last else now-self.started > 7):
            self.closing.set()
            self.stop_at = now
            return "通信进程超时，正在断开，请确认失能"
        else:
            self.targets.flush()

    def drain_events(self):
        if self.forced:
            return
        for _ in range(32):
            try:
                yield self.events.get_nowait()
            except (Empty, EOFError, OSError):
                return

    def release(self):
        self.process.join(timeout=0)
        self.jobs.cancel_join_thread()
        self.process.close()
        for q in (self.jobs, self.events):
            q.close()


def discover(bus, closing, candidates=range(1,128), wait=.002):
    """Read the four-byte primary fault only. Never write a target while probing."""
    found = {}
    sent = set()
    for node in candidates:
        if closing.is_set():
            return []
        sent.add(node)
        bus.send(Frame(0x600 + node, FAULT_QUERY))
        until = perf_counter() + (.025 if node == 127 and len(sent)>1 else wait)
        while perf_counter() < until:
            f = bus.recv(timeout=0)
            if f is None:
                sleep(.00025)
            elif (f.is_fd and not f.is_remote and not f.is_extended and not f.is_error
                  and f.can_id - 0x580 in sent and len(f.data) == 8
                  and f.data[:4] == FAULT_HEADER):
                found[f.can_id-0x580] = int.from_bytes(f.data[4:], "little")
                if f.can_id == node+0x580:
                    break
    bus.probe_faults = found
    return sorted(found)


# 仲裁速率、数据速率、仲裁采样点、数据采样点
TIMINGS = (
    (1_000_000, 4_000_000, .75, .65),
    (1_000_000, 4_000_000, .85, .80),
    (1_000_000, 2_000_000, .80, .80),
    (1_000_000, 5_000_000, .80, .75),
    (500_000, 2_000_000, .80, .80),
    (500_000, 4_000_000, .80, .80),
)


def detect(factory, closing, serial=None, recovery=None, progress=None):
    # Keep the same USB adapter, but rediscover the full node list and bit timing.
    timings = dict.fromkeys((recovery[1], *TIMINGS)) if recovery else TIMINGS
    for attempt, timing in enumerate(timings):
        if progress is not None:
            progress.value = perf_counter()
        if closing.is_set():
            return None
        arb, data, sp, dsp = timing
        try:
            options = {"serial_number":serial} if serial else {}
            if not attempt and recovery is not None and factory is open_can:
                options["recover"] = True
            bus = factory(**options, bitrate=arb, data_bitrate=data, sample_point=sp,
                          data_sample_point=dsp, one_shot=True)
        except ValueError:
            continue  # timing not representable by this adapter
        try:
            nodes = discover(bus, closing, wait=.001)
            # A clean first match avoids reconfiguring a working network.
            for _ in range(4):
                if not nodes or discover(bus, closing, nodes, .012) != nodes:
                    nodes = []
                    break
            # Probe without retransmitting on a mismatched bus. Pin the
            # adapter across the mode change and verify before any target PDO.
            if nodes and not closing.is_set() and isinstance(bus, Bus):
                bus.reconnect(one_shot=False)
                if discover(bus, closing, nodes, .03) != nodes:
                    nodes = []
        except CanEventError:
            nodes = []
        except Exception:
            bus.close()
            raise
        if nodes and not closing.is_set():
            return bus, nodes, timing
        bus.close()
    return None


def run(target, factory, targets, jobs, events, samples, closing, progress, node, serial, recovery=None):
    period = 0.001
    parent = mp.parent_process()
    errors = 0
    last_error_report = 0
    outstanding = 0
    pending = 0
    receipt_query = sdo.read_request(0x211E)
    checking = False
    next_check = 0.
    ticket = last_ticket = None
    parameter = scan = None
    readdress = False
    transfer = None

    trace = None

    def check_later():
        nonlocal checking, next_check, deadline, ticket
        checking, ticket = True, None
        next_check = perf_counter() + .004
        deadline = next_check + .65

    def poll_receipt(now):
        nonlocal next_check
        if checking and now >= next_check:
            bus.send(Frame(0x600 + node, receipt_query))
            next_check = now + .025

    def apply_receipt(data):
        nonlocal checking, ticket, last_ticket, pending, owned
        code = pending or _control_code(parameter)
        message = "未确认执行结果"
        if data[0] == 0x43:
            action, state = data[4:6]
            serial = int.from_bytes(data[6:8], "little")
            if serial == last_ticket:
                return
            if action == code and ticket in (None, serial):
                ticket = serial
                # Long tasks continue on trace PDO once System starts them.
                if state == 6 or (state == 1 and code not in (CALIBRATE, IDENTIFY)):
                    return
                last_ticket = serial
                if state in (1, 2):
                    message = "请求已受理" if code in (CALIBRATE, IDENTIFY) else "已生效"
                    if code == DISABLE:
                        owned = False
                    if code in (CALIBRATE, IDENTIFY):
                        start_trace(code)
                elif state in (3, 4, 5):
                    message = {3:"执行失败", 4:"请求被拒绝", 5:"已中断"}[state]
        checking = False
        if pending:
            pending = 0
            events.put(("done", NAMES[code] + message))
        else:
            # Raw SDO consumers receive the original wire ACK, never a synthetic abort.
            complete_parameter(ACK)

    def start_trace(code):
        nonlocal trace
        trace = TraceReader(1 if code == CALIBRATE else 2, node, code, perf_counter())
        events.put(("trace_mode", code))

    def finish_iap(message):
        nonlocal transfer
        events.put(("iap_done", (transfer.percent, message)))
        transfer = None

    owned = False
    batch = deque(maxlen=samples.capacity)
    tx = rx = 0

    def command(action):
        nonlocal pending, deadline, owned, checking
        checking = False
        if action in _MOTION:
            owned = True
        data = command_bytes(action)
        bus.send(Frame(0x600 + node, data, is_fd=True, brs=True))
        deadline = perf_counter() + .25
        pending = action

    def finish_scan(reason):
        nonlocal scan, parameter
        scan = parameter = None
        events.put(("scan_done", reason))

    def complete_parameter(reply=None):
        nonlocal parameter
        events.put(("scan" if scan is not None else "sdo", (parameter, reply)))
        parameter = None
        if scan is not None and (reply is None or not scan):
            finish_scan("timeout" if reply is None else "complete")

    switching = None

    def reject_switch(reason):
        nonlocal switching
        switching = None
        events.put(("switch_failed", reason))

    def receive():
        nonlocal pending, rx, owned, outstanding, last_feedback, readdress
        nonlocal errors, last_error_report, switching, node, payload, target
        nonlocal tx, start, transfer, last_ticket
        try:
            frame = bus.recv(timeout=0)
        except CanEventError as exc:
            if exc.frame.can_id & 0x40:  # CAN_ERR_BUSOFF
                raise
            errors += 1
            if perf_counter()-last_error_report >= .5:
                events.put(("can_error", (errors, str(exc))))
                last_error_report = perf_counter()
            return True
        if frame is None:
            return False
        if frame.is_extended or frame.is_remote or frame.is_error or not frame.is_fd:
            return True
        data = frame.data
        if trace and not trace.finished and frame.can_id == 0x380 + trace.node:
            page = trace.accept(data, perf_counter())
            if page:
                last_feedback = perf_counter()
                events.put(("trace", (trace.ticket, page)))
            return True
        if switching and frame.can_id == 0x280 + switching.node and len(data) == 32 and data[2] == 1:
            if data[4] != 1 or data[7] or 1 in data[12:16]:
                reject_switch(f"ID {switching.node} 未空闲，请先失能")
            else:
                checks.remove(switching.node)
                if checks:
                    switching = _Switch(node, switching.revision)
                    bus.send(Frame(0x300 + node, b""))
                elif not closing.is_set():
                    last_ticket = None
                    node = destination
                    targets.discard_through(switching.revision)
                    target = (0.,)*5
                    payload = Frame(0x100 + node, target_bytes(target), is_fd=True, brs=True)
                    switching = None
                    owned = False
                    outstanding = tx = rx = 0
                    batch.clear()
                    start = last_feedback = perf_counter()
                    events.put(("switched", (node, samples.published)))
            return True
        if transfer and not transfer.done and not closing.is_set():
            last = transfer.percent
            try:
                transfer.accept(frame)
            except ValueError as exc:
                finish_iap(str(exc))
            else:
                if transfer.done:
                    # MC final ACK is the last IAP frame. Allow App reset before resuming MIT.
                    transfer.deadline = perf_counter() + .65
                elif transfer.percent != last:
                    events.put(("iap", transfer.percent))
        if frame.can_id == 0x190 + node:
            values = feedback(data)
            if values:
                # One USB transfer may hold several frames. This is a host
                # observation time, not the MCU sample time or an echoed target.
                observed = frame.timestamp_ns
                last_rx = perf_counter() if observed is None else observed * 1e-9
                last_feedback = perf_counter()
                rx += 1
                outstanding = max(0, outstanding-1)
                batch.append((last_rx, *target[:3], *values))
        elif frame.can_id == 0x580 + node and checking:
            if sdo.matches(receipt_query, data):
                apply_receipt(data)
        elif frame.can_id == 0x580 + node and parameter and sdo.matches(parameter, data):
            if data == ACK and _control_code(parameter) in NAMES:
                check_later()
                return True
            if _renumber(parameter, node) and data == bytes.fromhex("60 40 20 00 00 00 00 00"):
                # Node writes are committed with PWM off. Stop targeting the old ID.
                readdress = parameter[4]
                owned = False
            complete_parameter(data)
        elif (frame.can_id == 0x580 + node and pending
              and is_control_response(data)):
            if data == ACK:
                check_later()
            else:
                events.put(("done", NAMES[pending] + "请求被拒绝"))
                pending = 0
        return True

    try:
        if node is None or recovery is not None:
            match = detect(factory, closing, serial, recovery, progress)
            while not match and not closing.is_set() and parent.is_alive():
                sleep(.04)
                match = detect(factory, closing, serial, None, progress)
        else:
            timing = (1_000_000, 4_000_000, .85, .80)
            arb, data, sp, dsp = timing
            options = {"serial_number":serial} if serial else {}
            bus = factory(**options, bitrate=arb, data_bitrate=data, sample_point=sp,
                          data_sample_point=dsp, one_shot=False)
            match = bus, [node], timing
    except Exception as exc:
        events.put(("usb" if isinstance(exc, OSError) else "status", f"连接失败  {exc}"))
        return
    if not match:
        if not closing.is_set():
            events.put(("status", "未找到响应的节点"))
        return
    bus, nodes, timing = match
    try:
        if len(nodes) == 1:
            node = nodes[0]
        else:
            events.put(("nodes", nodes))
            while not closing.is_set() and parent.is_alive():
                try:
                    progress.value = perf_counter()
                    selection = jobs.get(timeout=.05)
                except Empty:
                    continue
                if isinstance(selection, str) and int(selection) in nodes:
                    node = int(selection)
                    break
            else:
                return
        events.put(("adapter", getattr(bus, "serial_number", None)))
        events.put(("initial_fault", getattr(bus, "probe_faults", {}).get(node)))
        events.put(("open", (node, getattr(bus, "applied_timing", timing))))
        start = due = flush = last_feedback = perf_counter()
        payload = Frame(0x100 + node, target_bytes(target), is_fd=True, brs=True)
        deadline = 0
        read_attempts = 0
        while not closing.is_set() and parent.is_alive():
            action, minimum, request = 0, None, None
            while True:
                try:
                    job = jobs.get_nowait()
                except Empty:
                    break
                if isinstance(job, str):
                    continue  # late node selection
                if isinstance(job, _Switch):
                    if (transfer or parameter or pending or scan is not None or action or request
                            or switching or job.node == node or not 1 <= job.node <= 127):
                        reject_switch("当前通信忙，未切换节点")
                    else:
                        # Query destination first, then recheck the old axis immediately before handoff.
                        switching = job
                        destination = job.node
                        checks = {destination, node}
                        switch_deadline = perf_counter() + .15
                        bus.send(Frame(0x300 + destination, b""))
                    continue
                if isinstance(job, _StopDuringSwitch):
                    if node != job.source:
                        events.put(("done", "节点已切换，未向新节点发送失能"))
                        continue
                    job = (DISABLE, None)
                if switching:
                    reject_switch("操作已中断节点切换")
                if isinstance(job, Upgrade):
                    if transfer:
                        continue
                    if job.node != node or request or parameter or pending or action or scan is not None:
                        events.put(("iap_done", (0, "节点已变化或通信忙，请重新确认")))
                    else:
                        try:
                            transfer = McTransfer(job)
                        except ValueError as exc:
                            events.put(("iap_done", (0, str(exc))))
                    continue
                if transfer and job is not _Scan.CANCEL:
                    if job is _Scan.START:
                        events.put(("scan_done", "busy"))
                    elif isinstance(job[0], bytes):
                        events.put(("sdo", (job[0], None)))
                    elif job[0] == DISABLE:
                        finish_iap("传输中断，请核查设备状态")
                        action, minimum = job
                    else:
                        events.put(("done", "升级中，未发送控制字"))
                    continue
                if job is _Scan.START:
                    if scan is not None:
                        continue
                    if request or parameter or pending or action:
                        events.put(("scan_done", "busy"))
                    else:
                        scan = deque(sdo.VISIBLE)
                    continue
                if job is _Scan.CANCEL:
                    if scan is not None:
                        finish_scan("cancelled")
                    continue
                if isinstance(job[0], bytes):
                    if request or parameter or pending or scan is not None or action:
                        events.put(("sdo", (job[0], None)))
                    else:
                        request, minimum = job
                    continue
                if job[0] == DISABLE or not action:
                    action, minimum = job  # 同拍失能优先
            updated = targets.take(minimum)
            if updated is not None:
                target = updated
                payload = Frame(0x100 + node, target_bytes(target), is_fd=True, brs=True)
            if action and scan is not None:
                finish_scan("cancelled")
            if action == DISABLE:
                # 0x2002 write ACKs contain no opcode. A displaced ACK cannot
                # confirm this disable, even if the first request was a raw SDO.
                uncertain = not checking and (bool(pending) or _control_code(parameter) is not None)
                if parameter:
                    complete_parameter()
                command(DISABLE)
                if uncertain:
                    pending = 0
                    events.put(("done", "已优先发送失能，请确认关桥"))
            now = perf_counter()
            # 绝对时基。单次轻微延迟分几拍消化，长时间卡顿后跳过积压帧。
            if transfer and not closing.is_set():
                if not transfer.deadline:
                    bus.send(transfer.request(now))
                elif now >= transfer.deadline:
                    finish_iap("升级成功！" if transfer.done else transfer.timeout())
            # Task ownership lives here, independent of Qt and the preview's lifetime.
            if trace and (trace.finished or closing.is_set() or switching or transfer
                          or node != trace.node or now >= trace.expires):
                if not trace.finished:
                    events.put(("trace", (trace.ticket, {"message":"过程数据中断，请核对连接和固件版本"})))
                trace = None
                events.put(("trace_mode", 0))
            if trace:
                if not (pending or action or request or parameter):
                    query = trace.query(now)
                    if query:
                        bus.send(query)
            elif _renumber(parameter, node):
                pass  # No old-address stream while awaiting a rebooting write.
            elif not transfer and (pending or _control_code(parameter)) not in (CALIBRATE, IDENTIFY):
                bus.send(payload)
                tx += 1
                outstanding += 1
            due += period
            if due < now - 2 * period:
                due = now + period
            wake = max(due, now + .00065)
            poll_receipt(now)
            # At most one SDO per PDO tick. Advance only after a matching
            # response, without waiting for the GUI or queueing the whole table.
            if scan and parameter is None and not closing.is_set():
                request = sdo.read_request(scan.popleft())
            if request:
                if action or closing.is_set():
                    events.put(("sdo", (request, None)))
                else:
                    if _renumber(request, node) and request[4] in nodes:
                        events.put(("sdo", (request, None)))
                        events.put(("status", f"ID {request[4]} 已占用，未写入"))
                        continue
                    if _control_code(request) in _MOTION:
                        owned = True
                    bus.send(Frame(0x600 + node, request))
                    parameter = request
                    deadline = perf_counter() + .25
                    read_attempts = 0
            if action and action != DISABLE:
                if not closing.is_set() and not pending and not parameter:
                    command(action)
                else:
                    events.put(("done", "连接关闭或应答等待中，未发送" + NAMES[action]))
            for _ in range(32):
                if not receive():
                    break
            if readdress:
                events.put(("restarting", readdress))
                if not _new_address(bus, readdress, closing, progress):
                    if not closing.is_set():
                        events.put(("address_failed", readdress))
                    break
                # Fence off jobs and targets submitted before Qt saw the reset.
                events.put(("address_ready", readdress))
                resume_until = perf_counter() + 3
                while not closing.is_set() and perf_counter() < resume_until:
                    progress.value = perf_counter()
                    try:
                        resume = jobs.get(timeout=.05)
                    except Empty:
                        continue
                    if isinstance(resume, _Resume) and resume.node == readdress:
                        break
                else:
                    break
                if closing.is_set():
                    break
                nodes = [readdress if n == node else n for n in nodes]
                node, readdress = readdress, False
                targets.discard_through(resume.revision)
                target = (0.,)*5
                payload = Frame(0x100 + node, target_bytes(target), is_fd=True, brs=True)
                last_ticket = None
                outstanding = tx = rx = 0
                batch.clear()
                start = due = flush = last_feedback = perf_counter()
                events.put(("renumbered", (node, samples.published)))
                continue
            now = perf_counter()
            # A healthy USB write or TX echo alone cannot prove the RX path works.
            if transfer:
                last_feedback = now  # IAP uses its own per-request deadline.
            elif now - last_feedback >= 1.25:
                raise TimeoutError("持续未收到有效 PDO 反馈")
            if switching and now >= switch_deadline:
                reject_switch(f"ID {switching.node} 状态无应答，未切换")
            if parameter and now > deadline:
                if _renumber(parameter, node):
                    # ACK lost: never repeat a write or assume a reboot succeeded.
                    complete_parameter()
                    events.put(("address_failed", None))
                    break
                if parameter[0] == 0x40 and read_attempts + 1 < READ_ATTEMPTS:
                    # A scan can lose one SDO reply while the 1 ms target stream
                    # and the target's feedback are sharing the bus. Reads have
                    # no side effect, so re-issue the same request before giving
                    # up. Writes/control words are deliberately never retried.
                    read_attempts += 1
                    bus.send(Frame(0x600 + node, parameter))
                    deadline = perf_counter() + .25
                else:
                    complete_parameter(ACK if checking else None)
                    checking = False
            if pending and now > deadline:
                message = "执行回执超时" if checking else "控制应答超时"
                checking = False
                pending = 0
                events.put(("done", message + "，请确认驱动器状态"))
            if now >= flush:
                progress.value = now
                if not batch or samples.publish(batch):
                    batch.clear()
                    flush = now + .005
            if now-start >= 1:
                events.put(("rate", (round(tx/(now-start)), round(rx/(now-start)))))
                start, tx, rx = now, 0, 0
            # Windows 上 sleep 可能晚约半毫秒，最后一小段用高精度计数器对齐。
            remaining = wake - perf_counter()
            if remaining > .00055:
                sleep(remaining - .00055)
            while perf_counter() < wake:
                pass
    except CanEventError as exc:
        code = str(exc)
        events.put(("usb", f"CAN 总线异常（{code}），正在恢复，请确认失能"))
    except OSError as exc:
        events.put(("usb", f"通信中断，请确认失能  {exc}"))
    except Exception as exc:
        events.put(("status", f"通信中断，请确认关桥  {exc}"))
    finally:
        control = _control_code(parameter)
        if control != DISABLE:
            parameter = None
        try:
            if owned or pending == DISABLE or control == DISABLE:
                stopping = pending == DISABLE or control == DISABLE
                uncertain = not checking and not stopping and (bool(pending) or control is not None)
                if not stopping:
                    command(DISABLE)
                if uncertain:
                    pending = 0
                    events.put(("status", "已发送失能，请确认关桥"))
                else:
                    while (pending or parameter) and perf_counter() < deadline:
                        poll_receipt(perf_counter())
                        if not receive():
                            sleep(.001)
                    if pending or parameter:
                        events.put(("status", "失能应答超时，请确认关桥"))
            if closing.is_set() and outstanding:
                # Bound receive-only draining after the stop request. Never resend a PDO.
                until = perf_counter() + .012
                while outstanding and perf_counter() < until:
                    if not receive():
                        sleep(.0002)
        except Exception:
            events.put(("status", "断开时通信异常，请确认失能"))
        finally:
            try:
                if batch:
                    until = perf_counter() + .010
                    while not samples.publish(batch) and perf_counter() < until:
                        sleep(.0002)
            finally:
                bus.close()
