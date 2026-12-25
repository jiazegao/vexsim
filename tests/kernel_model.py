"""A model of the PROS kernel's scheduler (FreeRTOS), to check a replay's against: test_cpu.py.

Written from list.c, tasks.c, queue.c and task_notify_when_deleting.c in PROS 4.2.3's src/rtos, for
programs whose tasks each go through a list of PROS calls, `(letter, arguments...)`:

    d ms            delay                       n task           notify
    u ms            delay_until                 w clear, ms      notify_take
    m               millis                      c task           create (one that starts so)
    k mutex, ms     mutex_take                  x task           delete
    g mutex         mutex_give                  s task, r task   suspend, resume
    j task          join                        p task, to       set_priority
    q task          get_state

What they cost is as a recording has it: for each task its slices, `[total_us, call, us, ...]`. A
call is the nth of its kind: n, TAKE + n for a mutex_take and GIVE + n for a mutex_give.
"""

FOREVER = -1  # TIMEOUT_MAX
TAKE, GIVE = 1_000_000, 2_000_000
SWITCH = "switch"


class Item:
    def __init__(self, owner=None, value=0):
        self.owner, self.value, self.box = owner, value, None
        self.next = self.prev = self


class List:
    """A ring with an end, and an index at the item that was taken last."""

    def __init__(self):
        self.end = self.index = Item(value=float("inf"))

    def __iter__(self):
        at = self.end.next
        while at is not self.end:
            yield at.owner
            at = at.next

    def __len__(self):
        return sum(1 for _ in self)

    def put(self, item, before):
        item.prev, item.next, item.box = before.prev, before, self
        before.prev.next = before.prev = item

    def insert_end(self, item):
        self.put(item, self.index)

    def insert(self, item):
        at = self.end.next
        while at.value <= item.value:
            at = at.next
        self.put(item, at)

    def next_entry(self):
        self.index = self.index.next
        if self.index is self.end:
            self.index = self.index.next
        return self.index.owner


def remove(item):
    if item.box is None:
        return
    item.next.prev, item.prev.next = item.prev, item.next
    if item.box.index is item:
        item.box.index = item.prev
    item.box = None


class Task:
    def __init__(self, number, script, slices):
        self.number, self.script, self.slices = number, script, slices
        self.priority = self.base = script["priority"]
        self.held = 0  # mutexes
        self.state, self.event = Item(self), Item(self, 16 - self.priority)
        self.notices, self.waits_for_notice = 0, False
        self.alive = True
        self.joiners = []  # those to notify when it's deleted
        self.last = 0  # what its delay_until counts from (ms)
        self.work = 0  # us the processor has to do before its code goes on
        self.slice = 0
        self.begin()

    def begin(self):
        self.calls, self.charged = {}, 0
        self.cost = self.slices[min(self.slice, len(self.slices) - 1)] if self.slices else [0]


class Mutex:
    def __init__(self, recursive):
        self.recursive, self.count, self.holder, self.waiting = recursive, 0, None, List()


class Kernel:
    """`run()` gives what each call was: (task, place in its list, letter, result, the priority it
    left the task at, us)."""

    def __init__(self, scripts, mutexes, costs):
        self.scripts, self.costs = scripts, costs
        self.mutexes = [Mutex(recursive) for recursive in mutexes]
        self.joins = Mutex(False)  # (task_notify_when_deleting_mutex)
        self.ready = [List() for _ in range(17)]
        self.delayed, self.suspended = List(), List()
        self.now = self.tick = 0
        self.said, self.tasks = [], {}
        idle = Task(None, {"priority": 0}, None)
        idle.work = float("inf")
        self.add_ready(idle)
        self.current = idle

    def add_ready(self, t):
        self.ready[t.priority].insert_end(t.state)

    def is_ready(self, t):
        return t.state.box is self.ready[t.priority]

    def switch_context(self):
        self.current = next(of for of in reversed(self.ready) if len(of)).next_entry()

    def increment_tick(self):
        self.tick += 1
        switch = False
        while len(self.delayed) and self.delayed.end.next.value <= self.tick:
            t = self.delayed.end.next.owner
            remove(t.state)
            remove(t.event)
            self.add_ready(t)
            switch |= t.priority >= self.current.priority
        return switch or len(self.ready[self.current.priority]) > 1

    def delay_current(self, ticks):
        t = self.current
        remove(t.state)
        if ticks == FOREVER:
            self.suspended.insert_end(t.state)
        else:
            t.state.value = self.tick + ticks
            self.delayed.insert(t.state)

    # A replay's costs: a call with a mark waits for the work up to there, and one that ends the
    # slice for the rest of it

    def point(self, kind=0):
        t = self.current
        t.calls[kind] = t.calls.get(kind, kind) + 1
        marks = zip(t.cost[1::2], t.cost[2::2], strict=True)
        yield from self.spend(max((us for c, us in marks if kind < c <= t.calls[kind]), default=0))

    def rest(self):
        yield from self.spend(self.current.cost[0])

    def spend(self, up_to):
        t = self.current
        if up_to > t.charged:
            t.work, t.charged = up_to - t.charged, up_to
            yield

    def next_slice(self, t):
        t.slice += 1
        t.begin()

    # The calls. `yield SWITCH`: the processor goes to the next task

    def create(self, number):
        script = self.scripts[number]
        t = self.tasks[number] = Task(number, script, self.costs.get(script["name"]))
        t.code = self.code(t)
        self.add_ready(t)
        return t

    def delete(self, t):
        # Those that join it are notified first, while it's still there. Its own joins aren't
        # forgotten: the kernel means to, and looks for the wrong thing (unsubscribe_hook_cb)
        yield from self.take(self.joins, FOREVER)
        joiners, t.joiners = t.joiners, []
        for joiner in joiners:
            yield from self.notify(joiner)
        yield from self.give(self.joins)
        t.alive = False
        remove(t.state)
        remove(t.event)

    def do_c(self, me, number, _):
        if number in self.tasks:
            return -1
        self.tasks[number] = None  # (no other task creates it meanwhile)
        yield from self.point()
        if self.create(number).priority > me.priority:
            yield SWITCH
        return 1

    def do_x(self, me, t, _):
        yield from self.point()
        if t is me:
            yield from self.rest()
        if t.alive:
            yield from self.delete(t)
        if t is me:
            yield SWITCH
        return 0

    def do_m(self, me, *_):
        yield from self.point()
        return 0

    def do_d(self, me, ms, _):
        yield from self.point()
        if ms:
            yield from self.rest()
            self.delay_current(ms)
        yield SWITCH
        if ms:
            self.next_slice(me)
        return 0

    def do_u(self, me, ms, _):
        since, me.last = me.last, me.last + ms
        yield from self.point()
        yield from self.rest()
        waits = since <= self.tick < me.last
        if waits:
            self.delay_current(me.last - self.tick)
        else:
            self.next_slice(me)
        yield SWITCH
        if waits:
            self.next_slice(me)
        else:
            yield from self.point()  # (vexsim counts it as a look at the clock too)
        return 0

    def do_n(self, me, t, _):
        yield from self.point()
        yield from self.notify(t)
        return 1

    def notify(self, t):
        waits, t.waits_for_notice = t.waits_for_notice, False
        t.notices += 1
        if waits and t.alive:
            remove(t.state)
            self.add_ready(t)
            if t.priority > self.current.priority:
                yield SWITCH

    def do_w(self, me, clear, ms):
        yield from self.point()
        if ms:
            yield from self.rest()
        got = yield from self.notify_take(clear, ms)
        if ms:
            self.next_slice(me)
        return got

    def notify_take(self, clear, ms):
        me = self.current
        if ms and not me.notices:
            me.waits_for_notice = True
            self.delay_current(ms)
            yield SWITCH
        got, me.waits_for_notice = me.notices, False
        if got:
            me.notices = 0 if clear else got - 1
        return got

    def do_j(self, me, t, _):
        yield from self.point()
        yield from self.rest()
        if t is not me and t.alive:
            yield from self.take(self.joins, FOREVER)
            if me not in t.joiners:
                t.joiners.insert(0, me)
            yield from self.give(self.joins)
        while True:
            alive = t.alive
            if (yield from self.notify_take(True, 20)) or not alive:
                break
        self.next_slice(me)
        return 0

    def do_s(self, me, t, _):
        yield from self.point()
        if not t.alive:
            return 0
        if t is me:
            yield from self.rest()
        remove(t.state)
        remove(t.event)
        self.suspended.insert_end(t.state)
        t.waits_for_notice = False
        if t is me:
            yield SWITCH
            self.next_slice(me)
        return 0

    def do_r(self, me, t, _):
        yield from self.point()
        if self.is_suspended(t):
            remove(t.state)
            self.add_ready(t)
            if t.priority >= me.priority:
                yield SWITCH
        return 0

    def is_suspended(self, t):
        # So is one that waits for a notification, for as long as it takes: that's on no list
        return t.state.box is self.suspended and t.event.box is None

    def do_q(self, me, t, _):
        yield from ()  # (no call that others can come between)
        if t is me:
            return 0
        if self.is_ready(t):
            return 1
        if not t.alive:
            return 4
        return 3 if self.is_suspended(t) else 2

    def do_p(self, me, t, priority):
        yield from self.point()
        if not t.alive or t.base == priority:
            return 0
        switch = t is me if priority < t.base else t is not me and priority >= me.priority
        inherited = t.priority != t.base
        t.base = priority
        self.set_priority(t, t.priority if inherited else priority)
        t.event.value = 16 - priority
        if switch:
            yield SWITCH
        return 0

    def set_priority(self, t, priority):
        ready = self.is_ready(t)
        if ready:
            remove(t.state)
        t.priority, t.event.value = priority, 16 - priority
        if ready:
            self.add_ready(t)

    def inherit(self, holder):
        priority = self.current.priority
        raised = holder.priority < priority
        if raised:
            self.set_priority(holder, priority)
        return raised or holder.base < priority

    def do_k(self, me, number, ms):
        m = self.mutexes[number]
        if m.holder is me and not m.recursive:
            return -1  # (never asked: it would wait for itself)
        yield from self.point(TAKE)
        if m.holder is me:
            m.count += 1
            return 1
        if m.holder and not ms:
            yield from self.point()  # (this one too)
            return 0
        return (yield from self.take(m, ms))

    def take(self, m, ms):
        me = self.current
        inherited, until = False, self.tick + ms
        while m.holder:
            if ms != FOREVER and self.tick >= until:
                least = 16 - m.waiting.end.next.value if len(m.waiting) else 0
                priority = max(m.holder.base, least)
                if inherited and m.holder.held == 1 and m.holder.priority != priority:
                    self.set_priority(m.holder, priority)
                return 0
            inherited = self.inherit(m.holder)
            m.waiting.insert(me.event)
            self.delay_current(ms if ms == FOREVER else until - self.tick)
            yield SWITCH
        m.holder, m.count = me, 1
        me.held += 1
        return 1

    def do_g(self, me, number, _):
        m = self.mutexes[number]
        if m.holder is not me:
            return -1
        yield from self.point(GIVE)
        m.count -= 1
        if not m.count:
            yield from self.give(m)
        return 1

    def give(self, m):
        me = self.current
        me.held -= 1
        lowered = me.priority != me.base and not me.held
        if lowered:
            self.set_priority(me, me.base)
        m.holder = None
        if len(m.waiting):
            t = next(iter(m.waiting))
            remove(t.event)
            remove(t.state)
            self.add_ready(t)
            if t.priority > me.priority:
                yield SWITCH
        elif lowered:
            yield SWITCH

    def code(self, me):
        me.last = self.tick
        for _ in range(me.script["repeat"]):
            for place, (letter, *arguments) in enumerate(me.script["calls"]):
                a, b = (*arguments, 0, 0)[:2]
                if letter in "nxsrpjq":
                    a = self.tasks.get(a)
                result = -1
                if a is not None:
                    result = yield from getattr(self, f"do_{letter}")(me, a, b)
                if me.number is not None:
                    self.said.append((me.number, place, letter, result, me.priority, self.now))
        yield from self.rest()
        yield from self.delete(me)
        yield SWITCH

    def run(self, until_ms):
        # initialize() creates those that don't wait for another task to
        calls = [("c", k) for k, script in enumerate(self.scripts) if script["start"] == "i"]
        first = Task(None, {"priority": 8, "repeat": 1, "calls": calls}, None)
        first.code = self.code(first)
        self.add_ready(first)
        self.switch_context()
        while True:
            if self.current.work == 0:
                if next(self.current.code) is SWITCH:
                    self.switch_context()
                continue
            if self.now >= until_ms * 1000:
                return self.said
            tick = (self.tick + 1) * 1000
            to = min(self.now + self.current.work, tick)
            self.current.work -= to - self.now
            self.now = to
            if to == tick and self.increment_tick():
                self.switch_context()
