"""SkillNode's locks never deadlock the node: a static lock-order check (BUG-201).

At the Sitting of 2026-12-09 `_hc_service` held `_reload_lock` and called
`_observations`, which reached `_attempt_running` and its own
`with self._reload_lock:`. `threading.Lock` is not reentrant, so the tick
blocked forever and, with it, every callback of the node (parameter
services, the action cancel, BUG-197's Fault watch). The offline gate never
saw it: the path ran only while mocap reported the Robot frame unsettled.
One fix closes one path; this test closes the class, for every path the
source spells out, whatever runtime condition it needs.

What it checks, over the AST of `SkillNode` (no ROS, no node built):
  1. no method of SkillNode is defined twice (a silent override hides which
     body, and which locks, actually run: `_attempt_running` was defined
     twice when BUG-201 was found);
  2. no `threading.Lock` is acquired, blocking, while it may already be held
     by the same thread (a self-edge: a certain deadlock on that path);
  3. the held-while-acquiring graph between locks has no cycle (two threads
     taking two locks in opposite orders can deadlock each other).

How "held" is found: `with self._x_lock:` holds the lock for its body;
`self._x_lock.acquire(...)` holds it for the statements that follow in the
same block, until a statement that calls `self._x_lock.release()` (the
usual `try/finally: if got_lock: release()`). A call `self.m(...)` made
while holding locks inherits everything `m` may acquire, transitively.
An `acquire(blocking=False)` never waits, so it is not an edge target.

Known limits (each one is a way a deadlock could still hide):
  - callables handed to other objects (the SkillExecutor's `observations=`,
    `observer=` and friends, timers, subscriptions) are not followed: they
    run on the executor's or the node's own threads, judged at their source;
  - locks in other modules are not modelled;
  - dynamic dispatch (`getattr`, a bound method stored in a field) is not
    followed;
  - the held set after an `if` is the conservative union of its branches,
    so a lock acquired in only one branch counts as held after it.
"""
from __future__ import annotations

import ast
import collections
import pathlib
import textwrap

SKILL_NODE = (pathlib.Path(__file__).resolve().parents[2]
              / 'ros_ws' / 'src' / 'jugglebot' / 'jugglebot' / 'skill_node.py')


def _lock_attr(expr):
    """``self._x_lock`` -> ``'_x_lock'``, else None."""
    if (isinstance(expr, ast.Attribute) and isinstance(expr.value, ast.Name)
            and expr.value.id == 'self' and expr.attr.endswith('_lock')):
        return expr.attr
    return None


def _calls(node):
    """Every Call under ``node``, not descending into nested defs/lambdas
    (they run later, on whatever thread calls them)."""
    out = []

    def rec(n):
        for ch in ast.iter_child_nodes(n):
            if isinstance(ch, (ast.FunctionDef, ast.AsyncFunctionDef,
                               ast.Lambda, ast.ClassDef)):
                continue
            if isinstance(ch, ast.Call):
                out.append(ch)
            rec(ch)
    if isinstance(node, ast.Call):
        out.append(node)
    rec(node)
    return out


def _is_nonblocking(call):
    for kw in call.keywords:
        if (kw.arg == 'blocking' and isinstance(kw.value, ast.Constant)
                and kw.value.value is False):
            return True
    return bool(call.args and isinstance(call.args[0], ast.Constant)
                and call.args[0].value is False)


class LockModel:
    """The lock facts of one class: per method, the locks it acquires (with
    what it already holds) and the methods it calls (with what it holds)."""

    def __init__(self, source: str, class_name: str):
        tree = ast.parse(source)
        cls = [n for n in tree.body
               if isinstance(n, ast.ClassDef) and n.name == class_name][0]
        defs = [f for f in cls.body
                if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))]
        counts = collections.Counter(f.name for f in defs)
        self.duplicates = sorted(n for n, c in counts.items() if c > 1)
        self.methods = {f.name: f for f in defs}
        self.plain_locks = self._plain_locks(cls)
        # method -> [(held tuple, lock, lineno, blocking)]
        self.acquires = collections.defaultdict(list)
        # method -> [(held tuple, callee, lineno)]
        self.callsites = collections.defaultdict(list)
        for name, f in self.methods.items():
            self._block(name, f.body, ())

    @staticmethod
    def _plain_locks(cls):
        """Fields assigned ``threading.Lock()`` (not RLock) anywhere."""
        out = set()
        for n in ast.walk(cls):
            if (isinstance(n, ast.Assign) and len(n.targets) == 1
                    and _lock_attr(n.targets[0])
                    and isinstance(n.value, ast.Call)
                    and isinstance(n.value.func, ast.Attribute)
                    and n.value.func.attr == 'Lock'):
                out.add(_lock_attr(n.targets[0]))
        return out

    # -- the walk ----------------------------------------------------------
    def _expr(self, m, node, held):
        """Record the calls and acquires in an expression evaluated while
        ``held``; return the locks it acquires (held afterwards)."""
        got = []
        for c in _calls(node):
            f = c.func
            if isinstance(f, ast.Attribute) and f.attr == 'acquire':
                lk = _lock_attr(f.value)
                if lk:
                    self.acquires[m].append(
                        (held, lk, c.lineno, not _is_nonblocking(c)))
                    got.append(lk)
                    continue
            if (isinstance(f, ast.Attribute) and isinstance(f.value, ast.Name)
                    and f.value.id == 'self' and f.attr in self.methods):
                self.callsites[m].append((held, f.attr, c.lineno))
        return got

    @staticmethod
    def _released(stmt):
        out = set()
        for c in _calls(stmt):
            f = c.func
            if isinstance(f, ast.Attribute) and f.attr == 'release':
                lk = _lock_attr(f.value)
                if lk:
                    out.add(lk)
        return out

    def _block(self, m, stmts, held):
        for s in stmts:
            held = self._stmt(m, s, held)
        return held

    def _stmt(self, m, s, held):
        if isinstance(s, (ast.FunctionDef, ast.AsyncFunctionDef,
                          ast.ClassDef)):
            return held
        if isinstance(s, (ast.With, ast.AsyncWith)):
            inner = held
            for it in s.items:
                lk = _lock_attr(it.context_expr)
                if lk:
                    self.acquires[m].append((inner, lk, s.lineno, True))
                    inner = inner + (lk,)
                else:
                    inner = inner + tuple(self._expr(m, it.context_expr,
                                                     inner))
            self._block(m, s.body, inner)
            return held
        if isinstance(s, ast.Try):
            after = self._block(m, s.body, held)
            for h in s.handlers:
                self._block(m, h.body, held)
            after = self._block(m, s.orelse, after)
            after = self._block(m, s.finalbody, after)
            return after
        if isinstance(s, (ast.If, ast.While)):
            got = self._expr(m, s.test, held)
            inner = held + tuple(got)
            a = self._block(m, s.body, inner)
            b = self._block(m, s.orelse, inner)
            union = inner + tuple(x for x in a + b if x not in inner)
            rel = self._released(s)
            return tuple(x for x in dict.fromkeys(union) if x not in rel)
        if isinstance(s, (ast.For, ast.AsyncFor)):
            got = self._expr(m, s.iter, held)
            inner = held + tuple(got)
            self._block(m, s.body, inner)
            self._block(m, s.orelse, inner)
            return inner
        got = self._expr(m, s, held)
        rel = self._released(s)
        return tuple(x for x in held + tuple(got) if x not in rel)

    # -- the graph ---------------------------------------------------------
    def may_acquire(self, m, _memo=None, _stack=()):
        """{(lock, 'method:line')} that a call to ``m`` may block on."""
        memo = {} if _memo is None else _memo
        if m in memo:
            return memo[m]
        if m in _stack:
            return set()
        out = {(lk, '%s:%d' % (m, ln))
               for _h, lk, ln, blocking in self.acquires[m] if blocking}
        for _h, callee, _ln in self.callsites[m]:
            out |= self.may_acquire(callee, memo, _stack + (m,))
        memo[m] = out
        return out

    def edges(self):
        """{(held, acquired): ['where', ...]}: lock ``acquired`` is taken,
        blocking, while ``held`` is held by the same thread."""
        memo = {}
        out = collections.defaultdict(list)
        for m in self.methods:
            for held, lk, ln, blocking in self.acquires[m]:
                if blocking:
                    for h in held:
                        out[(h, lk)].append('%s:%d' % (m, ln))
            for held, callee, ln in self.callsites[m]:
                if not held:
                    continue
                for lk, where in self.may_acquire(callee, memo):
                    for h in held:
                        out[(h, lk)].append('%s:%d -> %s' % (m, ln, where))
        return out

    def self_deadlocks(self):
        return {k: v for k, v in self.edges().items()
                if k[0] == k[1] and k[0] in self.plain_locks}

    def cycles(self):
        """Cycles of length >= 2 in the lock-order graph."""
        graph = collections.defaultdict(set)
        for a, b in self.edges():
            if a != b:
                graph[a].add(b)
        found = set()

        def dfs(start, node, path):
            for nxt in graph[node]:
                if nxt == start:
                    cyc = tuple(path)
                    k = min(range(len(cyc)), key=lambda i: cyc[i])
                    found.add(cyc[k:] + cyc[:k])
                elif nxt not in path and nxt > start:
                    dfs(start, nxt, path + [nxt])
        for s in sorted(graph):
            dfs(s, s, [s])
        return sorted(found)


def _model(src=None):
    if src is None:
        return LockModel(SKILL_NODE.read_text(), 'SkillNode')
    return LockModel(textwrap.dedent(src), 'N')


# ── the live node ───────────────────────────────────────────────────────────

def test_skill_node_defines_every_method_once():
    assert _model().duplicates == []


def test_skill_node_never_reacquires_a_lock_it_holds():
    bad = _model().self_deadlocks()
    assert not bad, 'self-deadlock paths:\n' + '\n'.join(
        '%s: %s' % (k[0], '; '.join(sorted(v)[:5])) for k, v in bad.items())


def test_skill_node_lock_order_has_no_cycle():
    assert _model().cycles() == []


def test_the_model_sees_the_live_node_s_locks():
    """Guards the checker itself: a refactor that renamed the locks or the
    class would otherwise pass the three tests above vacuously."""
    m = _model()
    assert {'_reload_lock', '_tick_lock'} <= m.plain_locks
    assert any(lk == '_reload_lock' for v in m.acquires.values()
               for _h, lk, _l, _b in v)
    assert any(lk == '_tick_lock' for v in m.acquires.values()
               for _h, lk, _l, _b in v)
    assert len(m.edges()) >= 1


# ── the checker on known shapes ─────────────────────────────────────────────

_BUG_201 = '''
import threading
class N:
    def __init__(self):
        self._reload_lock = threading.Lock()
    def _attempt_running(self):
        with self._reload_lock:
            return True
    def _observations(self):
        return self._settled or self._attempt_running()
    def _service(self):
        with self._reload_lock:
            return self._observations()
'''


def test_the_checker_finds_the_bug_201_shape():
    bad = _model(_BUG_201).self_deadlocks()
    assert list(bad) == [('_reload_lock', '_reload_lock')]
    assert any('_service' in w and '_attempt_running' in w
               for w in bad[('_reload_lock', '_reload_lock')])


def test_the_checker_passes_the_bug_201_fix():
    fixed = _BUG_201.replace(
        '''        with self._reload_lock:
            return self._observations()''',
        '''        obs = self._observations()
        with self._reload_lock:
            return obs''')
    assert _model(fixed).self_deadlocks() == {}


def test_the_checker_follows_acquire_until_release():
    src = '''
    import threading
    class N:
        def __init__(self):
            self._tick_lock = threading.Lock()
        def _inner(self):
            with self._tick_lock:
                pass
        def tick(self):
            if not self._tick_lock.acquire(blocking=False):
                return
            try:
                self._inner()
            finally:
                self._tick_lock.release()
            self._inner()
    '''
    bad = _model(src).self_deadlocks()
    where = bad[('_tick_lock', '_tick_lock')]
    # the call inside the try is flagged; the one after the release is not
    assert len(where) == 1 and 'tick:13' in where[0]


def test_a_nonblocking_acquire_is_not_a_deadlock():
    src = '''
    import threading
    class N:
        def __init__(self):
            self._a_lock = threading.Lock()
        def f(self):
            with self._a_lock:
                self._a_lock.acquire(blocking=False)
    '''
    assert _model(src).self_deadlocks() == {}


def test_an_rlock_may_be_reentered():
    src = '''
    import threading
    class N:
        def __init__(self):
            self._a_lock = threading.RLock()
        def g(self):
            with self._a_lock:
                pass
        def f(self):
            with self._a_lock:
                self.g()
    '''
    assert _model(src).self_deadlocks() == {}


def test_the_checker_finds_a_two_lock_cycle():
    src = '''
    import threading
    class N:
        def __init__(self):
            self._a_lock = threading.Lock()
            self._b_lock = threading.Lock()
        def f(self):
            with self._a_lock:
                with self._b_lock:
                    pass
        def g(self):
            with self._b_lock:
                self.h()
        def h(self):
            with self._a_lock:
                pass
    '''
    assert _model(src).cycles() == [('_a_lock', '_b_lock')]


def test_the_checker_finds_a_duplicate_method():
    src = '''
    class N:
        def f(self):
            pass
        def f(self):
            pass
    '''
    assert _model(src).duplicates == ['f']
