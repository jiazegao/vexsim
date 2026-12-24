"""Process pools for running simulations in parallel, whose workers end with their parent.

A pool's worker processes outlive a parent that is killed rather than shut down (a
benchmark cancelled in the browser app, say), and would go on simulating for nobody. So
each worker watches the process that made the pool and exits as soon as it's gone.
"""

from __future__ import annotations

import multiprocessing
import os
import sys
import threading
import time
from collections.abc import Callable, Sequence
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, as_completed, wait
from concurrent.futures.process import BrokenProcessPool
from multiprocessing.context import BaseContext
from typing import Any

POLL_S = 0.5


class WorkerDied(RuntimeError):
    """A job took its worker process down with it."""

    def __init__(self) -> None:
        super().__init__("its process died: a crash in compiled code, or no memory left")


class _Pool(ProcessPoolExecutor):
    """One that ends even if a process of its own won't. When a process dies the pool is broken: it
    asks the others to end (SIGTERM) and, from Python 3.12 on, waits until they have. One that
    was started with that signal ignored, as whatever started vexsim may have it, never does."""

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        # Broken, it closes the queue to its processes. On Windows Python 3.11 prints a traceback
        # of that, from the queue's own thread, as if it were an error of the program's
        queue = self._call_queue
        said = queue._on_queue_feeder_error

        def quiet(error: Exception, item: Any) -> None:
            if not (self._broken and isinstance(error, OSError)):
                said(error, item)

        queue._on_queue_feeder_error = quiet

    def shutdown(self, wait: bool = True, *, cancel_futures: bool = False) -> None:
        if self._broken:
            for process in list((self._processes or {}).values()):
                process.kill()
        super().shutdown(wait, cancel_futures=cancel_futures)


def process_pool(workers: int, context: BaseContext | None = None) -> ProcessPoolExecutor:
    """A pool of ``workers`` processes that exit when this process does, started the
    ``multiprocessing`` context's way (the default's, if None)."""
    return _Pool(
        max_workers=workers,
        mp_context=context,
        initializer=_watch_parent,
        initargs=(os.getpid(),),
    )


def run_jobs(
    function: Callable[[Any], Any],
    jobs: Sequence[Any],
    workers: int,
    done: Callable[[int, Any], None],
) -> None:
    """``function(job)`` of every job, in worker processes: ``done(index, result)`` as each ends.
    What a job raises is raised here. One that kills its process is done with a ``WorkerDied``,
    and the others still run: that breaks the pool, which can't say whose doing it was, so what
    was left runs again with a process to each job. Once anything is raised (Ctrl+C too), it
    waits only for the jobs its processes already have."""
    left = []
    pool = process_pool(workers)
    try:
        futures = {}
        for index, job in enumerate(jobs):
            try:
                futures[pool.submit(function, job)] = index
            except BrokenProcessPool:
                left.append(index)
        for future in as_completed(futures):
            try:
                result = future.result()
            except BrokenProcessPool:
                left.append(futures[future])
                continue
            done(futures[future], result)
    finally:
        pool.shutdown(cancel_futures=True)
    if left:
        _run_apart(function, jobs, sorted(left), workers, done)


def _run_apart(function, jobs, left: list[int], workers: int, done) -> None:
    """``run_jobs`` for the jobs ``left``, each alone in a pool of one process while it runs. The
    process may die of the job it ran before (memory that one spoiled), so only the first job of
    a process is taken to have killed it: another runs again, in a new process."""
    context = clean_start()  # (the other pools have threads)
    idle = [(process_pool(1, context), False)]  # and whether it has run a job
    again: set[int] = set()
    running: dict[Any, tuple[int, ProcessPoolExecutor, bool]] = {}
    try:
        # (processes that can't even start are no job's doing: raises BrokenProcessPool)
        idle[0][0].submit(os.getpid).result()
        while left or running:
            while left and len(running) < workers:
                index = left.pop(0)
                new = not idle or index in again
                pool, used = (process_pool(1, context), False) if new else idle.pop()
                try:
                    running[pool.submit(function, jobs[index])] = index, pool, used
                except BrokenProcessPool:  # it died after its last job
                    pool.shutdown()
                    left.insert(0, index)
            for future in wait(running, return_when=FIRST_COMPLETED).done:
                index, pool, used = running.pop(future)
                try:
                    result = future.result()
                except BrokenProcessPool:
                    pool.shutdown()
                    if used:
                        again.add(index)
                        left.insert(0, index)
                        continue
                    result = WorkerDied()
                else:
                    idle.append((pool, True))
                done(index, result)
    finally:
        for pool in (*(pool for pool, _ in idle), *(pool for _, pool, _ in running.values())):
            pool.shutdown(cancel_futures=True)


def clean_start() -> BaseContext:
    """Workers started by a process with no threads running (a fork server; spawned where
    there is none), for a pool made by a process that may have threads: forking one can
    deadlock its children."""
    methods = multiprocessing.get_all_start_methods()
    return multiprocessing.get_context("forkserver" if "forkserver" in methods else "spawn")


def default_workers(measuring: bool = False) -> int:
    """All but one of the computer's processors; half of them for jobs whose code is timed
    (``measuring``), as two threads on one core each take longer over the same work."""
    processors = os.cpu_count() or 2
    return max(1, processors // 2 if measuring else processors - 1)


def _watch_parent(parent: int) -> None:
    threading.Thread(target=_exit_when_gone, args=(parent,), daemon=True).start()


def _exit_when_gone(parent: int) -> None:
    if sys.platform == "win32":
        import _winapi

        try:
            handle = _winapi.OpenProcess(_winapi.SYNCHRONIZE, False, parent)
        except OSError:
            return  # it can't be watched
        _winapi.WaitForSingleObject(handle, _winapi.INFINITE)
    else:
        # A worker is the pool maker's child (fork, spawn) or a fork server's (forkserver):
        # either way it's orphaned once its parent changes or the pool maker is gone.
        first = os.getppid()
        while os.getppid() == first and _alive(parent):
            time.sleep(POLL_S)
    os._exit(3)


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True
