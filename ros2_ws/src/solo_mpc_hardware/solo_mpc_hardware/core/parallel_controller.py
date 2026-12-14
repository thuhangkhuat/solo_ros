"""One persistent spawned process per UAV, with coherent fleet-cycle snapshots.

Workers own maps, planners, corridors, solvers and warm starts. Only formation
assignment and prediction exchange remain in the coordinator. No ROS objects or
CasADi objects cross a process boundary. Spawn avoids inheriting DDS/native state.
"""

from dataclasses import dataclass
import math
import multiprocessing as mp
from multiprocessing.connection import wait
import os
import signal
import time
import threading
from types import SimpleNamespace

from .controller import TeamController


class MapSnapshot:
    """Read-only inflated map for the existing formation-slot checks."""

    def __init__(self, cfg):
        self.ox, self.oy = cfg["WORLD_BOUNDS"][:2]
        self.resolution = cfg["GRID_RESOLUTION"]
        self.blocked = None
        self.occupied = None
        self.unknown = None

    def world_to_grid(self, wx, wy):
        return int(math.floor((wx - self.ox) / self.resolution)), int(math.floor((wy - self.oy) / self.resolution))

    def is_blocked(self, ix, iy):
        if self.blocked is None:
            raise RuntimeError("Formation map has not been received")
        height, width = self.blocked.shape
        return not (0 <= ix < width and 0 <= iy < height) or bool(self.blocked[iy, ix])


def vehicle_worker(connection, name, names, cfg):
    """Process entry point; the fleet name list retains all neighbor constraints."""
    # The ROS process owns shutdown. A terminal SIGINT must not interrupt
    # a native solve or the pipe receive before its owner sends stop/terminate.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        controller = TeamController(names, cfg, local_names=[name])
        grid = controller.planners[name].gmap
        # First IPOPT solve of a process can segfault on the Pi (see MPCProblem.warm_up);
        # take that hit here, before "ready", where the parent can respawn us.
        warm_ok = controller.solvers[name].warm_up()
        connection.send({"phase": "ready", "pid": os.getpid(), "vehicle": name,
                         "warm_up_ok": bool(warm_ok)})
        while True:
            job = connection.recv()
            phase, cycle = job["phase"], job["cycle"]
            if phase == "stop":
                return
            started = time.perf_counter()
            try:
                if phase == "map":
                    controller.integrate_scans({name: job["scan"]})
                    # Inflation belongs to the worker as well as ray integration.
                    grid._ensure()
                    payload = {"blocked": grid.blocked, "occupied": grid.L >= grid.occ_logit,
                               "unknown": grid.unknown}
                elif phase == "solve":
                    payload = {"result": controller.solve_vehicle(
                        name, job["states"], job["predictions"], job["guidance"], job["stamp"],
                    ), "n_faces": controller.solvers[name].n_faces}
                else:
                    raise ValueError(f"Unknown worker phase: {phase}")
                connection.send({"phase": phase, "cycle": cycle, "pid": os.getpid(),
                                 "started_wall": started, "finished_wall": time.perf_counter(),
                                 **payload})
            except Exception as exc:
                connection.send({"phase": phase, "cycle": cycle, "pid": os.getpid(),
                                 "error": f"{type(exc).__name__}: {exc}"})
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            connection.send({"phase": "ready", "error": f"{type(exc).__name__}: {exc}"})
        except (EOFError, BrokenPipeError):
            pass
    finally:
        connection.close()


@dataclass
class Worker:
    process: object
    connection: object
    pid: int | None = None
    error: str | None = None
    starting: float | None = None   # perf_counter when a mid-flight respawn began
    reason: str | None = None       # why it was respawned


class ParallelTeamController(TeamController):
    """Same measured-state interface as TeamController; local work is concurrent."""

    def __init__(self, names, cfg, timeout=1.0, startup_timeout=30.0, sequential=False):
        super().__init__(names, cfg, local_names=[])
        self.timeout = timeout
        self.startup_timeout = startup_timeout
        self.restarts = 0
        self.sequential = sequential
        self.workers = {}
        self.vehicle_metrics = {}
        self.cycle = 0
        self.closed = False
        self._cycle_lock = threading.Lock()
        self.planners = {n: SimpleNamespace(gmap=MapSnapshot(cfg)) for n in names}
        self._context = mp.get_context("spawn")
        try:
            for n in names:
                self._spawn(n)
            pending = set(names)
            for attempt in range(1, self.STARTUP_ATTEMPTS + 1):
                ready = self._collect(pending, "ready", None, startup_timeout)
                retry = set()
                for n, message in ready.items():
                    error = message.get("error")
                    if error is None:
                        self.workers[n].pid = message.get("pid")
                        continue
                    # A worker that died (native crash during warm-up) is respawned;
                    # a Python exception or a timeout is a real configuration error.
                    if error.startswith("worker_disconnected") and attempt < self.STARTUP_ATTEMPTS:
                        print(f"[parallel_controller] {n}: worker died during startup "
                              f"(attempt {attempt}/{self.STARTUP_ATTEMPTS}), respawning",
                              flush=True)
                        retry.add(n)
                    else:
                        raise RuntimeError(f"{n}: worker initialization failed: {error}")
                if not retry:
                    break
                for n in retry:
                    self._spawn(n)
                pending = retry
        except BaseException:
            self.close()
            raise

    STARTUP_ATTEMPTS = 8   # first-solve crash is ~30-50% per process; 8 straight is ~0.1-0.4%

    def _spawn(self, n):
        parent, child = self._context.Pipe()
        process = self._context.Process(
            target=vehicle_worker, args=(child, n, self.names, self.cfg),
            name=f"mpc-{n}", daemon=True,
        )
        process.start()
        child.close()
        self.workers[n] = Worker(process, parent)

    def _disable(self, name, reason):
        worker = self.workers[name]
        worker.error = reason
        worker.connection.close()
        if worker.process.is_alive():
            worker.process.terminate()
        worker.process.join(timeout=0.05)
        if worker.process.is_alive():
            worker.process.kill()
            worker.process.join(timeout=0.1)

    def _collect(self, names, phase, cycle, timeout):
        """Collect whichever worker finishes first; one deadline for the phase."""
        pending = {self.workers[n].connection: n for n in names}
        messages = {}
        deadline = time.perf_counter() + timeout
        while pending:
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                break
            for connection in wait(list(pending), timeout=remaining):
                name = pending.pop(connection)
                try:
                    message = connection.recv()
                    if message.get("phase") != phase or (
                        cycle is not None and message.get("cycle") != cycle
                    ):
                        raise ValueError("Worker response does not match the active cycle")
                    messages[name] = message
                except (EOFError, OSError, ValueError) as exc:
                    reason = f"worker_disconnected: {exc}"
                    self._fail(name, phase, reason)
                    messages[name] = {"error": reason}
        for name in pending.values():
            reason = f"worker_timeout: {phase}"
            self._fail(name, phase, reason)
            messages[name] = {"error": reason}
        return messages

    def _fail(self, name, phase, reason):
        """Startup failures are handled by __init__; a worker lost mid-flight is respawned.

        One stalled cycle (a Pi stall of ~1 s, seen in flight with bag and capture
        writes on the SD card) used to disable the worker for the rest of the
        session: the vehicle hovered until the pilot took over. The respawned
        worker starts with an empty map (rebuilt from the next scans) and no
        warm start; until it reports ready its cycles fail with worker_restarting.
        """
        if phase == "ready" or self.closed:
            self._disable(name, reason)
        else:
            self._restart(name, reason)

    def _restart(self, name, reason):
        self._disable(name, reason)
        self.restarts += 1
        print(f"[parallel_controller] {name}: {reason}; respawning worker "
              f"(restart {self.restarts})", flush=True)
        self._spawn(name)
        self.workers[name].starting = time.perf_counter()
        self.workers[name].reason = reason

    def _poll_restart(self, name):
        """Non-blocking: True once a respawned worker reported ready."""
        worker = self.workers[name]
        try:
            if worker.connection.poll(0):
                message = worker.connection.recv()
                if message.get("phase") == "ready" and message.get("error") is None:
                    worker.pid, worker.starting = message.get("pid"), None
                    print(f"[parallel_controller] {name}: worker ready again after "
                          f"{worker.reason}", flush=True)
                    return True
                self._restart(name, f"worker_restart_failed: {message.get('error')}")
                return False
        except (EOFError, OSError) as exc:
            self._restart(name, f"worker_restart_failed: {exc}")
            return False
        if time.perf_counter() - worker.starting > self.startup_timeout:
            self._restart(name, "worker_restart_failed: startup timeout")
        return False

    def _dispatch(self, phase, jobs):
        if self.sequential and phase == 'solve':
            deadline = time.perf_counter() + self.timeout
            messages = {}
            for name, job in jobs.items():
                remaining = deadline - time.perf_counter()
                if remaining <= 0:
                    messages[name] = {'error': 'fleet_solve_deadline'}
                else:
                    messages.update(self._dispatch_batch(phase, {name: job}, remaining))
            return messages
        return self._dispatch_batch(phase, jobs, self.timeout)

    def _dispatch_batch(self, phase, jobs, timeout):
        pending, messages = set(), {}
        for n, job in jobs.items():
            worker = self.workers[n]
            if worker.starting is not None and not self._poll_restart(n):
                messages[n] = {"error": "worker_restarting"}
                continue
            worker = self.workers[n]
            if worker.error:
                messages[n] = {"error": worker.error}
                continue
            try:
                worker.connection.send({"phase": phase, "cycle": self.cycle, **job})
                pending.add(n)
            except (BrokenPipeError, EOFError, OSError) as exc:
                reason = f"worker_disconnected: {exc}"
                self._fail(n, phase, reason)
                messages[n] = {"error": reason}
        messages.update(self._collect(pending, phase, self.cycle, timeout))
        return messages

    def step(self, states, scans, stamp, seers, tracker=None):
        if not self._cycle_lock.acquire(blocking=False):
            raise RuntimeError('A fleet cycle is already in progress')
        try:
            return self._step(states, scans, stamp, seers, tracker)
        finally:
            self._cycle_lock.release()

    def _step(self, states, scans, stamp, seers, tracker=None):
        if self.closed:
            raise RuntimeError("Parallel controller is closed")
        self.cycle += 1
        self.vehicle_metrics = {}
        # Capture predictions before dispatch; no within-cycle solve feeds another.
        predictions = self.neighbor_predictions(states, stamp)
        mapped = self._dispatch("map", {n: {"scan": scans[n]} for n in self.names})
        if any("error" in m for m in mapped.values()):
            # Assignment requires all maps. Do not use a missing/stale map as free.
            return {n: {"ok": False, "reason": mapped[n].get("error", "fleet_mapping_failed")}
                    for n in self.names}
        for n, message in mapped.items():
            for key in ('blocked', 'occupied', 'unknown'):
                setattr(self.planners[n].gmap, key, message[key])
        guidance = self.prepare_guidance(states, predictions, stamp, seers, tracker)
        solved = self._dispatch("solve", {n: dict(states=states, predictions=predictions,
                                                 guidance=guidance[n], stamp=stamp) for n in self.names})
        results = {}
        for n, message in solved.items():
            if "error" in message:
                results[n] = {"ok": False, "reason": message["error"]}
                continue
            result = message["result"]
            self.vehicle_metrics[n] = {
                "worker_pid": message["pid"], "cycle": self.cycle,
                "mapping_ms": (mapped[n]["finished_wall"]-mapped[n]["started_wall"])*1000,
                "planning_and_solve_ms": (message["finished_wall"]-message["started_wall"])*1000,
                "map_started_wall": mapped[n]["started_wall"],
                "map_finished_wall": mapped[n]["finished_wall"],
                "solve_started_wall": message["started_wall"],
                "solve_finished_wall": message["finished_wall"],
                "corridor_faces": message["n_faces"],
            }
            result.update(self.vehicle_metrics[n])
            results[n] = result
            if result["ok"]:
                self.predictions[n] = result["prediction"].copy()
                self.prediction_stamps[n] = stamp
        return {n: results[n] for n in self.names}

    def close(self):
        """Wait for the bounded active cycle before closing its pipes."""
        with self._cycle_lock:
            self._close()

    def _close(self):
        """Bounded shutdown, including workers stalled inside a native solve."""
        if self.closed:
            return
        self.closed = True
        for worker in self.workers.values():
            if not worker.error:
                try:
                    worker.connection.send({"phase": "stop", "cycle": self.cycle})
                except (BrokenPipeError, EOFError, OSError):
                    pass
        deadline = time.perf_counter() + 1.0
        for worker in self.workers.values():
            worker.process.join(timeout=max(0, deadline-time.perf_counter()))
            if worker.process.is_alive():
                worker.process.terminate()
                worker.process.join(timeout=0.1)
                if worker.process.is_alive():
                    worker.process.kill()
                    worker.process.join(timeout=0.1)
            worker.connection.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
