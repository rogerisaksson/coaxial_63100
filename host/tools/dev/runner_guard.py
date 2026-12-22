#!/usr/bin/env python3
"""A run's macOS jobs waited on in GitHub's queue, a last heat on Linux in their place: no restart.

    python3 host/tools/dev/runner_guard.py watch --run RUN_ID --self-job guard [--heat]
    python3 host/tools/dev/runner_guard.py release --run RUN_ID
    python3 host/tools/dev/runner_guard.py verdict --run RUN_ID
    python3 host/tools/dev/runner_guard.py away --run RUN_ID

GitHub's hosted macOS pool leaves a job queued for minutes, at times for most of an hour, and a job's
`timeout-minutes` does not tick while it is queued; at times GitHub drops one after a quarter of an hour, no step
run. Of 115 macOS jobs of 45 gate runs 14 queued more than 360 s and then ran, the longest 2522 s; 17 of the 18 that
ended with no step were cancelled by the guard this one replaces, which restarted runs whose jobs would have
started. The run's own guard job waits with them.
With `--heat`, once every other job is done and a macOS job has queued HEAT_S unstarted or was dropped, the guard says
`stalled=true` (GITHUB_OUTPUT) and the run's heat job runs the macOS parts on the reference's runner, x86-64 Linux -
the pool that always answers; an arm64 heat queued behind the same shortage - while macOS keeps its
place in the queue; `release` then waits for macOS till it has queued STALL_S and cancels the run where it still has
not started - a job cannot be cancelled alone, so that run ends cancelled, its heat the verdict (tools/dev/ci.py
`covered`). A macOS job may fail without failing its run (the gate's `continue-on-error`), so one GitHub drops leaves
the run to `verdict`, its last job: red where a macOS job ran and failed, or never ran with no green heat in its
place; green otherwise. GitHub still shows a run red where it dropped a job of it, whatever stood in: so the
run's plan first asks `away` which platforms GitHub gave no machine within AWAY_S - by the newest job asked of each's
own runners in the gate's recent runs - and lays those platforms' parts on their stand-in's runner from the start
(tools/dev/workflow.py), no machine of theirs asked for, till AWAY_S has passed and one is tried again. A macOS job that starts meanwhile runs, and the run ends green of both. Without `--heat` the run is
cancelled at STALL_S. Standard library alone: runs on a bare `ubuntu-latest` with `GITHUB_TOKEN`.
"""
import argparse
import datetime
import json
import os
import sys
import time
import urllib.error
import urllib.request
from typing import Any

#: How long the run's last jobs, unstarted macOS ones, may queue before the run is cancelled, s: half an hour, past a
#: whole run's twenty minutes and past the quarter to twenty-six minutes at which GitHub drops one itself. And before
#: the heat runs in their place, s: past nine queues of ten (489 s).
STALL_S, HEAT_S = 1800.0, 600.0
#: How long after GitHub last gave a platform no machine its machines are not asked for, s: a run an hour tries them.
AWAY_S = 3600.0
#: Polling cadence, the watch's horizon past the stall and the HTTP timeout, s.
POLL_S, HORIZON_S, HTTP_TIMEOUT_S = 60.0, 300.0, 20.0
#: GitHub REST page size, its empty answer's code and the CLI's usage exit code.
PER_PAGE, HTTP_NO_CONTENT, EXIT_USAGE = 100, 204, 2
#: GitHub REST API base URL.
API_ROOT = 'https://api.github.com'
#: The platforms whose jobs may be stood in for, as their runners' labels and their jobs' names tell them: the keys of
#: `tools.dev.spread.FALLBACK` (tests/test_spread.py holds the two alike; this tool runs before anything is installed).
STOOD_IN = ('macos',)


def is_macos_job(job: dict[str, Any]) -> bool:
    """Whether `job` asks for a machine of a platform that has a stand-in (STOOD_IN): by its runner's labels, by its
    name where it tells none. A job run on the stand-in's runner is none."""
    told = [str(label).lower() for label in job.get('labels') or ()] or [str(job.get('name', '')).lower()]
    return any(word in text for word in STOOD_IN for text in told)


def _timestamp_s(stamp: Any) -> float:
    """An ISO-8601 UTC timestamp as Unix seconds, 0.0 where absent."""
    text = str(stamp or '').strip()
    if not text:
        return 0.0
    return datetime.datetime.fromisoformat(text[:-1] + '+00:00' if text.endswith('Z') else text).timestamp()


def _queued_s(job: dict[str, Any], now_s: float) -> float:
    """How long `job` has queued since it was created, s; 0 where its stamp is absent."""
    origin = _timestamp_s(job.get('created_at')) or _timestamp_s(job.get('started_at'))
    return max(0.0, now_s - origin) if origin > 0.0 else 0.0


def _dropped(job: dict[str, Any]) -> bool:
    """Whether GitHub ended the macOS `job` with no step run."""
    return (job.get('status') == 'completed' and is_macos_job(job) and not job.get('steps')
            and job.get('conclusion') in ('cancelled', 'failure'))


def _waiting(job: dict[str, Any]) -> bool:
    """Whether `job` is a macOS job queued with no step run."""
    return job.get('status') != 'in_progress' and is_macos_job(job) and not job.get('steps')


def watch_decision(jobs: list[dict[str, Any]], now_s: float, self_job: str = 'guard',
                   stall_s: float = STALL_S) -> tuple[str, str]:
    """('done' | 'wait' | 'stalled', why) for a live run's `jobs` as its guard job `self_job` sees them: stalled where
    unstarted macOS jobs alone are left, the oldest queued `stall_s`, or where GitHub dropped one unstarted."""
    peers = [job for job in jobs if str(job.get('name', '')) != self_job]
    pending = [job for job in peers if job.get('status') != 'completed']
    dropped = sum(map(_dropped, peers))
    if not pending:
        return ('stalled', '%d macOS job(s) dropped unstarted' % dropped) if dropped else ('done', 'every other job completed')
    if not all(map(_waiting, pending)):
        return 'wait', 'jobs running, or others than macOS queued'
    waited = max(_queued_s(job, now_s) for job in pending)
    if waited < stall_s:
        return 'wait', 'macOS queued %.0f s of %.0f' % (waited, stall_s)
    return 'stalled', 'macOS queued %.0f s with nothing else left' % waited


def _api(method: str, path: str, token: str) -> Any:
    """An authenticated GitHub REST request's answer, with a timeout."""
    headers = {'Accept': 'application/vnd.github+json', 'Authorization': 'Bearer ' + token,
               'User-Agent': 'coaxial-runner-guard'}
    req = urllib.request.Request(API_ROOT + path, method=method, headers=headers)
    with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as resp:
        if resp.status == HTTP_NO_CONTENT:
            return {}
        body = resp.read().decode('utf-8', 'replace').strip()
        return json.loads(body) if body else {}


def _run_jobs(repo: str, token: str, run_id: int) -> list[dict[str, Any]]:
    """Every job of `run_id`, across pages."""
    out: list[dict[str, Any]] = []
    page = 1
    while True:
        data = _api('GET', '/repos/%s/actions/runs/%d/jobs?per_page=%d&page=%d' % (repo, run_id, PER_PAGE, page), token)
        batch = list(data.get('jobs', ()))
        out.extend(batch)
        if len(batch) < PER_PAGE:
            return out
        page += 1


def stalled(told: str) -> None:
    """`stalled=true` said to the job's outputs, the file `told` (GITHUB_OUTPUT)."""
    with open(told, 'a', encoding='utf-8') as out:
        out.write('stalled=true\n')


def watched(repo: str, token: str, run_id: int, self_job: str, heat: bool) -> int:
    """`run_id` watched till its other jobs complete; where macOS alone has queued STALL_S, said so for the heat
    (`heat`) or the run cancelled: 0."""
    deadline = time.monotonic() + STALL_S + HORIZON_S
    while time.monotonic() < deadline:
        action, reason = watch_decision(_run_jobs(repo, token, run_id), time.time(), self_job,
                                        HEAT_S if heat else STALL_S)
        print('runner_guard watch: %s - %s' % (action, reason), flush=True)
        if action == 'stalled' and heat:
            stalled(os.environ['GITHUB_OUTPUT'])
        elif action == 'stalled':
            _api('POST', '/repos/%s/actions/runs/%d/cancel' % (repo, run_id), token)
        if action != 'wait':
            return 0
        time.sleep(min(POLL_S, max(0.0, deadline - time.monotonic())))
    print('runner_guard watch: horizon reached; the queue left as it is', flush=True)
    return 0


def release_decision(jobs: list[dict[str, Any]], now_s: float) -> tuple[str, str]:
    """('done' | 'wait' | 'cancel', why) for a run's `jobs` after its heat: cancel where a macOS job has queued STALL_S
    unstarted."""
    left = [job for job in jobs if is_macos_job(job) and job.get('status') == 'queued' and not job.get('steps')]
    if not left:
        return 'done', 'no macOS job left queued'
    waited = max(_queued_s(job, now_s) for job in left)
    if waited < STALL_S:
        return 'wait', '%d macOS job(s) queued %.0f s of %.0f' % (len(left), waited, STALL_S)
    return 'cancel', '%d macOS job(s) queued %.0f s, never started; cancelling the run' % (len(left), waited)


def released(repo: str, token: str, run_id: int) -> int:
    """`run_id` waited on after its heat till its macOS jobs start, cancelled where one has queued STALL_S: 0."""
    deadline = time.monotonic() + STALL_S + HORIZON_S
    while time.monotonic() < deadline:
        action, reason = release_decision(_run_jobs(repo, token, run_id), time.time())
        print('runner_guard release: %s - %s' % (action, reason), flush=True)
        if action == 'cancel':
            _api('POST', '/repos/%s/actions/runs/%d/cancel' % (repo, run_id), token)
        if action != 'wait':
            return 0
        time.sleep(min(POLL_S, max(0.0, deadline - time.monotonic())))
    return 0


def _amiss(jobs: list[dict[str, Any]], heat: str) -> tuple[int, int, list[bool]]:
    """(the macOS jobs that ran and did not end green, those that never ran, each `heat` job's green) of `jobs`."""
    stands_in = [str(job.get('name', '')).startswith(heat) for job in jobs]
    amiss = [bool(job.get('steps')) for job, stood in zip(jobs, stands_in)
             if is_macos_job(job) and not stood and job.get('conclusion') not in ('success', 'skipped')]
    return sum(amiss), len(amiss) - sum(amiss), [job.get('conclusion') == 'success'
                                                for job, stood in zip(jobs, stands_in) if stood]


def verdict_decision(jobs: list[dict[str, Any]], heat: str = 'heat') -> tuple[str, str]:
    """('green' | 'red', why) for a run's macOS `jobs`, which may fail without failing the run: red where one ran and
    failed, or never ran and the `heat` jobs in its place are not all green."""
    failed, unrun, heats = _amiss(jobs, heat)
    if failed:
        return 'red', '%d macOS job(s) ran and failed' % failed
    if unrun and not (heats and all(heats)):
        return 'red', '%d macOS job(s) never ran and no green heat stood in' % unrun
    return 'green', '%d macOS job(s) never ran, %d heat job(s) green in their place' % (unrun, len(heats))


def away_decision(jobs: list[dict[str, Any]], now_s: float) -> list[str]:
    """The platforms of STOOD_IN GitHub gives no machine now, by `jobs` of the gate's recent runs: the newest job asked
    of a platform's own runners was dropped unstarted within AWAY_S, or queues unstarted past HEAT_S."""
    out = []
    for word in STOOD_IN:
        own = [job for job in jobs if any(word in str(label).lower() for label in job.get('labels') or ())]
        ended = sorted((_timestamp_s(job.get('completed_at')), _dropped(job)) for job in own
                       if job.get('status') == 'completed')
        waits = [_queued_s(job, now_s) for job in own if job.get('status') == 'queued' and not job.get('steps')]
        lost = bool(ended) and ended[-1][1] and now_s - ended[-1][0] < AWAY_S
        out += [word] * (lost or max(waits, default=0.0) >= HEAT_S)
    return out


def _recent_jobs(repo: str, token: str, but: int) -> list[dict[str, Any]]:
    """Every job of the gate's runs created within AWAY_S and HEAT_S of now, the run `but` aside."""
    since = datetime.datetime.fromtimestamp(time.time() - AWAY_S - HEAT_S, datetime.timezone.utc)
    runs = _api('GET', '/repos/%s/actions/workflows/gate.yml/runs?per_page=%d&created=%%3E%s' % (
        repo, PER_PAGE, since.strftime('%Y-%m-%dT%H:%M:%SZ')), token).get('workflow_runs', ())
    return [job for run in runs if int(run['id']) != but for job in _run_jobs(repo, token, int(run['id']))]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    parser.add_argument('mode', choices=('watch', 'release', 'verdict', 'away'))
    parser.add_argument('--run', dest='run_id', type=int, default=0)
    parser.add_argument('--self-job', default='guard')
    parser.add_argument('--heat', action='store_true', help='a stall said to the run (stalled=true), not cancelled')
    args = parser.parse_args(argv)
    repo, token = os.environ.get('GITHUB_REPOSITORY', ''), os.environ.get('GITHUB_TOKEN', '')
    if not args.run_id or not repo or not token:
        print('runner_guard: --run, GITHUB_REPOSITORY and GITHUB_TOKEN are required', file=sys.stderr)
        return EXIT_USAGE
    try:
        if args.mode == 'away':
            print(' '.join(away_decision(_recent_jobs(repo, token, args.run_id), time.time())))
            return 0
        if args.mode == 'release':
            return released(repo, token, args.run_id)
        if args.mode == 'verdict':
            action, reason = verdict_decision(_run_jobs(repo, token, args.run_id))
            print('runner_guard verdict: %s - %s' % (action, reason), flush=True)
            return int(action == 'red')
        return watched(repo, token, args.run_id, args.self_job, args.heat)
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        print('runner_guard: GitHub API unavailable (%s); the run left as it is' % exc, flush=True)
        return 0


if __name__ == '__main__':
    sys.exit(main())
