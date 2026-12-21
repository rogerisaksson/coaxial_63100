#!/usr/bin/env python3
"""Quota-aware guard for GitHub hosted macOS runner stalls and acquisition drops.

    python3 host/tools/dev/runner_guard.py watch --run RUN_ID --self-job guard
    python3 host/tools/dev/runner_guard.py retry --run RUN_ID [--self-run SELF_RUN_ID]
    python3 host/tools/dev/runner_guard.py prune

GitHub's hosted macOS arm64 pool (`macos-latest`, MacCloud) occasionally drops jobs after 15-20 minutes in queue
without starting a single step (`steps: []`), and job `timeout-minutes` does not tick while queued. Standard library
alone: runs directly on bare `ubuntu-latest` with `GITHUB_TOKEN`.

Free public-repository concurrency limits (FREE_TOTAL_SLOTS, FREE_MACOS_SLOTS) are respected explicitly: whenever
active `in_progress` jobs across the repository already saturate the account's free-tier slots, the guard waits or
defers instead of cancelling queued jobs or thrashing retries. Real test failures (`steps` non-empty) and superseded
push runs are never retried. Completed `runner-guard` runs are pruned automatically so green gates leave zero spam.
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

#: GitHub Free public-repository concurrent job limits: total across all runners, and macOS specifically.
FREE_TOTAL_SLOTS, FREE_MACOS_SLOTS = 20, 5
#: Reserve headroom below the free-tier ceilings before treating the account as saturated.
TOTAL_HEADROOM, MACOS_HEADROOM = 2, 1
#: Maximum workflow attempts allowed across automatic runner-drop recovery.
MAX_ATTEMPTS = 3
#: Minimum time a queued macOS job waits with all peer jobs done before cancelling to switch pools, s.
STALL_S = 360.0
#: Polling cadence, watch horizon, deferred-retry horizon, completion wait horizon, completion poll, HTTP timeout, s.
POLL_S, WATCH_S, DEFER_S, COMPLETE_WAIT_S, WAIT_POLL_S, HTTP_TIMEOUT_S = 30.0, 1200.0, 300.0, 120.0, 5.0, 20.0
#: GitHub REST page size, HTTP empty/missing/unprocessable codes, and CLI usage exit code.
PER_PAGE, HTTP_NO_CONTENT, HTTP_NOT_FOUND, HTTP_UNPROCESSABLE, EXIT_USAGE = 100, 204, 404, 422, 2
#: Alternate Apple Silicon runner pool selected on attempt 2 when `macos-latest` stalls.
MACOS_FALLBACK = 'macos-15'
#: Guard job names ignored when inspecting target-run failures or active workload counts.
GUARD_JOBS = ('guard',)
#: Guard workflow file dispatched on stalls/drops and pruned once completed.
GUARD_WORKFLOW = 'runner_guard.yml'
#: GitHub REST API base URL.
API_ROOT = 'https://api.github.com'


def is_macos_job(job: dict[str, Any]) -> bool:
    """Whether `job` targets a macOS runner by its labels or job name."""
    labels = [str(label).lower() for label in job.get('labels', ())]
    name = str(job.get('name', '')).lower()
    return any('macos' in label for label in labels) or 'macos' in name


def is_runner_drop(job: dict[str, Any]) -> bool:
    """Whether `job` ended before any step started (`steps` empty), matching runner acquisition failure."""
    return job.get('conclusion') in ('cancelled', 'failure') and not job.get('steps')


def is_saturated(active_total: int, active_macos: int) -> bool:
    """Whether live `in_progress` jobs across the repository already saturate GitHub free-tier concurrency."""
    return (active_total >= FREE_TOTAL_SLOTS - TOTAL_HEADROOM
            or active_macos >= FREE_MACOS_SLOTS - MACOS_HEADROOM)


def active_counts(jobs_lists: list[list[dict[str, Any]]], ignore_ids: tuple[int, ...] = ()) -> tuple[int, int]:
    """Count live `in_progress` `(total, macos)` workload jobs across active runs, excluding guard jobs."""
    skipped = set(ignore_ids)
    total, macos = 0, 0
    for jobs in jobs_lists:
        for job in jobs:
            if job.get('status') != 'in_progress' or job.get('id') in skipped:
                continue
            if str(job.get('name', '')) in GUARD_JOBS:
                continue
            total += 1
            macos += int(is_macos_job(job))
    return total, macos


def superseded(run: dict[str, Any], sibling_runs: list[dict[str, Any]]) -> bool:
    """Whether a push `run` has been superseded by a newer push on the same workflow and branch."""
    if run.get('event') != 'push':
        return False
    run_id = run.get('id')
    own = (int(run.get('run_number', 0)), str(run.get('created_at', '')))
    for other in sibling_runs:
        if other.get('id') == run_id or other.get('event') != 'push':
            continue
        if other.get('workflow_id') != run.get('workflow_id') or other.get('head_branch') != run.get('head_branch'):
            continue
        if (int(other.get('run_number', 0)), str(other.get('created_at', ''))) > own:
            return True
    return False


def _timestamp_s(stamp: Any) -> float:
    """Parse an ISO-8601 UTC timestamp string into Unix seconds, or 0.0 when absent."""
    text = str(stamp or '').strip()
    if not text:
        return 0.0
    if text.endswith('Z'):
        text = text[:-1] + '+00:00'
    return datetime.datetime.fromisoformat(text).timestamp()


def _queued_age_s(job: dict[str, Any], now_s: float) -> float:
    """How many seconds a queued `job` has been waiting since creation (or start stamp), floored at 0."""
    origin = _timestamp_s(job.get('created_at')) or _timestamp_s(job.get('started_at'))
    return max(0.0, now_s - origin) if origin > 0.0 else 0.0


def _stalled_macos_wait(pending: list[dict[str, Any]], now_s: float) -> tuple[float | None, str]:
    """Return `(waited_s, '')` when every pending job is an unstarted queued macOS job, else `(None, reason)`."""
    if any(job.get('status') == 'in_progress' for job in pending):
        return None, 'peer jobs still running in this run'
    if not all(is_macos_job(job) and not job.get('steps') for job in pending):
        return None, 'non-macOS or started jobs still queued'
    return max(_queued_age_s(job, now_s) for job in pending), ''


def _completed_outcome(peers: list[dict[str, Any]]) -> tuple[str, str] | None:
    """Return `('done' | 'dispatch', reason)` when peer jobs settled, else `None` while jobs remain."""
    bad = [job for job in peers if job.get('status') == 'completed'
           and job.get('conclusion') not in ('success', 'skipped')]
    if any(not is_runner_drop(job) for job in bad):
        return 'done', 'a completed job already failed'
    if any(job.get('status') != 'completed' for job in peers):
        return None
    if bad:
        return 'dispatch', 'pure runner-acquisition drop (%d job(s)); dispatching retry' % len(bad)
    return 'done', 'all peer jobs completed'


def watch_decision(run: dict[str, Any], jobs: list[dict[str, Any]], active_total: int, active_macos: int,
                   now_s: float, self_job: str = 'guard') -> tuple[str, str]:
    """Decide `('done' | 'wait' | 'dispatch' | 'cancel', reason)` for a live run watched by its guard job."""
    if int(run.get('run_attempt', 1)) >= MAX_ATTEMPTS:
        return 'done', 'max attempts (%d) reached' % MAX_ATTEMPTS
    peers = [job for job in jobs if str(job.get('name', '')) != self_job]
    settled = _completed_outcome(peers)
    if settled is not None:
        return settled
    pending = [job for job in peers if job.get('status') != 'completed']
    waited, reason = _stalled_macos_wait(pending, now_s)
    if waited is None:
        return 'wait', reason
    if waited < STALL_S:
        return 'wait', 'macOS queued %.0fs (< %.0fs stall threshold)' % (waited, STALL_S)
    if is_saturated(active_total, active_macos):
        return 'wait', 'free-tier slots saturated (%d/%d total, %d/%d macOS)' % (
            active_total, FREE_TOTAL_SLOTS, active_macos, FREE_MACOS_SLOTS)
    return 'cancel', 'macOS queue stalled %.0fs with free slots (%d/%d total, %d/%d macOS); switching pool' % (
        waited, active_total, FREE_TOTAL_SLOTS, active_macos, FREE_MACOS_SLOTS)


def retry_decision(run: dict[str, Any], jobs: list[dict[str, Any]], sibling_runs: list[dict[str, Any]],
                   active_total: int, active_macos: int) -> tuple[str, str]:
    """Decide `('skip' | 'defer' | 'rerun', reason)` for a completed workflow run."""
    conclusion = str(run.get('conclusion') or '')
    if conclusion not in ('cancelled', 'failure'):
        return 'skip', 'conclusion is %s' % (conclusion or 'unset')
    attempt = int(run.get('run_attempt', 1))
    if attempt >= MAX_ATTEMPTS:
        return 'skip', 'max attempts (%d) reached' % MAX_ATTEMPTS
    if superseded(run, sibling_runs):
        return 'skip', 'superseded by a newer push on %s' % run.get('head_branch')
    checked = [job for job in jobs if str(job.get('name', '')) not in GUARD_JOBS]
    bad = [job for job in checked if job.get('conclusion') not in ('success', 'skipped')]
    if not bad:
        return 'skip', 'no failed or cancelled jobs to retry'
    if not all(is_runner_drop(job) for job in bad):
        return 'skip', 'non-acquisition failure present among %d non-green job(s)' % len(bad)
    if is_saturated(active_total, active_macos):
        return 'defer', 'free-tier slots saturated (%d/%d total, %d/%d macOS)' % (
            active_total, FREE_TOTAL_SLOTS, active_macos, FREE_MACOS_SLOTS)
    return 'rerun', 'retrying %d runner-dropped job(s) (attempt %d -> %d)' % (len(bad), attempt, attempt + 1)


def _api(method: str, path: str, token: str, payload: dict[str, Any] | None = None) -> Any:
    """Issue an authenticated GitHub REST API request with an explicit timeout."""
    headers = {'Accept': 'application/vnd.github+json', 'Authorization': 'Bearer ' + token,
               'User-Agent': 'coaxial-runner-guard'}
    data = None
    if payload is not None:
        headers['Content-Type'] = 'application/json'
        data = json.dumps(payload).encode('utf-8')
    req = urllib.request.Request(API_ROOT + path, data=data, method=method, headers=headers)
    with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as resp:
        if resp.status == HTTP_NO_CONTENT:
            return {}
        body = resp.read().decode('utf-8', 'replace').strip()
        return json.loads(body) if body else {}


def _run_jobs(repo: str, token: str, run_id: int) -> list[dict[str, Any]]:
    """Fetch all jobs for `run_id` across pages."""
    out: list[dict[str, Any]] = []
    page = 1
    while True:
        data = _api('GET', '/repos/%s/actions/runs/%d/jobs?per_page=%d&page=%d' % (repo, run_id, PER_PAGE, page), token)
        batch = list(data.get('jobs', ()))
        out.extend(batch)
        if len(batch) < PER_PAGE:
            return out
        page += 1


def _active_slot_counts(repo: str, token: str) -> tuple[int, int]:
    """Count live `in_progress` `(total, macos)` workload jobs across every active run in `repo`."""
    run_ids: set[int] = set()
    for status in ('in_progress', 'queued'):
        data = _api('GET', '/repos/%s/actions/runs?status=%s&per_page=%d' % (repo, status, PER_PAGE), token)
        for run in data.get('workflow_runs', ()):
            run_ids.add(int(run['id']))
    jobs_lists = [_run_jobs(repo, token, rid) for rid in sorted(run_ids)]
    return active_counts(jobs_lists)


def _sibling_runs(repo: str, token: str, run: dict[str, Any]) -> list[dict[str, Any]]:
    """Fetch recent runs on the same workflow and branch to detect superseded pushes."""
    wf_id, branch = run.get('workflow_id'), run.get('head_branch')
    if not wf_id or not branch:
        return []
    path = '/repos/%s/actions/workflows/%s/runs?branch=%s&event=push&per_page=%d' % (repo, wf_id, branch, PER_PAGE)
    return list(_api('GET', path, token).get('workflow_runs', ()))


def prune_guard_runs(repo: str, token: str, exclude_ids: tuple[int, ...] = ()) -> int:
    """Delete completed `runner-guard` workflow runs except `exclude_ids`, returning how many were removed."""
    skipped = set(exclude_ids)
    try:
        listed = _api('GET', '/repos/%s/actions/workflows/%s/runs?status=completed&per_page=%d'
                      % (repo, GUARD_WORKFLOW, PER_PAGE), token)
    except urllib.error.HTTPError as exc:
        if exc.code in (HTTP_NOT_FOUND, HTTP_UNPROCESSABLE):
            return 0
        raise
    deleted = 0
    for run in listed.get('workflow_runs', ()):
        rid = int(run.get('id', 0))
        if not rid or rid in skipped:
            continue
        try:
            _api('DELETE', '/repos/%s/actions/runs/%d' % (repo, rid), token)
            deleted += 1
        except urllib.error.HTTPError as exc:
            if exc.code not in (HTTP_NOT_FOUND, HTTP_UNPROCESSABLE):
                raise
    return deleted


def _dispatch_retry(repo: str, token: str, run_id: int) -> bool:
    """Dispatch `GUARD_WORKFLOW` on the repository's default branch to recover `run_id`."""
    ref = str(_api('GET', '/repos/%s' % repo, token).get('default_branch') or '')
    if not ref:
        print('runner_guard dispatch: repository default_branch missing', flush=True)
        return False
    try:
        _api('POST', '/repos/%s/actions/workflows/%s/dispatches' % (repo, GUARD_WORKFLOW),
             token, {'ref': ref, 'inputs': {'run_id': str(run_id)}})
        return True
    except urllib.error.HTTPError as exc:
        if exc.code in (HTTP_NOT_FOUND, HTTP_UNPROCESSABLE):
            print('runner_guard dispatch: %s not ready on %s (%s)' % (GUARD_WORKFLOW, ref, exc.code), flush=True)
            return False
        raise


def _wait_completed(repo: str, token: str, run_id: int) -> dict[str, Any]:
    """Wait briefly for a cancelled target `run_id` to reach `completed` status before calling rerun."""
    deadline = time.monotonic() + COMPLETE_WAIT_S
    run = _api('GET', '/repos/%s/actions/runs/%d' % (repo, run_id), token)
    while run.get('status') != 'completed' and time.monotonic() < deadline:
        time.sleep(min(WAIT_POLL_S, max(0.0, deadline - time.monotonic())))
        run = _api('GET', '/repos/%s/actions/runs/%d' % (repo, run_id), token)
    return run


def _run_watch(repo: str, token: str, run_id: int, self_job: str) -> int:
    """Prune old guard runs, watch `run_id`, and dispatch retry only on a macOS stall or runner drop."""
    removed = prune_guard_runs(repo, token)
    if removed:
        print('runner_guard watch: pruned %d completed guard run(s)' % removed, flush=True)
    deadline = time.monotonic() + WATCH_S
    while time.monotonic() < deadline:
        run = _api('GET', '/repos/%s/actions/runs/%d' % (repo, run_id), token)
        jobs = _run_jobs(repo, token, run_id)
        now_s = time.time()
        action, reason = watch_decision(run, jobs, 0, 0, now_s, self_job)
        if action == 'cancel':
            total, macos = _active_slot_counts(repo, token)
            action, reason = watch_decision(run, jobs, total, macos, now_s, self_job)
        print('runner_guard watch: %s - %s' % (action, reason), flush=True)
        if action == 'done':
            return 0
        if action == 'dispatch':
            _dispatch_retry(repo, token, run_id)
            return 0
        if action == 'cancel':
            _dispatch_retry(repo, token, run_id)
            _api('POST', '/repos/%s/actions/runs/%d/cancel' % (repo, run_id), token)
            return 0
        time.sleep(min(POLL_S, max(0.0, deadline - time.monotonic())))
    print('runner_guard watch: horizon reached; leaving queue untouched', flush=True)
    return 0


def _run_retry(repo: str, token: str, run_id: int, self_run_id: int = 0) -> int:
    """Retry `run_id`'s failed/cancelled jobs when every failure was a runner drop and free slots are open."""
    removed = prune_guard_runs(repo, token, (self_run_id,) if self_run_id else ())
    if removed:
        print('runner_guard retry: pruned %d completed guard run(s)' % removed, flush=True)
    deadline = time.monotonic() + DEFER_S
    run = _wait_completed(repo, token, run_id)
    while time.monotonic() < deadline:
        jobs = _run_jobs(repo, token, run_id)
        siblings = _sibling_runs(repo, token, run)
        total, macos = _active_slot_counts(repo, token)
        action, reason = retry_decision(run, jobs, siblings, total, macos)
        print('runner_guard retry: %s - %s' % (action, reason), flush=True)
        if action == 'skip':
            return 0
        if action == 'rerun':
            _api('POST', '/repos/%s/actions/runs/%d/rerun-failed-jobs' % (repo, run_id), token)
            return 0
        time.sleep(min(POLL_S, max(0.0, deadline - time.monotonic())))
        run = _api('GET', '/repos/%s/actions/runs/%d' % (repo, run_id), token)
    print('runner_guard retry: free-tier slots stayed saturated; skipped rerun', flush=True)
    return 0


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for `watch`, `retry`, and `prune` subcommands."""
    parser = argparse.ArgumentParser(description='Quota-aware GitHub Actions macOS runner guard')
    parser.add_argument('mode', choices=('watch', 'retry', 'prune'))
    parser.add_argument('--run', dest='run_id', type=int, default=0)
    parser.add_argument('--self-job', default='guard')
    parser.add_argument('--self-run', dest='self_run_id', type=int, default=0)
    args = parser.parse_args(argv)
    if args.mode in ('watch', 'retry') and not args.run_id:
        print('runner_guard: --run is required for %s' % args.mode, file=sys.stderr)
        return EXIT_USAGE
    repo, token = os.environ.get('GITHUB_REPOSITORY', ''), os.environ.get('GITHUB_TOKEN', '')
    if not repo or not token:
        print('runner_guard: GITHUB_REPOSITORY and GITHUB_TOKEN are required', file=sys.stderr)
        return EXIT_USAGE
    try:
        if args.mode == 'prune':
            print('runner_guard prune: deleted %d completed guard run(s)' % prune_guard_runs(repo, token), flush=True)
            return 0
        if args.mode == 'watch':
            return _run_watch(repo, token, args.run_id, args.self_job)
        return _run_retry(repo, token, args.run_id, args.self_run_id)
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        print('runner_guard: GitHub API unavailable (%s); leaving run untouched' % exc, flush=True)
        return 0


if __name__ == '__main__':
    sys.exit(main())
