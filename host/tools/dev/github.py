"""GitHub's REST API asked by a job with its own token: one request, its answer as JSON or as text.

Standard library alone: the gate's jobs ask before anything is installed.
"""
import json
import urllib.error
import urllib.request
from typing import Any

#: The API's root; how long an answer is waited for, s; the most rows a page of a list holds.
API_ROOT, HTTP_TIMEOUT_S, PER_PAGE = 'https://api.github.com', 20.0, 100
#: The API's version asked for: from it on a workflow asked to run answers with the run it made (`workflow_run_id`);
#: the one before answered nothing.
VERSION = '2026-03-10'
#: What `asked` and the reading of its answer raise where GitHub does not answer, or not as its API says.
UNANSWERED = (urllib.error.URLError, TimeoutError, OSError, KeyError, TypeError, ValueError)
#: The answers that send a reader elsewhere, and the one scheme it is followed to.
ELSEWHERE, SECURE = (301, 302, 303, 307, 308), 'https://'


class _Stay(urllib.request.HTTPRedirectHandler):
    """A redirect not followed: where it leads is read off the answer (`text`)."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def _request(method: str, path: str, token: str, body: Any = None) -> urllib.request.Request:
    """The request `method` `path` of the API by `token`, `body` sent as JSON where given."""
    return urllib.request.Request(API_ROOT + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                  headers={'Accept': 'application/vnd.github+json', 'Authorization': 'Bearer ' + token,
                                           'X-GitHub-Api-Version': VERSION})


def asked(method: str, path: str, token: str, body: Any = None) -> Any:
    """GitHub's answer to `method` `path` as JSON, `body` sent as JSON where given; {} where it has no body."""
    with urllib.request.urlopen(_request(method, path, token, body), timeout=HTTP_TIMEOUT_S) as answer:
        said = answer.read()
    return json.loads(said) if said else {}


def text(path: str, token: str) -> str:
    """The text GitHub keeps at `path`, a job's log: its answer sends the reader to a store that takes no token, so
    the place is read off that answer and fetched without one."""
    try:
        with urllib.request.build_opener(_Stay).open(_request('GET', path, token), timeout=HTTP_TIMEOUT_S) as answer:
            return answer.read().decode('utf-8-sig', 'replace')
    except urllib.error.HTTPError as fault:
        place = fault.headers.get('Location', '') if fault.code in ELSEWHERE else ''
        if not place.startswith(SECURE):
            raise
    with urllib.request.urlopen(place, timeout=HTTP_TIMEOUT_S) as answer:
        return answer.read().decode('utf-8-sig', 'replace')         # the store's text opens on a byte-order mark
