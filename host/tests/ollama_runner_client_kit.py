"""Local-only host guard, runner crash retry, OOM recovery and keep-alive checks."""


def test_local_only(report):
    """No prompt leaves the bench PC unless somebody asked for that."""
    from coaxial_ollama.client import Ollama, OllamaError, is_cloud, is_local

    report.check('loopback in its usual spellings is local',
                 all(is_local(url) for url in
                     ('http://localhost:11434', 'http://127.0.0.1:11434',
                      'http://[::1]:11434')))
    report.check('another host is not local',
                 not is_local('http://bench-gpu.lan:11434')
                 and not is_local('https://ollama.com'))
    report.check('a cloud tag is recognised as one',
                 is_cloud('minimax-m3:cloud') and not is_cloud('gemma4:12b'))

    for host in ('http://bench-gpu.lan:11434', 'https://ollama.com'):
        try:
            Ollama('gemma4:12b', host=host)
            report.check('a remote host is refused', False, host)
        except OllamaError as exc:
            report.check('a remote host is refused', 'not this host' in str(exc))

    try:
        Ollama('minimax-m3:cloud')
        report.check('a cloud tag is refused', False)
    except OllamaError as exc:
        report.check('a cloud tag is refused', 'off this host' in str(exc))

    remote = Ollama('minimax-m3:cloud', host='https://ollama.com', remote_ok=True)
    report.check('--allow-remote still means yes', remote.host == 'https://ollama.com')

    # require_model resolves a bare stem against `ollama list`.
    local = Ollama('minimax-m3')
    local.models = lambda: ['gemma4:12b', 'minimax-m3:cloud']
    try:
        local.require_model()
        report.check('stem matching cannot land on a cloud tag', False)
    except OllamaError as exc:
        report.check('stem matching cannot land on a cloud tag',
                     'not pulled' in str(exc))

    picked = Ollama('gemma4')
    picked.models = lambda: ['gemma4:12b', 'minimax-m3:cloud']
    report.check('a local stem still resolves to its tag',
                 picked.require_model() == 'gemma4:12b')

    allowed = Ollama('minimax-m3', remote_ok=True)
    small = Ollama('gemma4:e4b')
    small.models = lambda: ['gemma4:12b']
    try:
        got = small.require_model()
    except OllamaError as exc:
        got = str(exc)
    report.check('a size asked is never answered by another of its family', 'not pulled' in got, got)
    allowed.models = lambda: ['gemma4:12b', 'minimax-m3:cloud']
    report.check('with --allow-remote the cloud tag is a candidate again',
                 allowed.require_model() == 'minimax-m3:cloud')


# ---- a crashed model runner is not the operator's problem ------------------

def test_runner_crash_retry(report):
    """Measured repeatedly on this bench: llama-server dies with
    std::bad_alloc mid-session and ollama answers 500.
    """
    from coaxial_ollama import client as clientmod
    from coaxial_ollama.client import Ollama, OllamaError

    crash = OllamaError('/api/chat 500: {"error":"model runner has '
                        'unexpectedly stopped, this may be due to resource '
                        'limitations or an internal error"}')
    report.check('a crashed runner is told apart from a refused request',
                 clientmod.runner_crashed(crash)
                 and not clientmod.runner_crashed(
                     OllamaError('/api/chat 400: invalid tool schema')))

    # No real sleeping in a test suite that runs on every change.
    slept, real_sleep = [], clientmod.time.sleep
    clientmod.time.sleep = slept.append
    try:
        talker = Ollama('gemma4:12b')
        attempts = []

        def flaky(path, payload):
            attempts.append(path)
            if len(attempts) < 3:
                raise crash
            return {'message': {'role': 'assistant', 'content': 'recovered'},
                    'prompt_eval_count': 5, 'eval_count': 2}
        talker._post = flaky
        message = talker.chat([{'role': 'user', 'content': 'hi'}])
        report.check('a crashed runner is retried until it comes back, in '
                     'silence', message['content'] == 'recovered'
                     and len(attempts) == 3, attempts)
        report.check('and it waits between tries rather than collecting the '
                     'same 500 instantly', len(slept) == 2 and all(slept),
                     slept)
        report.check('the token meter counts the reply that arrived, not the '
                     'attempts', talker.calls == 1 and talker.prompt_tokens == 5)

        # A host genuinely out of memory must still fail, not loop.
        forever = Ollama('gemma4:12b')
        tries = []

        def always_crash(path, payload):
            tries.append(path)
            raise crash
        forever._post = always_crash
        try:
            forever.chat([{'role': 'user', 'content': 'hi'}])
            report.check('a runner that never comes back still raises', False)
        except OllamaError:
            report.check('a runner that never comes back still raises, '
                         'bounded by RUNNER_RETRIES',
                         len(tries) == clientmod.RUNNER_RETRIES + 1, tries)

        # A refused request is a mistake in the request; asking again just
        # makes the same mistake twice.
        picky = Ollama('gemma4:12b')
        refusals = []

        def refuse(path, payload):
            refusals.append(path)
            raise OllamaError('/api/chat 400: invalid tool schema')
        picky._post = refuse
        try:
            picky.chat([{'role': 'user', 'content': 'hi'}])
            report.check('a refused request is not retried', False)
        except OllamaError:
            report.check('a refused request is not retried', len(refusals) == 1)
    finally:
        clientmod.time.sleep = real_sleep


# ---- a full card is not answered by asking again ---------------------------

def test_out_of_memory(report):
    """The other half of the crash above."""
    from coaxial_ollama import client as clientmod
    from coaxial_ollama.client import Ollama, OllamaError

    oom = OllamaError('/api/chat 500: {"error":"cudaMalloc failed: out of '
                      'memory"}')
    crash = OllamaError('/api/chat 500: {"error":"model runner has '
                        'unexpectedly stopped, this may be due to resource '
                        'limitations"}')
    report.check('running out of memory is told apart from a runner crash',
                 clientmod.out_of_memory(oom)
                 and not clientmod.out_of_memory(crash)
                 and not clientmod.out_of_memory(
                     OllamaError('/api/chat 400: invalid tool schema')))
    report.check('llama.cpp\'s own wording counts too',
                 clientmod.out_of_memory(OllamaError('std::bad_alloc'))
                 and clientmod.out_of_memory(
                     OllamaError('failed to allocate buffer')))

    slept, real_sleep = [], clientmod.time.sleep
    clientmod.time.sleep = slept.append
    try:
        # One other model resident, and the card full.
        talker = Ollama('gemma4:12b', num_ctx=8192)
        posts, gets = [], []

        def one_oom(path, payload):
            posts.append((path, dict(payload)))
            if path == '/api/generate':
                return {}
            if len([p for p in posts if p[0] == '/api/chat']) == 1:
                raise oom
            return {'message': {'role': 'assistant', 'content': 'measured'}}

        def resident(path):
            gets.append(path)
            return {'models': [{'name': 'qwen2.5:14b', 'size_vram': 9 << 30},
                               {'name': 'gemma4:12b', 'size_vram': 8 << 30}]}
        talker._post = one_oom
        talker._get = resident
        message = talker.chat([{'role': 'user', 'content': 'read the ntc'}])
        unloaded = [p[1].get('model') for p in posts
                    if p[0] == '/api/generate']
        report.check('an allocation that failed is retried once room is made',
                     message['content'] == 'measured')
        report.check('the model nobody in this process is using is what goes',
                     unloaded == ['qwen2.5:14b'], unloaded)
        report.check('and this model is dropped too, caches and all',
                     any(p[0] == '/api/chat' and p[1].get('keep_alive') == 0
                         and not p[1].get('messages') for p in posts))
        report.check('what it did to the host is recorded, not printed',
                     len(talker.notes) == 1 and 'qwen2.5:14b' in talker.notes[0]
                     and '9.0 GB' in talker.notes[0], talker.notes)
        report.check('the window is not shrunk while there is VRAM to free',
                     talker.options['num_ctx'] == 8192)

        # Nothing else resident and still no room: the second rung halves the
        # window, and every turn after this one is asked at the new size.
        stubborn = Ollama('gemma4:12b', num_ctx=8192)
        tries = []

        def two_ooms(path, payload):
            if path != '/api/chat' or not payload.get('messages'):
                return {}
            tries.append(payload['options'].get('num_ctx'))
            if len(tries) < 3:
                raise oom
            return {'message': {'role': 'assistant', 'content': 'measured'}}
        stubborn._post = two_ooms
        stubborn._get = lambda path: {'models': []}
        message = stubborn.chat([{'role': 'user', 'content': 'read the ntc'}])
        report.check('a second failure cuts the context window in half',
                     tries == [8192, 8192, 4096], tries)
        report.check('and the client keeps asking at the size that worked',
                     stubborn.options['num_ctx'] == 4096
                     and message['content'] == 'measured')
        report.check('the operator is told the window moved',
                     any('4096' in note for note in stubborn.notes),
                     stubborn.notes)

        # A host that cannot hold the model at the floor has a problem no
        # retry solves.
        hopeless = Ollama('gemma4:12b', num_ctx=clientmod.MIN_NUM_CTX)
        attempts = []

        def always_oom(path, payload):
            if path == '/api/chat' and payload.get('messages'):
                attempts.append(payload)
                raise oom
            return {}
        hopeless._post = always_oom
        hopeless._get = lambda path: {'models': []}
        try:
            hopeless.chat([{'role': 'user', 'content': 'read the ntc'}])
            report.check('a host with no room left fails rather than '
                         'looping', False)
        except OllamaError as exc:
            report.check('a host with no room left fails rather than '
                         'looping', len(attempts) == 2, attempts)
            report.check('and says which lever the operator has',
                         '--num-ctx' in str(exc) and '--num-gpu' in str(exc)
                         and 'capability' in str(exc))

        # The probe is for recovering from an error that already happened.
        blind = Ollama('gemma4:12b')
        blind._get = lambda path: (_ for _ in ()).throw(
            OllamaError('cannot reach ollama'))
        report.check('a /api/ps that fails does not become the error read',
                     blind.resident() == [])
    finally:
        clientmod.time.sleep = real_sleep


# ---- the model stays loaded, and so does its prompt cache -----------------

def test_keep_alive(report):
    """A pause between two questions must not cost a reload."""
    from coaxial_ollama.client import Ollama

    sent = []

    def capture(client, reply=None):
        def _post(path, payload):
            sent.append((path, payload))
            return reply or {'message': {'role': 'assistant', 'content': 'ok'}}
        client._post = _post

    client = Ollama('gemma4:12b')
    report.check('keep_alive defaults to something non-zero',
                 client.keep_alive == '30m')

    capture(client)
    client.chat([{'role': 'user', 'content': 'hello'}])
    report.check('every turn re-arms the unload timer',
                 sent[-1][1].get('keep_alive') == '30m')

    # An explicit 0 is how a shared host gives the VRAM straight back, and
    # None is how a caller says 'do not mention it at all' - the daemon then
    # applies its own default.
    zero = Ollama('gemma4:12b', keep_alive=0)
    capture(zero)
    zero.chat([{'role': 'user', 'content': 'hello'}])
    report.check('keep_alive=0 is sent, not dropped as falsy',
                 sent[-1][1].get('keep_alive') == 0)

    absent = Ollama('gemma4:12b', keep_alive=None)
    capture(absent)
    absent.chat([{'role': 'user', 'content': 'hello'}])
    report.check('keep_alive=None leaves the field out',
                 'keep_alive' not in sent[-1][1])

    # The card is not free to sit on.
    from coaxial_ollama import debug as dbgmod
    report.check('a prompt loop keeps the model, a one-shot does not',
                 dbgmod.keep_alive_for(dbgmod.parse(['--repl'])) == dbgmod.KEEP_ALIVE_REPL
                 and dbgmod.keep_alive_for(dbgmod.parse(['q'])) == dbgmod.KEEP_ALIVE_ONCE)
    report.check('the one-shot hold is the shorter of the two',
                 dbgmod.KEEP_ALIVE_ONCE != dbgmod.KEEP_ALIVE_REPL,
                 '%s against %s' % (dbgmod.KEEP_ALIVE_ONCE, dbgmod.KEEP_ALIVE_REPL))
    report.check('an explicit --keep-alive wins in either mode',
                 dbgmod.keep_alive_for(dbgmod.parse(['--keep-alive', '0', 'q'])) == '0'
                 and dbgmod.keep_alive_for(
                     dbgmod.parse(['--keep-alive', '1h', '--repl'])) == '1h')

    shaped = Ollama('gemma4:12b', fmt='json')
    capture(shaped)
    shaped.chat([{'role': 'user', 'content': 'hello'}])
    report.check("format is sent only when a caller asked for it",
                 sent[-1][1].get('format') == 'json')
    plain = Ollama('gemma4:12b')
    capture(plain)
    plain.chat([{'role': 'user', 'content': 'hello'}])
    report.check('the runner does not turn json mode on',
                 'format' not in sent[-1][1])

    report.check('dbg --format reaches the client',
                 dbgmod.parse(['--format', 'json', 'q']).fmt == 'json'
                 and dbgmod.parse(['q']).fmt is None)

    client.preload()
    path, payload = sent[-1]
    report.check('preload loads without generating',
                 path == '/api/chat' and payload['messages'] == []
                 and payload['keep_alive'] == '30m')
    # Measured, not guessed: a preload without num_ctx asks for the model's own
    # default context - 128k on llama3.1 - and the daemon answers 500 trying to
    # allocate 7 GB for the KV cache.
    report.check('preload loads at the size the questions will use',
                 payload.get('options') is client.options)
    report.check('preload is not counted as a turn', client.calls == 1)

    # Both front ends have to offer it, or the flag exists and nobody can reach
    # it from the bench.
    from coaxial_ollama import debug
    import coaxial_ollama.__main__ as runner
    # The parsed value is None and the mode decides, so check what reaches the
    # daemon rather than the flag's default.
    report.check('dbg holds the model for a question, briefly',
                 debug.keep_alive_for(debug.parse(['why?'])) == debug.KEEP_ALIVE_ONCE)
    report.check('dbg --keep-alive is settable',
                 debug.parse(['--keep-alive', '1h', 'why?']).keep_alive == '1h')
    report.check('the runner defaults to holding the model',
                 runner.parse(['--plan', 'p.yaml']).keep_alive == '30m')
    report.check('the runner --keep-alive is settable',
                 runner.parse(['--plan', 'p.yaml',
                               '--keep-alive', '0']).keep_alive == '0')


# ---- the tag follows the host ------------------------------------------

def test_chat_hands_the_card_back(report):
    """Chat.close() unloads - the teardown every page reaches for."""
    from coaxial_ollama.client import Ollama
    from coaxial_ollama.debug import Chat

    unloaded = []
    client = Ollama('gemma4:12b')
    client.unload = lambda: unloaded.append(True)
    chat = Chat.__new__(Chat)
    chat.client = client
    chat.io_log = None
    chat.close()
    report.check('close() unloads the model', unloaded == [True])
    closed = []
    chat.io_log = type('L', (), {'close': lambda self: closed.append(True)})()
    chat.close()
    report.check('and closes the io log when there is one',
                 closed == [True])
