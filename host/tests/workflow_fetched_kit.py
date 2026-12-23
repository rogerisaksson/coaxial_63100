"""test_workflow's downloads: nothing fetched run or unpacked before its bytes are checked."""
import pathlib
import re


#: A download run, or unpacked, as it comes: piped into a shell or into tar, or into PowerShell's iex.
UNCHECKED = re.compile(r'(curl|wget)\b[^\n|]*\|\s*(sh|bash|tar)\b|\b(sh|bash)\s+-c\s+["\']?\$\(curl\b'
                       r'|(irm|iwr|Invoke-RestMethod|Invoke-WebRequest|DownloadString)\b[^\n|]*\|\s*(iex|Invoke-Expression)\b')
#: Those standing, by their file and the words of their line, each waiting on its owner's fix: none is added.
STANDING = (('.github/runner.Dockerfile', 'curl -fsSL --retry 5 "${url}" | tar'),
            ('.github/workflows/setup.yml', "s/^Darwin arm64 .* //p' setup/python.txt)\" | tar"),
            ('.github/workflows/setup.yml', "s/^Linux x86_64 .* //p' setup/python.txt)\" | tar"),
            ('host/tools/setup/system.py', '/bin/bash -c "$(curl -fsSL %s)"'),
            ('host/tools/setup/unix.py', "'curl -fsSL %s | sh'"))


def test_no_download_runs_unchecked(report):
    """Nothing fetched is run or unpacked before its bytes are held to their sha256: a script piped into a
    shell (curl | sh, irm | iex) or an archive into tar ran whatever its server, or one between, sent. Those
    standing are named (STANDING), none added; and the desk's linters come at exact versions, npm held to its
    sha512 (`tools.dev.lint`)."""
    from tools.dev import lint
    root = pathlib.Path(__file__).resolve().parents[2]
    files = [p for pattern in ('setup.ps1', 'setup.sh', 'env.ps1', 'env.sh', 'setup/*.ps1', 'setup/*.sh',
                               '.github/*.sh', '.github/*.Dockerfile', '.github/workflows/*.yml',
                               '.github/actions/*/*.yml', 'host/tools/setup/*.py', 'host/tools/dev/*.py')
             for p in sorted(root.glob(pattern))]
    found = [(p.relative_to(root).as_posix(), line.strip()) for p in files
             for line in p.read_text(encoding='utf-8', errors='replace').splitlines() if UNCHECKED.search(line)]
    new = [hit for hit in found if not any(f == hit[0] and words in hit[1] for f, words in STANDING)]
    report.check('no download is run or unpacked unchecked but those standing, each named', not new, new)
    report.check("the desk's linters at exact versions, npm's tarball held to its sha512",
                 len(lint.NPM_SHA512) == 88 and re.fullmatch(r'[\w@./-]+@\d+\.\d+\.\d+', lint.MDLINT_AT)
                 and all(re.fullmatch(r'[\w.-]+==[\d.]+', p) for p in lint.PYRIGHT_AT),
                 (lint.MDLINT_AT, lint.PYRIGHT_AT))
