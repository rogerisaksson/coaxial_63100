@rem The terminal where PowerShell lets no script run yet, as on a new Windows: system_terminal.ps1, its words passed on.
@powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0system_terminal.ps1" %*
