# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Runs the routing jobs of tools/remote.sh on the remote machine (from rbr\, with the boards in boards\ and the
# router built in target\release): jobs.txt holds one job a line, "<variant>`t<board.json>`t<router args>".
# At most $Jobs routers run at once, each at priority $Prio, the largest boards first: the machine is shared,
# and all of them at once (hundreds with variants) leave it no memory or time for anything else.
param([int]$Jobs = 0, [string]$Prio = 'BelowNormal')
if ($Jobs -le 0) { $Jobs = [Math]::Max(1, [int]((Get-CimInstance Win32_Processor | Measure-Object -Property NumberOfLogicalProcessors -Sum).Sum / 2)) }
$queue = Get-Content jobs.txt | Where-Object { $_ } | ForEach-Object {
    $f = $_ -split "`t"
    [pscustomobject]@{ V = $f[0]; Board = $f[1]; Args = if ($f.Count -gt 2 -and $f[2]) { @($f[2] -split ' ' | Where-Object { $_ }) } else { @() }; Size = (Get-Item ("boards\" + $f[1])).Length }
} | Sort-Object -Property Size -Descending
$running = New-Object System.Collections.ArrayList
foreach ($j in $queue) {
    while (@($running | Where-Object { -not $_.HasExited }).Count -ge $Jobs) { Start-Sleep -Milliseconds 500 }
    New-Item -ItemType Directory -Force ("out\v" + $j.V) | Out-Null
    $name = [IO.Path]::GetFileNameWithoutExtension($j.Board)
    $dir = "out\v" + $j.V
    $p = Start-Process -FilePath target\release\rb.exe -ArgumentList (@('route', (Resolve-Path ("boards\" + $j.Board)).Path, "$dir\$($j.Board)") + $j.Args) -RedirectStandardError "$dir\$name.log" -RedirectStandardOutput "$dir\$name.out" -NoNewWindow -PassThru
    # the handle keeps the exit status readable after the process ends
    $null = $p.Handle
    try { $p.PriorityClass = $Prio } catch {}
    [void]$running.Add($p)
}
$running | Wait-Process
