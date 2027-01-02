# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# The installer over a program that still runs (#1124): it has to say so (exit code 3) and change nothing, and to work once the program is closed.
# The package is a stand-in: small system programs under OnAir's names. Only on a build machine, since an installer writes to the registry.
param([string]$Nsi, [string]$Icon, [string]$Work)
$ErrorActionPreference = "Stop"
if (-not $env:CI) { Write-Output "skipped: not a build machine"; exit 77 }
$make = @((Get-Command makensis -ErrorAction SilentlyContinue).Source, "${env:ProgramFiles(x86)}\NSIS\makensis.exe") | Where-Object { $_ -and (Test-Path $_) } | Select-Object -First 1
if (-not $make) { Write-Output "skipped: no makensis"; exit 77 }
$Work = [IO.Path]::GetFullPath($Work)   # CMake writes D:/a/b: an installer takes no such path in /D= and goes to its default folder
if (Test-Path $Work) { Remove-Item -Recurse -Force $Work }
$dir = "$Work\OnAir"
$script:fails = 0
function Check($ok, $what) { if ($ok) { Write-Output "ok   $what" } else { Write-Output "FAIL $what"; $script:fails++ } }
function Package($version, $program, $library) {
    $src = "$Work\src$version"
    New-Item -ItemType Directory -Force $src | Out-Null
    Copy-Item "$env:SystemRoot\System32\$program" "$src\OnAir.exe"
    Set-Content "$src\$library" "library"; Set-Content "$src\LICENSE.txt" "licence"
    & $make "-V2" "-DSEP=\" "-DVERSION=$version" "-DSRC=$src" "-DICON=$Icon" "-DOUTFILE=$Work\setup$version.exe" $Nsi | Out-Host
    if ($LASTEXITCODE -ne 0) { throw "makensis failed" }
}
function Install($version) { (Start-Process -FilePath "$Work\setup$version.exe" -ArgumentList "/S", "/D=$dir" -Wait -PassThru).ExitCode }
Package 1 "PING.EXE" "old.dll"
Package 2 "where.exe" "new.dll"
$new = (Get-FileHash "$Work\src2\OnAir.exe").Hash
Check ((Install 1) -eq 0) "first installation"
if (-not (Test-Path "$dir\OnAir.exe")) { Write-Output "FAIL the first installation is not in $dir"; exit 1 }
$old = (Get-FileHash "$dir\OnAir.exe").Hash
$running = Start-Process -FilePath "$dir\OnAir.exe" -ArgumentList "-n", "300", "127.0.0.1" -WindowStyle Hidden -PassThru
Start-Sleep 2
$code = Install 2
Check ($code -eq 3) "over a running program: exit code $code, wanted 3"
Check ((Get-FileHash "$dir\OnAir.exe").Hash -eq $old -and (Test-Path "$dir\old.dll") -and -not (Test-Path "$dir\new.dll")) "over a running program: nothing changed"
Stop-Process -Id $running.Id -Force
$running.WaitForExit()
$code = Install 2
Check ($code -eq 0) "once it is closed: exit code $code"
Check ((Get-FileHash "$dir\OnAir.exe").Hash -eq $new -and (Test-Path "$dir\new.dll") -and -not (Test-Path "$dir\old.dll")) "once it is closed: replaced"
Start-Process -FilePath "$dir\Uninstall.exe" -ArgumentList "/S", "_?=$dir" -Wait
exit [int]($script:fails -gt 0)
