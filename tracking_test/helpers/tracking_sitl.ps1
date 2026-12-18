[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('start','stop')][string]$Action,
    [Parameter(Mandatory)][string]$RunDirectory,
    [string]$Distro = 'Ubuntu-24.04'
)
$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
. (Join-Path $project 'scripts\sitl\lib\common.ps1')
$RunDirectory = (Resolve-Path -LiteralPath $RunDirectory).Path
$run = ConvertTo-ProjectWslPath -WindowsPath $RunDirectory -Distro $Distro
$script = ConvertTo-ProjectWslPath -WindowsPath (Join-Path $PSScriptRoot 'tracking_sitl.py') -Distro $Distro
$python = '"$HOME/venv-ardupilot/bin/python"'
$invocation = "exec $python $(Quote-ProjectBash $script) $(Quote-ProjectBash $Action) $(Quote-ProjectBash $run)"
if ($Action -eq 'stop') {
    Invoke-ProjectWslBash -Distro $Distro -Script $invocation
    return
}
$launchFile = Join-Path $RunDirectory 'tracking_link.json'
if (Test-Path -LiteralPath $launchFile) { throw 'Run directory already used.' }
$encoded = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($invocation))
$transport = "printf %s $encoded | base64 --decode | bash -s"
$process = Start-Process -FilePath wsl.exe -ArgumentList @('-d',$Distro,'--','bash','-lc',('"'+$transport+'"')) `
    -WindowStyle Hidden -RedirectStandardOutput (Join-Path $RunDirectory 'tracking_wsl_stdout.log') `
    -RedirectStandardError (Join-Path $RunDirectory 'tracking_wsl_stderr.log') -PassThru
for ($attempt=0; $attempt -lt 160; $attempt++) {
    if ($process.HasExited) {
        $detail = Get-Content -Raw -LiteralPath (Join-Path $RunDirectory 'tracking_wsl_stderr.log')
        throw "Tracking SITL exited during launch. $detail"
    }
    if (Test-Path -LiteralPath $launchFile) { return }
    Start-Sleep -Milliseconds 100
}
throw 'Timed out waiting for the owned SITL and its UDP link. See tracking WSL logs in the run directory.'
