<#
.SYNOPSIS
Runs one two-batch LX01 fixture with at most six Webots slots per Windows session.
.EXAMPLE
.\run-limited-lx01.ps1 -Repo . -Profile race-delivery -Race 42 -Task 42 -Turntable
.EXAMPLE
.\run-limited-lx01.ps1 -CheckCapacity
.EXAMPLE
.\run-limited-lx01.ps1 -StepFlow -SceneSeed 42
.EXAMPLE
.\run-limited-lx01.ps1 -Repo . -Profile race-delivery -DependencyRepo ..\car -ShowCommand
#>
[CmdletBinding(DefaultParameterSetName='Run')]
param(
    [string]$Repo = (Get-Location).Path,
    [Parameter(Mandatory, ParameterSetName='Run')]
    [ValidatePattern('^[a-zA-Z0-9][a-zA-Z0-9_-]*$')][string]$Profile,
    [Parameter(ParameterSetName='Run')][Parameter(ParameterSetName='Step')][Alias('RaceSeed')][int]$Race = 42,
    [Parameter(ParameterSetName='Step')][ValidateSet('both','slip','uniform-slip','side-bias','lighting')][string]$RaceEffects,
    [Parameter(ParameterSetName='Run')][int]$Task = 42,
    [Parameter(ParameterSetName='Run')][switch]$Turntable,
    [Parameter(Mandatory, ParameterSetName='Step')][switch]$StepFlow,
    [Parameter(Mandatory, ParameterSetName='Park')][switch]$ParkedCheck,
    [Parameter(ParameterSetName='Step')][ValidateSet(1,3)][int]$Items = 1,
    [Parameter(ParameterSetName='Step')][ValidateSet(1,2)][int]$Batches = 1,
    [Parameter(ParameterSetName='Step')][int]$SceneSeed = 42,
    [Parameter(ParameterSetName='Step')][switch]$BenchDestination,
    [Parameter(ParameterSetName='Step')][Parameter(ParameterSetName='Park')][switch]$RevisedStep,
    [Parameter(ParameterSetName='Step')][string]$TaskCode,
    [Parameter(ParameterSetName='Step')][switch]$BlankTaskBoard,
    [Parameter(Mandatory, ParameterSetName='Capacity')][switch]$CheckCapacity,
    [Parameter(ParameterSetName='Run')][Parameter(ParameterSetName='Step')][Parameter(ParameterSetName='Park')][switch]$ShowCommand,
    [string]$DependencyRepo = $env:LX01_DEPENDENCY_REPO,
    [string]$PythonExe = $env:WEBOTS_PYTHON,
    [string]$PythonPath = $env:PYTHONPATH,
    [string]$WebotsHome = $env:WEBOTS_HOME,
    [string]$SandboxLocalAppData = $env:WEBOTS_SANDBOX_LOCALAPPDATA,
    [ValidateRange(1,86400)][int]$TimeoutSeconds = 600
)
$ErrorActionPreference = 'Stop'

function Try-OwnMutex([Threading.Mutex]$Mutex, [int]$WaitMs) {
    try { return $Mutex.WaitOne($WaitMs) }
    catch [Threading.AbandonedMutexException] { return $true }
}

if (!$CheckCapacity) {
    $repoPath = (Resolve-Path -LiteralPath $Repo).ProviderPath
    $runner = Join-Path $repoPath 'simulation/webots/run_mecanum.py'
    if (!(Test-Path -LiteralPath $runner -PathType Leaf)) { throw "Missing runner at $runner" }
    if (!$DependencyRepo) {
        $DependencyRepo = $repoPath
        if (Get-Command git -ErrorAction SilentlyContinue) {
            $common = & git -C $repoPath rev-parse --path-format=absolute --git-common-dir 2>$null
            if ($LASTEXITCODE -eq 0 -and (Split-Path -Leaf $common) -eq '.git') {
                $DependencyRepo = Split-Path -Parent $common
            }
        }
    }
    $dep = (Resolve-Path -LiteralPath $DependencyRepo).ProviderPath
    $venv = Join-Path $dep '.local/webots-python'
    if (!$PythonExe) {
        $PythonExe = Join-Path $venv 'Scripts/python.exe'
        if (!(Test-Path -LiteralPath $PythonExe -PathType Leaf)) {
            $PythonExe = (Get-Command python.exe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
        }
    }
    $PythonExe = (Get-Command $PythonExe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
    $packages = Join-Path $venv 'Lib/site-packages'
    if (!(Test-Path -LiteralPath $packages -PathType Container)) { $packages = $null }
    # Explicit/existing module paths take precedence over the shared default.
    $PythonPath = (@($PythonPath, $packages) | Where-Object { $_ }) -join [IO.Path]::PathSeparator
    if (!$WebotsHome -and (Test-Path -LiteralPath (Join-Path $dep '.local/Webots') -PathType Container)) {
        $WebotsHome = Join-Path $dep '.local/Webots'
    }
    if ($WebotsHome) { $WebotsHome = (Resolve-Path -LiteralPath $WebotsHome).ProviderPath }
    if (!$SandboxLocalAppData) { $SandboxLocalAppData = Join-Path $dep '.local/webots-setup/temp' }
    $SandboxLocalAppData = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($SandboxLocalAppData)
    $arguments = @('-B',$runner,'--handling','--station-lidar','--station-policy','all','--items',3,
                   '--batches',2,'--motion-profile',$Profile,'--race-seed',$Race,'--task-seed',$Task,
                   '--race-effects','full','--timeout',$TimeoutSeconds)
    if ($ParkedCheck) {
        $arguments = @('-B',$runner,'lx01','--parked-check','--timeout',$TimeoutSeconds)
        if ($RevisedStep) { $arguments += '--revised-step' }
        $logLabel = 'step-parked'
    } elseif ($StepFlow) {
        if ($Batches -eq 2 -and !$PSBoundParameters.ContainsKey('TimeoutSeconds')) { $TimeoutSeconds = 3600 }
        $arguments = @('-B',$runner,'lx01','--mobile-cycle','--items',$Items,'--scene-seed',$SceneSeed,'--timeout',$TimeoutSeconds)
        $arguments += @('--batches',$Batches)
        if ($RaceEffects -and !$PSBoundParameters.ContainsKey('Race')) { throw '-RaceEffects requires -RaceSeed' }
        if ($PSBoundParameters.ContainsKey('Race')) { $arguments += @('--race-seed',$Race) }
        if ($RaceEffects) { $arguments += @('--race-effects',$RaceEffects) }
        if ($TaskCode) { $arguments += @('--task-code', $TaskCode) }
        if ($BlankTaskBoard) { $arguments += '--blank-task-board' }
        if ($RevisedStep) { $arguments += '--revised-step' }
        if ($BenchDestination) { $arguments += '--bench-destination' }
        $logLabel = if ($BenchDestination) { "step-bench-$SceneSeed" } else { "step-floor-$SceneSeed" }
    } else {
        if ($Turntable) { $arguments += @('--raw-turntable','--turn-period',8,'--turn-dwell',12) }
        $logLabel = "$Profile-$Race-$Task"
    }
    if ($ShowCommand) {
        [pscustomobject]@{ Repo=$repoPath; DependencyRepo=$dep; PythonExe=$PythonExe; PythonPath=$PythonPath
                           WebotsHome=$WebotsHome; SandboxLocalAppData=$SandboxLocalAppData; Arguments=$arguments }
        return
    }
}

$limit = 6
$portBase = 18730
$entry = [Threading.Mutex]::new($false, 'Local\Codex-LX01-Webots-admission')
$slots = @()
$held = -1
try {
    if (!(Try-OwnMutex $entry 5000)) { throw 'Admission busy. Retry later.' }
    try {
        $activePorts = @()
        for ($i = 0; $i -lt $limit; $i++) {
            $slot = [Threading.Mutex]::new($false, "Local\Codex-LX01-Webots-slot-$i")
            $slots += $slot
            if (Try-OwnMutex $slot 0) { $slot.ReleaseMutex() }
            else { $activePorts += ($portBase + $i) }
        }
        $external = 0
        $usedPorts = @($activePorts)
        $apps = Get-CimInstance Win32_Process -Filter "Name LIKE 'webots%.exe'"
        foreach ($app in $apps) {
            $match = [regex]::Match([string]$app.CommandLine, '(?:^|\s)--port[=\s]+(\d+)')
            if ($match.Success) {
                $port = [int]$match.Groups[1].Value
                if ($port -in $activePorts) { continue }
                $usedPorts += $port
            }
            $external++
        }
        if ($activePorts.Count + $external -ge $limit) { throw 'Six Webots slots are occupied.' }
        for ($i = 0; $i -lt $limit; $i++) {
            if (($portBase + $i) -notin $usedPorts -and (Try-OwnMutex $slots[$i] 0)) { $held = $i; break }
        }
        if ($held -lt 0) { throw 'Six Webots slots are occupied.' }
    } finally { $entry.ReleaseMutex() }
    if ($CheckCapacity) { "available slot $($held + 1)"; return }
    $runtimeEnv = @{WEBOTS_PYTHON=$PythonExe; PYTHONPATH=$PythonPath; WEBOTS_HOME=$WebotsHome; LX01_DEPENDENCY_REPO=$dep
                    WEBOTS_SANDBOX_LOCALAPPDATA=$SandboxLocalAppData; MECANUM_PORT=[string]($portBase+$held)}
    $previousEnv = @{}
    $process = [Diagnostics.Process]::GetCurrentProcess()
    $previousPriority = $process.PriorityClass
    Push-Location -LiteralPath $repoPath
    try {
        $process.PriorityClass = 'BelowNormal'
        foreach ($key in $runtimeEnv.Keys) {
            $previousEnv[$key] = [Environment]::GetEnvironmentVariable($key)
            [Environment]::SetEnvironmentVariable($key,$runtimeEnv[$key])
        }
        $logDir = [IO.Directory]::CreateDirectory((Join-Path $repoPath 'logs')).FullName
        $stamp = Get-Date -Format 'yyyyMMdd-HHmmssfff'
        $log = Join-Path $logDir "run-$logLabel-$stamp-$PID.log"
        Write-Host "Webots log: $log"
        & $PythonExe @arguments > $log
        $rc = $LASTEXITCODE
    } finally {
        foreach ($key in $previousEnv.Keys) {
            if ($null -eq $previousEnv[$key]) { Remove-Item -LiteralPath "Env:$key" -ErrorAction SilentlyContinue }
            else { [Environment]::SetEnvironmentVariable($key,$previousEnv[$key]) }
        }
        $process.PriorityClass = $previousPriority
        Pop-Location
    }
} finally {
    if ($held -ge 0) { $slots[$held].ReleaseMutex() }
    foreach ($slot in $slots) { $slot.Dispose() }
    $entry.Dispose()
}
exit $rc
