[CmdletBinding()]
param(
    [switch]$Clean,
    [ValidateSet('vehicle','lx01','m7_uart','m7_can2')]
    [string]$Project = 'lx01'
)
$ErrorActionPreference = 'Stop'
& (Join-Path $PSScriptRoot 'build-vehicle.ps1') -Clean:$Clean -Project $Project
