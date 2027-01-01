# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
<#
.SYNOPSIS
  Loads, checks and runs generated RAPID modules on an ABB virtual controller.
.DESCRIPTION
  Needs RobotStudio (PC SDK) and a RobotWare 7 virtual controller; paths are in
  config/virtual_controller.json. Run it with Windows PowerShell 5.1.
  Exit code 0 only when every module passes. It refuses to use a real controller.
.EXAMPLE
  powershell -ExecutionPolicy Bypass -File check_on_virtual_controller.ps1 -Start
.EXAMPLE
  powershell -ExecutionPolicy Bypass -File check_on_virtual_controller.ps1 -CheckOnly -Filter T001*
#>
param(
  [string]$Modules = (Join-Path $PSScriptRoot '..\..\enfield_translators\generated\rapid'),
  [string]$Filter = 'T*.mod',
  [string]$Config = (Join-Path $PSScriptRoot '..\config\virtual_controller.json'),
  [switch]$Start,
  [switch]$CheckOnly,
  [switch]$EStop
)
$ErrorActionPreference = 'Stop'
$cfg = Get-Content $Config -Raw | ConvertFrom-Json
Add-Type -Path $cfg.pc_sdk
$abb = 'ABB.Robotics.Controllers'
$add = [ABB.Robotics.Controllers.RapidDomain.RapidLoadMode]::Add
$done = 10122  # event 10122: program stopped because the task is ready
$atStop = 10136  # event 10136: program stopped at a Stop instruction

function Find-Controller {
  $scanner = New-Object "$abb.Discovery.NetworkScanner"
  $scanner.Scan(); Start-Sleep $cfg.scan_wait_s; $scanner.Scan()
  $scanner.Controllers | Where-Object { $_.IsVirtual -and $_.SystemName -eq $cfg.system_name } | Select-Object -First 1
}

function Connect-Controller {
  $info = Find-Controller
  if (-not $info) { throw "Virtual controller '$($cfg.system_name)' is not running. Start it in RobotStudio or use -Start." }
  $c = [ABB.Robotics.Controllers.Controller]::Connect($info, [ABB.Robotics.Controllers.ConnectionType]::Standalone)
  $c.Logon([ABB.Robotics.Controllers.UserInfo]::DefaultUser)
  if ("$($c.OperatingMode)" -ne 'Auto') {
    $panel = [ABB.Robotics.Controllers.VirtualPanel]::Attach($c)
    try { $panel.ChangeMode([ABB.Robotics.Controllers.ControllerOperatingMode]::Auto, $cfg.mode_timeout_ms) } finally { $panel.Dispose() }
  }
  if ("$($c.State)" -ne 'MotorsOn') { $c.State = [ABB.Robotics.Controllers.ControllerState]::MotorsOn }
  $c
}

function Use-Mastership($c, [scriptblock]$action) {
  $m = [ABB.Robotics.Controllers.Mastership]::Request($c)
  try { & $action } finally { try { $m.Dispose() } catch { } }
}

function Get-Events($c, [int]$after) {
  @($c.EventLog.GetCategory(0).Messages | Where-Object { $_.SequenceNumber -gt $after } | Sort-Object SequenceNumber)
}

function Get-LastEvent($c) {
  [int](Get-Events $c 0 | Select-Object -Last 1 -ExpandProperty SequenceNumber)
}

function Install-Signals($c) {
  if ($c.IOSystem.GetSignal($cfg.estop_signal)) { return $c }
  Write-Output "defining the I/O signals of $($cfg.io_signals) and restarting the controller" | Out-Host
  $source = Join-Path (Split-Path (Resolve-Path $Config)) $cfg.io_signals
  $c.FileSystem.PutFile($source, $cfg.io_signals, $true)
  Use-Mastership $c {
    $c.Configuration.Load("$($c.FileSystem.RemoteDirectory)/$($cfg.io_signals)", [ABB.Robotics.Controllers.ConfigurationDomain.LoadMode]::Add)
    $c.Restart([ABB.Robotics.Controllers.ControllerStartMode]::Warm)
  }
  try { $c.Dispose() } catch { }
  Start-Sleep $cfg.restart_wait_s
  $c = Connect-Controller
  if (-not $c.IOSystem.GetSignal($cfg.estop_signal)) { throw "Signal $($cfg.estop_signal) is still missing after the restart." }
  $c
}

function Set-EStop($c, [int]$value) {
  $signal = $c.IOSystem.GetSignal($cfg.estop_signal)
  $signal.InputAsPhysical = $true
  $signal.Value = $value
}

function Test-Module($c, $task, $file) {
  $id = $file.BaseName.Split('_')[0]
  $module = $cfg.module_prefix + $id
  $first = Get-LastEvent $c
  $before = @($task.GetModules() | ForEach-Object Name)
  $c.FileSystem.PutFile($file.FullName, $file.Name, $true)
  try {
    $loaded = $task.LoadModuleFromFile($file.Name, $add)
    $errors = @($task.CheckProgram().Errors)
    if (-not $loaded -or $errors) {
      return "FAIL  $($file.Name)  program check: " + (($errors | ForEach-Object { "line $($_.Line) column $($_.Column)" }) -join ', ')
    }
    if ($CheckOnly) { return "PASS  $($file.Name)  loaded and checked, not run" }
    $task.SetProgramPointer($module, $cfg.routine_prefix + $id)
    $clock = [Diagnostics.Stopwatch]::StartNew()
    [void]$c.Rapid.Start([ABB.Robotics.Controllers.RapidDomain.RegainMode]::Continue,
      [ABB.Robotics.Controllers.RapidDomain.ExecutionMode]::Continuous,
      [ABB.Robotics.Controllers.RapidDomain.ExecutionCycle]::Once)
    do { Start-Sleep -Milliseconds $cfg.poll_ms } while ("$($c.Rapid.ExecutionStatus)" -eq 'Running' -and $clock.Elapsed.TotalSeconds -lt $cfg.run_timeout_s)
    if ("$($c.Rapid.ExecutionStatus)" -eq 'Running') {
      $c.Rapid.Stop([ABB.Robotics.Controllers.RapidDomain.StopMode]::Immediate)
      return "FAIL  $($file.Name)  still running after $($cfg.run_timeout_s) s"
    }
    Start-Sleep -Milliseconds 500
    $events = Get-Events $c $first | ForEach-Object { [pscustomobject]@{ Id = $_.CategoryId * 10000 + $_.Number; Title = $_.Title } }
    $wanted = if ($EStop) { $atStop } else { $done }
    $seconds = [math]::Round($clock.Elapsed.TotalSeconds)
    if ($events.Id -contains $wanted) { return "PASS  $($file.Name)  $(if ($EStop) { 'stopped by the E-stop check' } else { "ran to the end in $seconds s" })" }
    $line = $task.ProgramPointer.Range.Begin.Row
    return "FAIL  $($file.Name)  stopped at line $line" + ": " + (($events | Where-Object { $_.Id -ge 20000 } | ForEach-Object { "$($_.Id) $($_.Title)" }) -join '; ')
  } finally {
    # A module the program pointer is in cannot be deleted; with syntax errors the pointer cannot be set.
    try { $task.SetProgramPointer($cfg.idle_module, 'idle') } catch { }
    foreach ($added in @($task.GetModules() | ForEach-Object Name | Where-Object { $before -notcontains $_ })) { $task.DeleteModule($added) }
    $c.FileSystem.RemoveFile($file.Name)
  }
}

$files = @(Get-ChildItem $Modules -Filter $Filter | Sort-Object Name)
if (-not $files) { throw "No module matches $Filter in $Modules" }
$started = $null
if ($Start -and -not (Find-Controller)) {
  [ABB.Robotics.Controllers.VirtualController]::StartTimeout = $cfg.start_timeout_s * 1000
  # Without a start mode the SDK does a cold start, which resets the system.
  $started = [ABB.Robotics.Controllers.VirtualController]::Start([IO.DirectoryInfo]$cfg.system_path, [ABB.Robotics.Controllers.ControllerStartMode]::Warm)
}
$failed = 0
try {
  $c = Install-Signals (Connect-Controller)
  try {
    "$($c.SystemName): RobotWare $($c.RobotWareVersion), $($c.State), $($c.OperatingMode)"
    Use-Mastership $c {
      $task = $c.Rapid.GetTask($cfg.task)
      $idle = New-TemporaryFile
      Set-Content $idle "MODULE $($cfg.idle_module)`r`nPROC idle()`r`nENDPROC`r`nENDMODULE" -Encoding ASCII
      $c.FileSystem.PutFile($idle.FullName, 'idle.mod', $true)
      Remove-Item $idle
      if (@($task.GetModules() | ForEach-Object Name) -notcontains $cfg.idle_module) { [void]$task.LoadModuleFromFile('idle.mod', $add) }
      $c.FileSystem.RemoveFile('idle.mod')
      Set-EStop $c ([int][bool]$EStop)
      try {
        foreach ($file in $files) {
          try { $result = Test-Module $c $task $file } catch { $result = "FAIL  $($file.Name)  $(($_.Exception.Message -split "`n")[0])" }
          if ($result -like 'FAIL*') { $script:failed++ }
          $result
        }
      } finally { Set-EStop $c 0 }
    }
  } finally { try { $c.Logoff(); $c.Dispose() } catch { } }
} finally {
  if ($started) { try { $started.Stop() } catch { }; $started.Dispose() }
}
"$($files.Count - $failed) of $($files.Count) modules passed"
exit [int]($failed -gt 0)
