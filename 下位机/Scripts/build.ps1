[CmdletBinding()]
param(
    [string]$Uv4Path = '',
    [int]$TimeoutSeconds = 240
)
$ErrorActionPreference = 'Stop'
$templateRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$mdkDirectory = Join-Path $templateRoot 'MDK-ARM'
$projectPath = Join-Path $mdkDirectory 'RM_Ground_Template.uvprojx'
$logPath = Join-Path $mdkDirectory 'Build\build.log'
if (!$Uv4Path) {
    $candidates = @()
    if ($env:KEIL_UV4_PATH) { $candidates += $env:KEIL_UV4_PATH }
    $uv4Command = Get-Command UV4.exe -ErrorAction SilentlyContinue
    if ($uv4Command) { $candidates += $uv4Command.Source }
    $candidates += @('C:\Keil_v5\UV4\UV4.exe', 'D:\k5\UV4\UV4.exe', 'D:\Keil_v5\UV4\UV4.exe')
    $Uv4Path = $candidates | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
}
if (!$Uv4Path -or !(Test-Path -LiteralPath $Uv4Path -PathType Leaf)) {
    throw 'uVision not found. Pass -Uv4Path or set KEIL_UV4_PATH.'
}
$Uv4Path = (Resolve-Path -LiteralPath $Uv4Path).Path
Write-Output "uVision: $Uv4Path"
if (!(Test-Path -LiteralPath $projectPath)) { throw "Project not found: $projectPath" }
[xml]$projectXml = Get-Content -LiteralPath $projectPath -Raw
$target = $projectXml.Project.Targets.Target | Where-Object { $_.TargetName -eq 'RM_Ground_Template' }
$buildDefines = @($target.TargetOption.TargetArmAds.Cads.VariousControls.Define -split '[,;\s]+' | Where-Object { $_ })
$modeDefines = @($buildDefines | Where-Object { $_ -like 'MC02_COMM_TEST_ONLY*' })
if ($modeDefines.Count -ne 1 -or $modeDefines[0] -notin @('MC02_COMM_TEST_ONLY=0','MC02_COMM_TEST_ONLY=1')) {
    throw 'Select exactly one MC02_COMM_TEST_ONLY=0 (ground) or =1 (communication) in the Keil target.'
}
[IO.Directory]::CreateDirectory((Split-Path $logPath -Parent)) | Out-Null
if (Test-Path -LiteralPath $logPath) { Remove-Item -LiteralPath $logPath }
$buildStartedUtc = [DateTime]::UtcNow
$arguments = @('-r', ('"' + $projectPath + '"'), '-t', 'RM_Ground_Template', '-o', ('"' + $logPath + '"'))
$process = Start-Process -FilePath $Uv4Path -ArgumentList $arguments -WorkingDirectory $mdkDirectory -WindowStyle Hidden -PassThru
if (!$process.WaitForExit($TimeoutSeconds * 1000)) {
    Stop-Process -Id $process.Id
    throw "Build timed out. See $logPath"
}
$process.Refresh()
$log = if (Test-Path -LiteralPath $logPath) { Get-Content -LiteralPath $logPath -Raw } else { '' }
$summary = [regex]::Matches($log, '(\d+) Error\(s\), (\d+) Warning\(s\)')
if (!$summary.Count -or [int]$summary[$summary.Count - 1].Groups[1].Value -ne 0 -or [int]$summary[$summary.Count - 1].Groups[2].Value -ne 0 -or $process.ExitCode -ne 0) {
    throw "Build failed. See $logPath"
}
Write-Output $summary[$summary.Count - 1].Value
[regex]::Matches($log, 'Program Size:[^\r\n]+') | ForEach-Object { Write-Output $_.Value }
Write-Output "Output: $mdkDirectory\Build\default"
if ($modeDefines[0] -eq 'MC02_COMM_TEST_ONLY=0') {
    $outputDirectory = Join-Path $mdkDirectory $target.TargetOption.TargetCommonOption.OutputDirectory
    $compiledHex = Join-Path $outputDirectory ($target.TargetOption.TargetCommonOption.OutputName + '.hex')
    if (!(Test-Path -LiteralPath $compiledHex -PathType Leaf) -or
        (Get-Item -LiteralPath $compiledHex).LastWriteTimeUtc -lt $buildStartedUtc.AddSeconds(-2)) {
        throw 'This rebuild did not produce a fresh HEX. Do not flash an older output.'
    }
    $groundHex = Join-Path $outputDirectory 'RM_Ground_Template_profile9_ground.hex'
    Copy-Item -LiteralPath $compiledHex -Destination $groundHex -Force
    $compiledHash = (Get-FileHash -LiteralPath $compiledHex -Algorithm SHA256).Hash
    $groundHash = (Get-FileHash -LiteralPath $groundHex -Algorithm SHA256).Hash
    if ($groundHash -ne $compiledHash) { throw 'Ground firmware copy hash mismatch.' }
    Write-Output "Ground firmware: $groundHex"
    Write-Output "SHA256: $groundHash"
}
