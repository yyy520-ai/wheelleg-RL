[CmdletBinding()]
param([string]$OutputPath = '')
$ErrorActionPreference = 'Stop'
$templateRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
if (!$OutputPath) { $OutputPath = Join-Path (Split-Path $templateRoot -Parent) 'artifacts\RM_Ground_Template-source.zip' }
$OutputPath = [IO.Path]::GetFullPath($OutputPath)
if (Test-Path -LiteralPath $OutputPath) { throw "Output exists; choose another name: $OutputPath" }
$folders = @('Task','App','Device','ModuleDrivers','Protocol','Algorithm','Core','Drivers','Middlewares','UI','Scripts','Docs')
$files = @()
foreach ($folder in $folders) {
    $folderPath = Join-Path $templateRoot $folder
    if (!(Test-Path -LiteralPath $folderPath)) { continue }
    $files += @(Get-ChildItem -LiteralPath $folderPath -File -Recurse | Where-Object {
        $_.Extension -notin '.exe','.o','.pyc','.log' -and $_.FullName -notmatch '[\\/]__pycache__[\\/]'
    })
}
$files += @(Get-ChildItem -LiteralPath (Join-Path $templateRoot 'MDK-ARM') -File | Where-Object {
    $_.Name -in 'RM_Ground_Template.uvprojx','RM_Ground_Template.sct','startup_stm32h723xx.s'
})
foreach ($name in @('README.md','LICENSE','.gitattributes','.gitignore','RM_Ground_Template.ioc')) { $files += Get-Item -LiteralPath (Join-Path $templateRoot $name) }
[IO.Directory]::CreateDirectory((Split-Path $OutputPath -Parent)) | Out-Null
Add-Type -AssemblyName System.IO.Compression.FileSystem
$archive = [IO.Compression.ZipFile]::Open($OutputPath, [IO.Compression.ZipArchiveMode]::Create)
try {
    foreach ($file in $files) {
        $relative = $file.FullName.Substring($templateRoot.Length + 1).Replace('\','/')
        [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $file.FullName, ('RM_Ground_Template/' + $relative), [IO.Compression.CompressionLevel]::Optimal) | Out-Null
    }
} finally { $archive.Dispose() }
Write-Output "Source archive: $OutputPath"
