[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$templateRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$projectPath = Join-Path $templateRoot 'MDK-ARM\RM_Ground_Template.uvprojx'
[xml]$project = Get-Content -LiteralPath $projectPath -Raw
$target = $project.Project.Targets.Target
$sourceGroups = [ordered]@{
    'Application/User/Core' = 'Core/Src'
    'Task' = 'Task'
    'App' = 'App'
    'Device' = 'Device'
    'ModuleDrivers' = 'ModuleDrivers'
    'Protocol' = 'Protocol'
    'Algorithm' = 'Algorithm'
    'UI' = 'UI/Src'
}
# Target and debugger settings are independent of source groups.
$includePaths = @($target.TargetOption.TargetArmAds.Cads.VariousControls.IncludePath -split ';' | Where-Object { $_ -and $_ -notmatch '(^|[\\/])pack$' })
$includePaths += @('../Task/Inc','../App/Inc','../Device/Inc','../ModuleDrivers/Inc','../Algorithm/Inc','../Protocol/Inc','../UI/Inc')
$target.TargetOption.TargetArmAds.Cads.VariousControls.IncludePath = ($includePaths | Select-Object -Unique) -join ';'
$excludedNames = @(
    'system_stm32h7xx.c',
    'algorithm_Kalman_IMUCalc.cpp',
    'algorithm_SolveTrajectory.cpp',
    'app_ICM42688_drv.cpp',
    'app_oled.cpp',
    'MWMotor.cpp',
    'ins_task.cpp'
)
foreach ($groupName in $sourceGroups.Keys) {
    $group = @($target.Groups.Group | Where-Object { $_.GroupName -eq $groupName })[0]
    if (!$group) {
        $group = $project.CreateElement('Group')
        $name = $project.CreateElement('GroupName'); $name.InnerText = $groupName
        [void]$group.AppendChild($name); [void]$target.Groups.AppendChild($group)
    }
    $files = $group.SelectSingleNode('Files')
    if (!$files) { $files = $project.CreateElement('Files'); [void]$group.AppendChild($files) }
    $files.RemoveAll()
    $directory = Join-Path $templateRoot $sourceGroups[$groupName]
    if (!(Test-Path -LiteralPath $directory)) { throw "Missing source directory: $directory" }
    foreach ($source in @(Get-ChildItem -LiteralPath $directory -File | Where-Object { $_.Extension -in '.c','.cpp' -and $_.Name -notin $excludedNames } | Sort-Object Name)) {
        $file = $project.CreateElement('File')
        $values = [ordered]@{
            FileName = $source.Name
            FileType = $(if ($source.Extension -eq '.cpp') { '8' } else { '1' })
            FilePath = '..\' + $sourceGroups[$groupName].Replace('/', '\') + '\' + $source.Name
        }
        foreach ($key in $values.Keys) { $node = $project.CreateElement($key); $node.InnerText = $values[$key]; [void]$file.AppendChild($node) }
        [void]$files.AppendChild($file)
    }
}
$groupOrder = @('Task','App','Device','ModuleDrivers','Protocol','Algorithm','UI','Application/User/Core',
    'Drivers/STM32H7xx_HAL_Driver','Drivers/CMSIS','Middlewares/FreeRTOS','Middlewares/DSP','Application/MDK-ARM','::CMSIS')
$groups = @($target.Groups.Group)
foreach ($name in $groupOrder) {
    foreach ($group in @($groups | Where-Object { $_.GroupName -eq $name })) { [void]$target.Groups.AppendChild($group) }
}
foreach ($group in @($groups | Where-Object { $_.GroupName -notin $groupOrder })) { [void]$target.Groups.AppendChild($group) }
$settings = [Xml.XmlWriterSettings]::new()
$settings.Indent = $true
$settings.Encoding = [Text.UTF8Encoding]::new($false)
$writer = [Xml.XmlWriter]::Create($projectPath,$settings)
$project.Save($writer)
$writer.Close()
Write-Output 'Project source groups updated.'
