# Rebuilds the printed pendulum in SolidWorks from dimensions.txt:
#   powershell -ExecutionPolicy Bypass -File build.ps1
# or rewrites stl/ and step/ from the saved parts, after changing sizes in SolidWorks:
#   powershell -ExecutionPolicy Bypass -File build.ps1 -Mode export
param([string]$Out = $PSScriptRoot, [ValidateSet('build', 'test', 'export')][string]$Mode = 'build',
      [string]$Sizes = "$PSScriptRoot\dimensions.txt")
$ErrorActionPreference = 'Stop'
$sw = 'C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS'
$refs = "$sw\SolidWorks.Interop.sldworks.dll", "$sw\api\redist\SolidWorks.Interop.swconst.dll"
Add-Type -Path $refs
Add-Type -Path "$PSScriptRoot\Build.cs", "$PSScriptRoot\Assemble.cs" -ReferencedAssemblies $refs
[Build]::Go($Out, $Sizes, $Mode)
Add-Type -AssemblyName System.Drawing
Get-ChildItem (Join-Path $Out 'images') -Filter *.bmp | ForEach-Object {
    $picture = [Drawing.Image]::FromFile($_.FullName)
    $picture.Save([IO.Path]::ChangeExtension($_.FullName, 'png'), [Drawing.Imaging.ImageFormat]::Png)
    $picture.Dispose()
    Remove-Item $_.FullName
}
