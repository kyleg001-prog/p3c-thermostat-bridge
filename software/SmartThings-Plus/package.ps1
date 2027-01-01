[CmdletBinding(DefaultParameterSetName="Preview")]
param(
  [string]$Cli="smartthings",
  [switch]$IncludeSupply,
  [ValidatePattern('^[A-Za-z][A-Za-z0-9]*\.[A-Za-z][A-Za-z0-9]*$')][string]$HistoryId,
  [Parameter(ParameterSetName="Register",Mandatory=$true)][switch]$Register,
  [Parameter(ParameterSetName="Existing",Mandatory=$true)]
  [ValidatePattern('^[A-Za-z][A-Za-z0-9]*\.[A-Za-z][A-Za-z0-9]*$')][string]$CapabilityId,
  [Parameter(ParameterSetName="Existing")][switch]$CreatePresentation
)
$ErrorActionPreference="Stop"
$preview=$PSCmdlet.ParameterSetName -eq 'Preview'
$source=Join-Path $PSScriptRoot 'driver'
$build=Join-Path $PSScriptRoot 'build'
$placeholder='localtest00000.bridgeTelemetry'
if($Register) {
  # Only this explicit mode creates an account capability. Never install or switch drivers.
  $response=& $Cli capabilities:create --input (Join-Path $PSScriptRoot 'capability.json') --json
  if($LASTEXITCODE){throw 'Capability registration failed. Check your CLI login before retrying.'}
  $CapabilityId=($response | ConvertFrom-Json).id
  if($CapabilityId -notmatch '^[A-Za-z][A-Za-z0-9]*\.[A-Za-z][A-Za-z0-9]*$'){throw 'Check the registered ID in SmartThings before proceeding.'}
  $HistoryId=(& $Cli capabilities:create --input (Join-Path $PSScriptRoot 'history-capability.json') --json | ConvertFrom-Json).id
  if($LASTEXITCODE -or !$HistoryId){throw "Check history registration. Telemetry ID is $CapabilityId."}
  Write-Host "Registered $HistoryId."
  Write-Host "Registered $CapabilityId. Save this ID for future builds."
}
if(!$HistoryId -and !$preview){$HistoryId=$CapabilityId.Split('.')[0]+'.bridgeHistory'}
if($preview){$HistoryId='localtest00000.bridgeHistory'}
if($Register -or $CreatePresentation) {
  & $Cli capabilities:presentation:create $HistoryId --input (Join-Path $PSScriptRoot 'history-presentation.json')
  if($LASTEXITCODE){throw "Check the presentation for $HistoryId."}
  & $Cli capabilities:presentation:create $CapabilityId --input (Join-Path $PSScriptRoot 'presentation.json')
  if($LASTEXITCODE){throw "Check the presentation for $CapabilityId. Resume with -CapabilityId $CapabilityId -CreatePresentation if absent."}
}
if($preview){$CapabilityId=$placeholder}
elseif($CapabilityId -eq $placeholder){throw 'Use the actual registered ID.'}
$name=if($preview){'thermostat-plus-preview'}else{"thermostat-plus-$CapabilityId"}
if($IncludeSupply){$name+='-supply'}
$dest=Join-Path $build $name
$zip=Join-Path $build "$name.zip"
$utf8=[Text.UTF8Encoding]::new($false)
foreach($path in 'config.yml','fingerprints.yml','profiles/thermostat-plus.yml','src/init.lua','src/telemetry.lua'){
  $out=Join-Path $dest $path
  New-Item -Type Directory -Force -Path (Split-Path $out -Parent) | Out-Null
  $text=[IO.File]::ReadAllText((Join-Path $source $path))
  if($IncludeSupply -and $path -eq 'profiles/thermostat-plus.yml'){
    $text=$text.TrimEnd()+"`n"+[IO.File]::ReadAllText((Join-Path $PSScriptRoot 'supply-component.yml'))
  }
  [IO.File]::WriteAllText($out,$text.Replace($placeholder,$CapabilityId).Replace('localtest00000.bridgeHistory',$HistoryId),$utf8)
}
& $Cli edge:drivers:package $dest --build-only $zip
if($LASTEXITCODE){throw 'SmartThings package build failed.'}
if($preview){Write-Warning 'Offline preview only. Register the capability before deploying.'}
Write-Output $zip
