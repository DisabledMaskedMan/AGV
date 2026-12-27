param(
    [switch]$Install,
    [string]$HostName = "neardi@192.168.20.199",
    [string]$RemoteRoot = "/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver"
)
$ErrorActionPreference = "Stop"
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    $syncArgs = @("-m", "DynamicMapping3D.deploy", "--host", $HostName, "--remote-root", $RemoteRoot)
    if ($Install) { $syncArgs += "--install" }
    & python @syncArgs
    if ($LASTEXITCODE -ne 0) { throw "Independent module sync failed: $LASTEXITCODE" }
} finally {
    Pop-Location
}
