$ErrorActionPreference = "Stop"

$workspaceRoot = "C:\ti\work\radar_60ghz_awr6843"
$sdkDssRoot = "C:\ti\mmwave_sdk_03_06_02_00-LTS\packages\ti\demo\xwr68xx\mmw\dss"
$sdkIncludeRoot = "C:\ti\mmwave_sdk_03_06_02_00-LTS\packages\ti\demo\xwr68xx\mmw\include"
$targetRoot = Join-Path $workspaceRoot "radar_60ghz_awr6843_dss"

if (!(Test-Path $sdkDssRoot)) {
    throw "SDK DSS source folder not found: $sdkDssRoot"
}

New-Item -ItemType Directory -Path $targetRoot -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $targetRoot "include") -Force | Out-Null

# Copy core DSS files
$coreFiles = @(
    "dss_main.c",
    "mmw_dss.h",
    "mmw_dss.cfg",
    "mmw_dss_linker.cmd",
    "mmw_dss.mak"
)

foreach ($f in $coreFiles) {
    Copy-Item (Join-Path $sdkDssRoot $f) (Join-Path $targetRoot $f) -Force
}

# Copy key common headers used by DSS demo
$commonHeaders = @(
    "mmw_config.h",
    "mmw_output.h"
)

foreach ($h in $commonHeaders) {
    Copy-Item (Join-Path $sdkIncludeRoot $h) (Join-Path $targetRoot "include\$h") -Force
}

Write-Host "DSS workspace scaffold created at: $targetRoot"
Write-Host "Next: create CCS C674x project using these files and output radar_60ghz_awr6843_dss.xe674"
