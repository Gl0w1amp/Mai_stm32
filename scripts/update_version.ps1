$version = git describe --tags --always --dirty
if ($LASTEXITCODE -ne 0) {
    Write-Host "Git command failed. Using default version."
    $version = "v0.0.0-unknown"
}

# Parse version string (e.g., v0.1.3-2-gd50f900)
if ($version -match "v?(\d+)\.(\d+)\.(\d+)") {
    $major = $matches[1]
    $minor = $matches[2]
    $patch = $matches[3]
} else {
    $major = 0
    $minor = 0
    $patch = 0
}

# Get Git Hash
$gitHash = git rev-parse --short=8 HEAD
if ($LASTEXITCODE -ne 0) { $gitHash = "00000000" }

# Get Timestamp
$timestamp = Get-Date -Format "yyyy-MM-dd HH:mm"

# Replay identity for the touch trace (docs/touch-trace.md): the blob id of
# the capsense_core.c this image is built from (the working tree, so a local
# edit is named too), and whether the tree differed from the commit. Keep in
# step with the "Generate version header" step of build-stm32.yml.
$coreSource = Join-Path $PSScriptRoot "..\Core\Src\capsense_core.c"
$algoHash = git hash-object $coreSource
if (($LASTEXITCODE -eq 0) -and ($algoHash -match "^[0-9a-f]{40}$")) {
    $algoDefine = "#define FW_ALGO_HASH 0x$($algoHash.Substring(0, 8))u"
} else {
    $algoDefine = "/* FW_ALGO_HASH unavailable: git hash-object failed */"
}
$dirty = 0
if ($version -match "-dirty$") { $dirty = 1 }

$headerContent = @"
#ifndef APP_VERSION_H
#define APP_VERSION_H

#define FIRMWARE_VERSION "$version"
#define FW_VER_MAJOR $major
#define FW_VER_MINOR $minor
#define FW_VER_PATCH $patch
#define FW_GIT_HASH "$gitHash"
#define FW_BUILD_TIME "$timestamp"
$algoDefine
#define FW_DIRTY ${dirty}u

#endif // APP_VERSION_H
"@

$headerPath = Join-Path $PSScriptRoot "..\Core\Inc\app_version.h"
Set-Content -Path $headerPath -Value $headerContent -Encoding ASCII
Write-Host "Updated app_version.h with version: $version"
