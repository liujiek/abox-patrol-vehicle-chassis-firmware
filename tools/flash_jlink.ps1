[CmdletBinding(SupportsShouldProcess)]
param(
    [Parameter(Mandatory)] [string] $Binary,
    [ValidateSet('Boot', 'Full')] [string] $Mode = 'Boot',
    [string] $JLinkExe,
    [string] $StateA,
    [string] $StateB,
    [string] $Config,
    [ValidateSet('v1', 'v2', 'v3')] [string] $Board = 'v2'
)

$ErrorActionPreference = 'Stop'
function Resolve-JLinkCommander([string] $requested) {
    if (-not [string]::IsNullOrWhiteSpace($requested)) {
        if ([IO.Path]::IsPathRooted($requested) -or $requested.Contains('\')) {
            $candidate = (Resolve-Path -LiteralPath $requested -ErrorAction Stop).Path
        } else {
            $candidate = (Get-Command $requested -ErrorAction Stop).Source
        }
        if ([IO.Path]::GetFileName($candidate).ToLowerInvariant() -ne 'jlink.exe') {
            throw "Refusing non-SEGGER executable: $candidate"
        }
        return $candidate
    }
    $registryPaths = @(
        'HKLM:\SOFTWARE\SEGGER\J-Link',
        'HKLM:\SOFTWARE\WOW6432Node\SEGGER\J-Link',
        'HKCU:\SOFTWARE\SEGGER\J-Link'
    )
    foreach ($registryPath in $registryPaths) {
        try {
            $installPath = (Get-ItemProperty -LiteralPath $registryPath -Name InstallPath -ErrorAction Stop).InstallPath
            $candidate = Join-Path ([string]$installPath) 'JLink.exe'
            if (Test-Path -LiteralPath $candidate) { return (Resolve-Path -LiteralPath $candidate).Path }
        } catch { }
    }
    $known = @(
        'D:\Program Files\SEGGER\JLink\JLink.exe',
        'C:\Program Files\SEGGER\JLink\JLink.exe',
        'C:\Program Files (x86)\SEGGER\JLink\JLink.exe'
    )
    foreach ($candidate in $known) {
        if (Test-Path -LiteralPath $candidate) { return (Resolve-Path -LiteralPath $candidate).Path }
    }
    throw 'SEGGER JLink.exe not found. Pass -JLinkExe with the full path.'
}
function Get-ImageSha256([byte[]] $bytes, [int] $offset, [int] $length) {
    $hash = [Security.Cryptography.SHA256]::Create()
    try { return [BitConverter]::ToString($hash.ComputeHash($bytes, $offset, $length)).Replace('-', '') }
    finally { $hash.Dispose() }
}

function Assert-Artifact($manifest, [string] $address, [int] $size, [string] $sha256) {
    $entries = @($manifest.artifacts | Where-Object {
        $_.load_address -eq $address -and $_.length -eq $size -and $_.sha256 -eq $sha256
    })
    if ($entries.Count -ne 1) { throw "Image hash or size mismatch in package manifest at $address." }
}

# Board is the operator's physical PCB selection. V1 and V3 have the same MCU.
$Board = $Board.ToLowerInvariant()
$device = if ($Board -eq 'v2') { 'STM32F105RC' } else { 'GD32F105RCT6' }
$mcu = if ($Board -eq 'v2') { 'STM32F105RCT6' } else { 'GD32F105RCT6' }
$otaScheme = if ($Board -eq 'v3') { 'boot_v2_nor' } else { 'boot_v2_ufs' }
# Pin the Boot hash to this product's release contract, independent of the supplied package.
$contractName = if ($Board -eq 'v2') { 'release_contract.json' } else { "release_contract_$Board.json" }
$contract = Get-Content -LiteralPath (Join-Path $PSScriptRoot $contractName) -Raw -Encoding UTF8 | ConvertFrom-Json
$expected = $contract.manifest_constraints
$item = Get-Item -LiteralPath $Binary -ErrorAction Stop
if ($item.PSIsContainer -or ($Mode -eq 'Boot' -and $item.Length -ne 0x8000) -or
    ($Mode -eq 'Full' -and ($item.Length -lt 0x8008 -or $item.Length -gt 0x3E000))) {
    throw "Invalid $Mode size. Boot must be 32 KiB and Full must end before Config recovery at 0x0803E000."
}
$image = [IO.File]::ReadAllBytes($item.FullName)
if ($image.Length -ne $item.Length -or $expected.board -cne $Board -or
    $contract.frozen_boot_sha256 -ne (Get-ImageSha256 $image 0 0x8000)) {
    throw "Frozen Boot mismatch for $Board. Check -Board and the selected image."
}

$manifestDirectory = $item.DirectoryName
$namedVersion = $null
if ($Mode -eq 'Full' -and $item.BaseName -match '^(patrol-chassis-[0-9]+\.[0-9]+\.[0-9]+)-(V[123])$') {
    $baseVersion = $Matches[1]
    if ($Matches[2] -ine $Board -or $item.Directory.Name -cne $baseVersion) {
        throw 'Named Full image does not match the selected board or package directory.'
    }
    $namedVersion = "$baseVersion-$Board"
    $manifestDirectory = Join-Path $item.DirectoryName $item.BaseName
}
$manifests = @(Get-ChildItem -LiteralPath $manifestDirectory -File -Filter '*.manifest.json')
if ($manifests.Count -gt 1) { throw 'Ambiguous firmware manifests. Use a single package directory.' }
$release = $manifests.Count -eq 1 -and $manifests[0].Name -eq 'release.manifest.json'
$debug = $manifests.Count -eq 1 -and $manifests[0].Name -eq 'debug.manifest.json'
if ($namedVersion -and !$release) { throw 'Named Full image requires its board manifest.' }
if ($Board -eq 'v3' -and $Mode -eq 'Full' -and -not $release) {
    throw 'V3 Full requires its matching release.manifest.json in the same board directory.'
}
$suffix = @{ v1 = '-(v1|gd)'; v2 = '(-(v2|st))?'; v3 = '-v3' }[$Board]
$versionPattern = '^patrol-chassis-[0-9]+\.[0-9]+\.[0-9]+' + $suffix + '\z'
$version = $null
if ($Mode -eq 'Full') {
    $sp = [BitConverter]::ToUInt32($image, 0x8000)
    $reset = [BitConverter]::ToUInt32($image, 0x8004)
    if ($sp -lt 0x20000000 -or $sp -gt 0x20010000 -or ($sp -band 7) -ne 0 -or
        ($reset -band 1) -ne 1 -or $reset -lt 0x08008000 -or ($reset - 1) -ge (0x08000000 + $image.Length)) {
        throw 'Invalid App vectors at 0x08008000.'
    }
    $app = [Text.Encoding]::ASCII.GetString($image, 0x8000, $image.Length - 0x8000)
    $versions = [regex]::Matches($app, 'PATROL_VEHICLE_CHASSIS_FW_VERSION=([^\x00]+)\x00')
    $mcus = [regex]::Matches($app, 'ABOX_MCU=([^\x00]+)\x00')
    $boards = [regex]::Matches($app, 'ABOX_BOARD=([^\x00]+)\x00')
    if ($versions.Count -ne 1 -or $mcus.Count -ne 1 -or $mcus[0].Groups[1].Value -cne $mcu) {
        throw "Missing, conflicting or incorrect Patrol App markers for $Board."
    }
    if (($Board -eq 'v3' -and $boards.Count -ne 1) -or $boards.Count -gt 1 -or
        ($boards.Count -eq 1 -and $boards[0].Groups[1].Value -cne $Board)) {
        throw "App board marker does not match $Board."
    }
    $version = $versions[0].Groups[1].Value
    if ($namedVersion -and $version -cne $namedVersion) { throw 'Named Full image version mismatch.' }
    if ($debug -and $Board -eq 'v2') {
        $versionPattern = '^patrol-chassis-[0-9]+\.[0-9]+\.[0-9]+(?!.*-(v1|v3|gd)\z)[A-Za-z0-9._+-]*\z'
    }
    if ($version -cnotmatch $versionPattern) {
        throw "App version does not match $Board."
    }
}

# Cross-check the nearby package metadata, including the selected binary's hash.
# A standalone frozen Boot has its identity verified above, independent of its filename.
if ($manifests.Count -eq 1) {
    $manifest = Get-Content -LiteralPath $manifests[0].FullName -Raw -Encoding UTF8 | ConvertFrom-Json
    $digest = Get-ImageSha256 $image 0 $image.Length
    if ($debug) {
        if ($Board -ne 'v2' -or $manifest.kind -ne 'online-debug' -or $manifest.boot_version -ne $expected.boot_version -or
            ($Mode -eq 'Full' -and ($manifest.full_length -ne $image.Length -or $manifest.full_sha256 -ne $digest -or
                                    $manifest.app_version -cne $version))) {
            throw 'Debug manifest does not match the selected board or image.'
        }
    } else {
        if (-not $release -or $manifest.product -cne $contract.product -or $manifest.board -cne $Board -or
            $manifest.hardware -cne $expected.hardware -or $manifest.boot_version -cne $expected.boot_version -or
            $manifest.ota_scheme -cne $otaScheme -or $manifest.version -cnotmatch $versionPattern -or
            $manifest.version_marker -cne "PATROL_VEHICLE_CHASSIS_FW_VERSION=$($manifest.version)" -or
            ($Mode -eq 'Full' -and $manifest.version -cne $version)) {
            throw "Package manifest does not match $Board or the selected App."
        }
        Assert-Artifact $manifest '0x08000000' 0x8000 $contract.frozen_boot_sha256
        if ($Mode -eq 'Full') {
            $appSize = $image.Length - 0x8000
            Assert-Artifact $manifest '0x08008000' $appSize (Get-ImageSha256 $image 0x8000 $appSize)
            Assert-Artifact $manifest '0x08000000' $image.Length $digest
        }
    }
}
$statePaths = @()
if ($StateA) {
    $statePaths += [ordered]@{ path = (Resolve-Path -LiteralPath $StateA).Path; address = '0x0803E800' }
}
if ($StateB) {
    $statePaths += [ordered]@{ path = (Resolve-Path -LiteralPath $StateB).Path; address = '0x0803F000' }
}
foreach ($state in $statePaths) {
    if ((Get-Item -LiteralPath $state.path).Length -ne 0x800) { throw "BootState image must be exactly 0x800 bytes: $($state.path)" }
}
$configPath = $null
if ($Config) {
    $configPath = (Resolve-Path -LiteralPath $Config).Path
    if ((Get-Item -LiteralPath $configPath).Length -ne 0x800) {
        throw "Config page image must be exactly 0x800 bytes: $configPath"
    }
}
$plan = "Flash and verify $Mode from $($item.FullName) at 0x08000000"
foreach ($state in $statePaths) { $plan += ", $($state.path) at $($state.address)" }
if ($configPath) { $plan += ", $configPath at 0x0803F800" }
if (-not $PSCmdlet.ShouldProcess("$Board ($device)", $plan)) { return }
$JLinkExe = Resolve-JLinkCommander $JLinkExe
$address = '0x08000000'
$tempRoot = Join-Path ([IO.Path]::GetTempPath()) ('patrol-chassis-jlink-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force -Path $tempRoot | Out-Null
$commandFile = Join-Path $tempRoot 'flash.jlink'
try {
    # Use the exact bytes checked above even if a build replaces the package meanwhile.
    $path = Join-Path $tempRoot 'image.bin'
    [IO.File]::WriteAllBytes($path, $image)
    @(
        "device $device",
        'if SWD',
        'speed 4000',
        'RSetType 3',
        'connect',
        'h',
        "loadbin `"$path`", $address",
        "verifybin `"$path`", $address",
        $(foreach ($state in $statePaths) { "loadbin `"$($state.path)`", $($state.address)"; "verifybin `"$($state.path)`", $($state.address)" }),
        $(if ($configPath) { "loadbin `"$configPath`", 0x0803F800"; "verifybin `"$configPath`", 0x0803F800" }),
        'r',
        'g',
        'qc'
    ) | Set-Content -LiteralPath $commandFile -Encoding ASCII
    & $JLinkExe -ExitOnError 1 -CommanderScript $commandFile
    if ($LASTEXITCODE -ne 0) { throw "J-Link failed with exit code $LASTEXITCODE" }
}
finally {
    $resolved = (Resolve-Path -LiteralPath $tempRoot).Path
    $tempBase = [IO.Path]::GetFullPath([IO.Path]::GetTempPath())
    if ($resolved.StartsWith($tempBase, [StringComparison]::OrdinalIgnoreCase)) {
        Remove-Item -LiteralPath $resolved -Recurse -Force
    }
}
