[CmdletBinding()]
param(
    [ValidateSet('Debug', 'Release')] [string] $Configuration = 'Release',
    [string] $AppVersion = '',
    [switch] $BenchSteering,
    [switch] $BenchDrive,
    [switch] $EnableActuation,
    [string] $VerifiedCandidate,
    [string] $VerifiedCandidateV1,
    [switch] $ReleasePair,
    [ValidateSet('Board', 'Legacy', 'LegacyNumericV2')] [string] $VersionScheme = 'Board',
    [ValidateSet('paired', 'v1', 'v2', 'v3')] [string] $Board = 'paired'
)

$ErrorActionPreference = 'Stop'
$Board = $Board.ToLowerInvariant()
$single = $Board -ne 'paired'
if ($single -and ($ReleasePair -or $BenchDrive -or $BenchSteering -or $VerifiedCandidate -or
                  $VerifiedCandidateV1 -or $VersionScheme -ne 'Board')) {
    throw 'Single-board candidates require board suffixes and cannot use paired publication options.'
}
if ($Configuration -ne 'Release') { throw 'Formal dist accepts Release only; use build_online_debug.ps1 for Debug.' }
if ($BenchDrive) { $BenchSteering = $true }
if (!$single -and $EnableActuation -and (-not $BenchDrive -or $ReleasePair)) {
    throw 'Motion-enabled release requires -BenchDrive and a single verified App candidate.'
}
if ($BenchSteering -and ($Configuration -ne 'Release' -or $ReleasePair -or
    [string]::IsNullOrWhiteSpace($VerifiedCandidate) -or !(Test-Path -LiteralPath $VerifiedCandidate -PathType Leaf) -or
    [string]::IsNullOrWhiteSpace($VerifiedCandidateV1) -or !(Test-Path -LiteralPath $VerifiedCandidateV1 -PathType Leaf))) {
    throw 'Paired steering publication requires exact verified V2 and V1 candidate images.'
}
$product = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
. (Join-Path $PSScriptRoot 'product_version.ps1')
$AppVersion = Resolve-PatrolChassisAppVersion -ProductRoot $product -Override $AppVersion
if ($AppVersion -notmatch '^patrol-chassis-[0-9]+\.[0-9]+\.[0-9]+$' -or $AppVersion.Length -gt 28) {
    throw 'Use the base patrol-chassis version (28 ASCII bytes max before the board suffix).'
}
$entry = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'release_entry.json') -Raw | ConvertFrom-Json
$steeringCompiled = [bool]$BenchSteering
$driveCompiled = [bool]$BenchDrive
$actuationCompiled = $EnableActuation.IsPresent
if (-not $BenchSteering -and -not $ReleasePair) {
    # Preserve the declared production build policy; runtime safety gates remain mandatory.
    $steeringCompiled = [bool]$entry.formal_options.steering_executor
    $driveCompiled = [bool]$entry.formal_options.drive_executor
    if (!$single) { $actuationCompiled = [bool]$entry.formal_options.actuation }
}
$platform = Join-Path $product 'platform'
. (Join-Path $platform 'tools/standard_release.ps1')
$stableVersion = 'patrol-chassis-0.1.0'
$version = if ($ReleasePair) { $stableVersion } else { $AppVersion }
$boardVersions = switch ($VersionScheme) {
    'Board'           { @{ v1 = "$version-v1"; v2 = "$version-v2" } }
    'Legacy'          { @{ v1 = "$version-gd"; v2 = "$version-st" } }
    'LegacyNumericV2' { @{ v1 = "$version-gd"; v2 = $version } }
}
$targets = @(
    @{ board = 'v1'; hardware = 'gd32f105_ec800_v1'; bootTarget = 'targets/gd32f105_abox_boot'
       bootLinker = 'boot.ld'; bootVersion = 'abox-boot-2.3.0-gd'; contract = 'tools/release_contract_v1.json'
       marker = 'ABOX_MCU=GD32F105RCT6'; otherMarker = 'ABOX_MCU=STM32F105RCT6'
       budget = 'tools/service_stack_budget_gd32.json'; version = $boardVersions.v1; candidate = $VerifiedCandidateV1 },
    @{ board = 'v2'; hardware = 'stm32f105_ec800_v1'; bootTarget = 'targets/stm32f105_abox_boot'
       bootLinker = 'STM32F105xx_FLASH.ld'; bootVersion = 'abox-boot-2.3.0'; contract = 'tools/release_contract.json'
       marker = 'ABOX_MCU=STM32F105RCT6'; otherMarker = 'ABOX_MCU=GD32F105RCT6'
       budget = 'tools/service_stack_budget.json'; version = $boardVersions.v2; candidate = $VerifiedCandidate },
    @{ board = 'v3'; hardware = 'gd32f105_ec800_v3'; bootTarget = 'targets/gd32f105_abox_boot'
       bootLinker = 'boot.ld'; bootVersion = 'abox-boot-2.3.0-gd-v3-nor'; contract = 'tools/release_contract_v3.json'
       marker = 'ABOX_MCU=GD32F105RCT6'; otherMarker = 'ABOX_MCU=STM32F105RCT6'
       budget = 'tools/service_stack_budget_v3.json'; version = "$version-v3" }
)
# Normal releases also export a matched V3 candidate beside the two formal
# images. Legacy transition releases retain their original two-board format.
$bundle = !$single -and !$ReleasePair -and $VersionScheme -eq 'Board'
if ($single) {
    $targets = @($targets | Where-Object { $_.board -eq $Board })
} elseif (!$bundle) {
    $targets = @($targets | Where-Object { $_.board -ne 'v3' })
}
$credentialBuildRoot = Join-Path ([IO.Path]::GetTempPath()) ('patrol-chassis-release-' + [Guid]::NewGuid().ToString('N'))

function Get-GitValue([string] $repo, [string[]] $arguments) { return (& git -C $repo @arguments | Out-String).Trim() }
function Get-Dirty([string] $repo) { return -not [string]::IsNullOrWhiteSpace((& git -C $repo status --porcelain | Out-String).Trim()) }
function Get-Usage([string] $elf) {
    $bin = [IO.Path]::ChangeExtension($elf, '.bin')
    $ramEnd = [int64]0x20000000
    foreach ($line in (& arm-none-eabi-objdump -h $elf)) {
        if ($line -match '^\s*\d+\s+\S+\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+') {
            $size = [Convert]::ToInt64($Matches[1], 16)
            $vma = [Convert]::ToInt64($Matches[2], 16)
            if ($vma -ge 0x20000000 -and $vma -lt 0x20010000) { $ramEnd = [Math]::Max($ramEnd, $vma + $size) }
        }
    }
    return [ordered]@{ flash_bytes = (Get-Item -LiteralPath $bin).Length; ram_bytes = ($ramEnd - 0x20000000) }
}
function Get-Artifact([string] $path, [string] $address) {
    return Get-ABoxReleaseArtifact -Path $path -LoadAddress $address
}
function Assert-FormalBootArtifacts([string] $buildDirectory) {
    $forbidden = @(
        'ABOX_BOOT_FAULT_INJECTION_TEST', 'testBuild=1', 'TEST_HOLD',
        'APP_PROGRAM_P10', 'APP_PROGRAM_P50', 'APP_PROGRAM_P90',
        'BOOTSTATE_AFTER_ERASE', 'BOOTSTATE_AFTER_HEADER', 'BOOTSTATE_MID_RECORD',
        'BOOTSTATE_BEFORE_CRC', 'BOOTSTATE_BOTH_INVALID', 'INVALID_VECTOR', 'UFS_CANDIDATE_MISSING'
    )
    $files = Get-ChildItem -LiteralPath $buildDirectory -File |
        Where-Object { $_.Extension.ToLowerInvariant() -in @('.bin', '.map', '.lst', '.elf') }
    foreach ($file in $files) {
        $text = [Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($file.FullName))
        foreach ($marker in $forbidden) {
            if ($text.IndexOf($marker, [StringComparison]::Ordinal) -ge 0) {
                throw "Formal Boot artifact contains forbidden test marker '$marker': $($file.FullName)"
            }
        }
    }
}
function Invoke-TargetBuild([string] $role, [string] $target, [string] $buildName,
                            [string[]] $definitions, [string] $buildRoot = '', [string] $budget = '') {
    $source = Join-Path $product $role
    $build = if ([string]::IsNullOrWhiteSpace($buildRoot)) {
        Join-Path $source "build/$buildName"
    } else {
        Join-Path $buildRoot $buildName
    }
    if ($role -ne 'app') { throw 'Release builds App only; Boot must be frozen.' }
    return Invoke-ABoxAppBuild -ProductRoot $product -BuildDirectory $build -Target $target -Configuration $Configuration -Definitions $definitions -ServiceStackBudget $budget
}

try {
    $productCommit = Get-GitValue $product @('rev-parse', 'HEAD')
    $platformCommit = Get-GitValue $platform @('rev-parse', 'HEAD')
    $productDirty = Get-Dirty $product; $platformDirty = Get-Dirty $platform
    if ($platformDirty -or ($productDirty -and $Board -ne 'v3')) { throw 'Release requires clean product and platform worktrees (manifest product_dirty=false).' }
    $release = Join-Path $credentialBuildRoot 'release-stage'
    New-Item -ItemType Directory -Force -Path $release | Out-Null
    foreach ($target in $targets) {
        $bootTarget = Join-Path $platform $target.bootTarget
        $nor = $target.board -eq 'v3'
        $bootName = if ($nor) { 'ABox_GD_V3_NOR_Boot.bin' } else { 'ABox_Boot.bin' }
        $bootArtifact = Join-Path $bootTarget "dist/$bootName"
        $bootVerifier = Join-Path $bootTarget 'tools/verify_boot_artifact.py'
        $contract = Join-Path $product $target.contract
        & (Join-Path $platform 'tools/validate_flash_layout.ps1') -BootLinker (Join-Path $bootTarget $target.bootLinker) -AppLinker (Join-Path $product 'app/STM32F105xx_FLASH.ld') | Out-Host
        if (-not $?) { throw "Flash layout validation failed: $($target.board)" }
        foreach ($required in @($bootArtifact, $bootVerifier, $contract)) {
            if (-not (Test-Path -LiteralPath $required -PathType Leaf)) { throw "Missing release input: $required" }
        }
        $verifyOptions = @()
        if ($nor) { $verifyOptions += '--nor' }
        & python $bootVerifier $bootArtifact @verifyOptions | Out-Host
        if ($LASTEXITCODE -ne 0) { throw "Frozen platform Boot validation failed: $($target.board)" }
        Assert-FormalBootArtifacts (Split-Path -Parent $bootArtifact)
        $bootUsage = [ordered]@{ image_bytes = (Get-Item -LiteralPath $bootArtifact).Length; source = "platform/$($target.bootTarget)" }
        $appDefinitions = @("-DPATROL_CHASSIS_APP_VERSION_OVERRIDE=$($target.version)", "-DPATROL_ACTIVE_CAR=0",
                            "-DABOX_HARDWARE=$($target.hardware)", "-DABOX_BOARD_VERSION=$($target.board)")
        $appDefinitions += "-DPATROL_CHASSIS_ACTUATION_ENABLED=$(if ($actuationCompiled) { 'ON' } else { 'OFF' })"
        $appDefinitions += "-DPATROL_CHASSIS_POWER_OUTPUT_ENABLED=$(if ($actuationCompiled) { 'ON' } else { 'OFF' })"
        $appDefinitions += "-DPATROL_STEERING_EXECUTOR_ENABLED=$(if ($steeringCompiled) { 'ON' } else { 'OFF' })"
        $appDefinitions += "-DPATROL_DRIVE_EXECUTOR_ENABLED=$(if ($driveCompiled) { 'ON' } else { 'OFF' })"
        $app = Invoke-TargetBuild 'app' 'Patrol_Vehicle_Chassis_App' "ABoxUnified$Configuration-$($target.board)" $appDefinitions $credentialBuildRoot (Join-Path $product $target.budget)
        $appText = [Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($app.bin))
        if (-not $appText.Contains($target.marker + [char]0) -or $appText.Contains($target.otherMarker + [char]0)) {
            throw "Formal App MCU marker mismatch: $($target.board)"
        }
        & python (Join-Path $PSScriptRoot 'verify_can2_stack.py') (Split-Path -Parent $app.elf)
        if ($LASTEXITCODE -ne 0) { throw 'CAN2 owner stack validation failed; dist was not replaced.' }
        & python (Join-Path $PSScriptRoot 'verify_encoder_stack.py') (Split-Path -Parent $app.elf)
        if ($LASTEXITCODE -ne 0) { throw 'Encoder stack validation failed; dist was not replaced.' }
        if ($target.board -eq 'v3') {
            & python (Join-Path $platform 'tools/verify_service_stack.py') --build (Split-Path -Parent $app.elf) `
                --budget (Join-Path $PSScriptRoot 'a02_stack_budget_v3.json')
            if ($LASTEXITCODE -ne 0) { throw 'A02 stack validation failed; dist was not replaced.' }
        }
        $appUsage = Get-Usage $app.elf
        if ($steeringCompiled) {
            & python (Join-Path $PSScriptRoot 'verify_bench_stack.py') (Split-Path -Parent $app.elf)
            if ($LASTEXITCODE -ne 0) { throw 'Steering stack validation failed' }
        }
        if ($BenchSteering -and !$nor) {
            if ((Get-FileHash -LiteralPath $app.bin -Algorithm SHA256).Hash -ne
                (Get-FileHash -LiteralPath $target.candidate -Algorithm SHA256).Hash) {
                throw "Release differs from verified candidate: $($target.board)"
            }
        }
        if ((Get-Item -LiteralPath $app.bin).Length -gt 221184) { throw 'App artifact exceeds its 216 KiB region.' }
        $variantStage = Join-Path $release $target.board
        $images = New-ABoxReleaseImages -AppPath $app.bin -BootPath $bootArtifact -Stage $variantStage -ContractPath $contract -Version $target.version
        $appOut = $images.app; $bootOut = $images.boot; $fullOut = $images.full
        $manifest = [ordered]@{
            manifest_version = 3; product = 'patrol_vehicle_chassis'; version = $target.version; configuration = $Configuration
            board = $target.board; hardware = $target.hardware
            steering_executor_compiled = $steeringCompiled; drive_executor_compiled = $driveCompiled
            startup_motion_permit = $false; actuation_enabled = $actuationCompiled; power_output_enabled = $actuationCompiled; active_car = 0
            boot_version = $target.bootVersion; ota_scheme = $(if ($nor) { 'boot_v2_nor' } else { 'boot_v2_ufs' }); ota_downloader = 'app'
            app_range = '0x08008000..0x0803DFFF'; config_recovery_page = '0x0803E000'; boot_state_pages = @('0x0803E800', '0x0803F000'); config_page = '0x0803F800'
            product_commit = $productCommit; product_dirty = $productDirty; platform_commit = $platformCommit; platform_dirty = $false
            toolchain = (& arm-none-eabi-gcc --version | Select-Object -First 1).Trim(); build_options = $appDefinitions
            version_marker = "PATROL_VEHICLE_CHASSIS_FW_VERSION=$($target.version)"
            flash_ram = [ordered]@{ boot = $bootUsage; app = $appUsage; boot_limit_bytes = 32768; app_limit_bytes = 221184; ram_limit_bytes = 65536 }
            artifacts = @((Get-Artifact $appOut '0x08008000'), (Get-Artifact $bootOut '0x08000000'), (Get-Artifact $fullOut '0x08000000'))
        }
        if ($single -or $nor) { $manifest.candidate = $true }
        $manifestJson = ($manifest | ConvertTo-Json -Depth 6).Replace("`r`n", "`n") + "`n"
        [System.IO.File]::WriteAllText((Join-Path $variantStage 'release.manifest.json'), $manifestJson, [System.Text.UTF8Encoding]::new($false))
        & python (Join-Path $platform 'tools/publish_release.py') `
            --contract $contract --stage $variantStage --product-root $product --validate-only
        if ($LASTEXITCODE -ne 0) { throw "Release variant validation failed: $($target.board)" }
    }
    if ($bundle) {
        & python (Join-Path $PSScriptRoot 'artifact_store.py') --root $product --stage $release --bundle-version $version
        if ($LASTEXITCODE -ne 0) { throw "Firmware bundle publication failed for $version." }
        $packagePath = Join-Path $product "OUT/$version"
        Write-Host "V1/V2 releases in dist. Firmware package including the V3 candidate in $packagePath"
        return
    }
    $destination = if ($single) { "out/candidates/$Board" } else { 'dist' }
    $stage = if ($single) { $variantStage } else { $release }
    & python (Join-Path $PSScriptRoot 'artifact_store.py') --root $product --stage $stage --destination $destination --validate-only
    if ($LASTEXITCODE -ne 0) { throw "Firmware validation failed for $destination." }
    & python (Join-Path $PSScriptRoot 'artifact_store.py') --root $product --stage $stage --destination $destination
    if ($LASTEXITCODE -ne 0) { throw "Artifact store publication failed for $destination." }
    Write-Host "Firmware $version ($Board) written to $(Join-Path $product $destination)"
}
finally {
    if (Test-Path -LiteralPath $credentialBuildRoot) {
        $resolvedTemporary = (Resolve-Path -LiteralPath $credentialBuildRoot).Path
        $systemTemporary = [IO.Path]::GetFullPath([IO.Path]::GetTempPath())
        if (-not $resolvedTemporary.StartsWith($systemTemporary, [StringComparison]::OrdinalIgnoreCase)) {
            throw "Refusing to remove unexpected credential build path: $resolvedTemporary"
        }
        Remove-Item -LiteralPath $resolvedTemporary -Recurse -Force
    }
}
