[CmdletBinding(DefaultParameterSetName='Full', PositionalBinding=$false)]
param(
    [Parameter(ParameterSetName='Target')][ValidateNotNullOrEmpty()][string[]]$Suite,
    [Parameter(ParameterSetName='Group')][ValidateSet('master','slave','can')][string]$Module,
    [Parameter(ParameterSetName='Inventory')][switch]$List
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$root = Split-Path -Parent $PSScriptRoot
$proto = 'common/can_proto/motion_can_proto.c'
$hub = 'master-g0b1/App/hub_master.c'
$can = 'master-g0b1/Bsp/bsp_can_g0_core.c'
$f4Safety = 'slave-f405/Bsp/bsp_safety_f4_core.c'
$f4Motion = 'slave-f405/App/stepper_motion.c'
$f4Can = 'slave-f405/Bsp/bsp_can_f4_core.c'
$f4Slave = 'slave-f405/App/slave_stepper.c'
$suites = [ordered]@{
    test_dual = @($proto, $hub, $can)
    test_f4_app = @($proto, $hub, $f4Safety, $f4Motion, $f4Can, $f4Slave)
    test_can_proto = @($proto)
    test_hub_master = @($proto, $hub)
    test_bsp_can_g0_logic = @($proto, $can, $hub)
    test_bsp_safety_f4 = @($f4Safety)
    test_stepper_motion = @($f4Motion)
    test_bsp_can_f4_logic = @($f4Can)
    test_slave_stepper = @($proto, $f4Safety, $f4Motion, $f4Can, $f4Slave)
    test_property_invariants = @($proto, $hub, $f4Safety)
}
$all = @($suites.Keys)
$groups = [ordered]@{
    master = @($all | Where-Object { $hub -in $suites[$_] })
    slave  = @($all | Where-Object { $suites[$_] -like 'slave-f405/*' })
    can    = @($all | Where-Object { $proto -in $suites[$_] -or $_ -like 'test_bsp_can_*' })
}
if ($List) {
    foreach ($key in $groups.Keys) { Write-Output ("{0}: {1}" -f $key, ($groups[$key] -join ', ')) }
    return
}
$selected = $all
if ($PSBoundParameters.ContainsKey('Suite')) {
    $requested = @($Suite -split ',' | ForEach-Object { $_.Trim() })
    foreach ($item in $requested) {
        if ($item -notin $all) { throw "Unknown suite '$item'. Use -List." }
    }
    $selected = @($all | Where-Object { $_ -in $requested })
} elseif ($Module) {
    $Module = $Module.ToLowerInvariant()
    $selected = @($groups[$Module])
}
if (-not $selected -or @($selected | Where-Object { $_ -notin $all }).Count) { throw 'Empty test selection' }
$partial = $PSBoundParameters.ContainsKey('Suite') -or $Module
if ($partial) { Write-Host "[PARTIAL] $selected (not full regression)" }

$buildRoot = if ($env:HOST_TEST_BUILD_DIR) {
    [System.IO.Path]::GetFullPath($env:HOST_TEST_BUILD_DIR)
} else {
    Join-Path $PSScriptRoot 'build'
}
# Own only this run's directory, never the caller's build root.
$build = Join-Path $buildRoot ([guid]::NewGuid().ToString('N'))
$oldTmp = $env:TMP
$oldTemp = $env:TEMP
Push-Location $root
try {
    New-Item -ItemType Directory -Path $build | Out-Null
    $env:TMP = $env:TEMP = $build
    $gcc = (Get-Command gcc -CommandType Application -ErrorAction Stop).Source
    $flags = @('-std=c11', '-Wall', '-Wextra', '-Wdouble-promotion', '-Werror', '-UNDEBUG', '-DHOST_TEST',
               '-Icommon/can_proto', '-Imaster-g0b1/App', '-Imaster-g0b1/Bsp',
               '-Islave-f405/App', '-Islave-f405/Bsp', '-Itests/registers')
    $failed = @()
    foreach ($name in $selected) {
        $exe = Join-Path $build "$name.exe"
        $sources = $suites[$name]
        Write-Host "[GCC] $name $flags"
        & $gcc @flags "tests/$name.c" @sources -o $exe -lm
        if ($LASTEXITCODE -eq 0) { & $exe }
        if ($LASTEXITCODE -ne 0) { $failed += $name }
    }
    if ($failed.Count) { throw "Failed suites: $failed" }
    if ($partial) {
        if ($Module) {
            & python -B -X utf8 tools/check_repo.py --module $Module
            if ($LASTEXITCODE -ne 0) { throw 'Module checks failed' }
        }
        Write-Host "[PASS] PARTIAL: $selected"
        return
    }
    & python -B -X utf8 tests/test_repo.py
    if ($LASTEXITCODE -ne 0) { throw 'Generated tree regression failed' }
    & python -B -X utf8 tools/check_repo.py
    if ($LASTEXITCODE -ne 0) { throw 'Repository checks failed' }
    Write-Host '[PASS] All host suites and repository checks'
} finally {
    $env:TMP = $oldTmp
    $env:TEMP = $oldTemp
    if (Test-Path -LiteralPath $build) { Remove-Item -LiteralPath $build -Recurse -Force }
    Pop-Location
}
