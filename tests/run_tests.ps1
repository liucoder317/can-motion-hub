$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$root = Split-Path -Parent $PSScriptRoot
$build = Join-Path $PSScriptRoot ('build\' + [guid]::NewGuid().ToString('N'))
$oldTmp = $env:TMP
$oldTemp = $env:TEMP
Push-Location $root
try {
    New-Item -ItemType Directory -Path $build | Out-Null
    $env:TMP = $env:TEMP = $build
    $gcc = (Get-Command gcc -CommandType Application -ErrorAction Stop).Source
    $flags = @('-std=c11', '-Wall', '-Wextra', '-Wdouble-promotion', '-Werror', '-UNDEBUG',
               '-Icommon/can_proto', '-Imaster-g0b1/App', '-Imaster-g0b1/Bsp')
    $proto = 'common/can_proto/motion_can_proto.c'
    $hub = 'master-g0b1/App/hub_master.c'
    $can = 'master-g0b1/Bsp/bsp_can_g0_core.c'
    $suites = [ordered]@{
        test_can_proto = @($proto)
        test_hub_master = @($proto, $hub)
        test_bsp_can_g0_logic = @($proto, $can, $hub)
    }
    $failed = @()
    foreach ($name in $suites.Keys) {
        $exe = Join-Path $build "$name.exe"
        $sources = $suites[$name]
        Write-Host "[GCC] $name $flags"
        & $gcc @flags "tests/$name.c" @sources -o $exe -lm
        if ($LASTEXITCODE -eq 0) { & $exe }
        if ($LASTEXITCODE -ne 0) { $failed += $name }
    }
    if ($failed.Count) { throw "Failed suites: $failed" }
    & python -B -X utf8 tools/check_repo.py
    if ($LASTEXITCODE -ne 0) { throw 'Repository checks failed' }
    Write-Host '[PASS] All host suites and repository checks'
} finally {
    $env:TMP = $oldTmp
    $env:TEMP = $oldTemp
    if (Test-Path -LiteralPath $build) { Remove-Item -LiteralPath $build -Recurse -Force }
    Pop-Location
}
