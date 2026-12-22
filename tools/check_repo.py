#!/usr/bin/env python3
"""Check portable C boundaries, generated regions, repository hygiene and static analysis."""

from pathlib import Path
import hashlib
import json
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
APP = 'master-g0b1/App/'
BSP = 'master-g0b1/Bsp/'
F4_APP = 'slave-f405/App/'
F4_BSP = 'slave-f405/Bsp/'
F4_CORE = 'slave-f405/Core/'
F4_DRV = 'slave-f405/Drivers/'
PROTO = 'common/can_proto/'
CORE = 'master-g0b1/Core/'
HEAD_VENDOR = ('master-g0b1/Drivers/', 'master-g0b1/Middlewares/')
VENDOR = ('master-g0b1/Drivers/', 'master-g0b1/Middlewares/', F4_DRV)
F4_BASELINE = ROOT / 'f405_cubemx_baseline.json'
PORTABLE = {
    APP + 'hub_master',
    APP + 'master_cfg',
    BSP + 'bsp_can_g0_core',
    F4_APP + 'stepper_cfg',
    F4_APP + 'stepper_motion',
    F4_APP + 'slave_stepper',
    F4_BSP + 'bsp_can_f4_core',
    F4_BSP + 'bsp_safety_f4_core',
}
STD = {'stdint.h', 'stdbool.h', 'stddef.h', 'string.h', 'limits.h', 'math.h', 'float.h'}
MARK = re.compile(r'\s*/\*\s*USER CODE (BEGIN|END)\s+(.+?)\s*\*/\s*')
HUMAN_TODO = re.compile(r'\bTODO\s*\(\s*human\s*\)', re.I)
LEAK = re.compile(
    r'(?<!\w)(?:[a-z]:[\\/]|file:[/]+|/(?:home|Users|mnt)/)|'
    r'\bco-authored-by\s*:|(?<![a-z0-9_])(?:(?:open[ -]?)?a[.]?i|chat[ -]?gpt|co[ -]?pilot|'
    r'clau(?:de)|code(?:x)|gemi(?:ni))(?![a-z0-9_])|'
    r'(?<!Cortex-)\bM[1-9]\d*(?:[-.]\d+)?\b|\bGate\s+[12]\b|(?:培训机构|课程名|课号|讲师)\s*[:：]|[\u4e00-\u9fff]{2,}(?:大学|学院)|'
    r'-{5}BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-{5}', re.I)


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT).decode('utf-8')


def paths(*args):
    return set(git(*args).rstrip('\0').split('\0')) - {''}


def generated(text):
    """Keep marker lines and all bytes outside editable regions except line endings."""
    result = []
    current = None
    for number, line in enumerate(text.replace('\r\n', '\n').splitlines(keepends=True), 1):
        m = MARK.fullmatch(line)
        if m:
            action, name = m.groups()
            if action == 'BEGIN' and current is None:
                current = name
            elif action == 'END' and current == name:
                current = None
            else:
                raise ValueError(f'unmatched marker at line {number}')
        if current is None or m:
            result.append(line)
    if current is not None:
        raise ValueError('unterminated user region')
    return ''.join(result)


def sha256_bytes(raw):
    return hashlib.sha256(raw).hexdigest()


def check_f4_cube(files, baseline_files, staged, errors):
    wt_core = {p for p in files if p.startswith(F4_CORE)}
    wt_drv = {p for p in files if p.startswith(F4_DRV)}
    head_core = {p for p in baseline_files if p.startswith(F4_CORE)}
    head_drv = {p for p in baseline_files if p.startswith(F4_DRV)}
    idx_files = paths('ls-files', '-z', '--cached')
    st_core = {p for p in idx_files if p.startswith(F4_CORE)}
    st_drv = {p for p in idx_files if p.startswith(F4_DRV)}
    has_staged_f4 = any(p.startswith((F4_CORE, F4_DRV)) for p in staged)

    if not (wt_core or wt_drv or head_core or head_drv or has_staged_f4 or F4_BASELINE.exists()):
        return

    if F4_BASELINE.exists():
        data = json.loads(F4_BASELINE.read_text(encoding='utf-8'))
        exp_core = data.get('core', {})
        exp_drv = data.get('drivers', {})
    elif head_core or head_drv:
        exp_core = {p: sha256_bytes(generated(git('show', 'HEAD:' + p)).encode('utf-8')) for p in sorted(head_core)}
        exp_drv = {
            p: sha256_bytes(subprocess.check_output(['git', 'show', 'HEAD:' + p], cwd=ROOT))
            for p in sorted(head_drv)
        }
    else:
        errors.append('[CubeMX-F4] missing f405_cubemx_baseline.json for uncommitted slave-f405 CubeMX files')
        return

    if wt_core != set(exp_core):
        errors.append('[CubeMX-F4] worktree Core file set differs from baseline')
    for name in sorted(wt_core & set(exp_core)):
        try:
            canon = generated((ROOT / name).read_text(encoding='utf-8'))
            if sha256_bytes(canon.encode('utf-8')) != exp_core[name]:
                errors.append(f'[CubeMX-F4] {name} modified outside user regions')
        except (ValueError, OSError) as exc:
            errors.append(f'[CubeMX-F4] {name} {exc}')

    if wt_drv != set(exp_drv):
        errors.append('[CubeMX-F4] worktree Drivers file set differs from baseline')
    for name in sorted(wt_drv & set(exp_drv)):
        try:
            if sha256_bytes((ROOT / name).read_bytes()) != exp_drv[name]:
                errors.append(f'[CubeMX-F4] {name} protected vendor driver changed')
        except OSError as exc:
            errors.append(f'[CubeMX-F4] {name} {exc}')

    if has_staged_f4:
        if st_core != set(exp_core):
            errors.append('[CubeMX-F4] staged Core file set differs from baseline')
        for name in sorted(st_core & set(exp_core)):
            try:
                canon = generated(git('show', ':' + name))
                if sha256_bytes(canon.encode('utf-8')) != exp_core[name]:
                    errors.append(f'[CubeMX-F4] {name} staged outside user regions')
            except (ValueError, subprocess.CalledProcessError) as exc:
                errors.append(f'[CubeMX-F4] {name} staged {exc}')
        if st_drv != set(exp_drv):
            errors.append('[CubeMX-F4] staged Drivers file set differs from baseline')
        for name in sorted(st_drv & set(exp_drv)):
            try:
                raw = subprocess.check_output(['git', 'show', ':' + name], cwd=ROOT)
                if sha256_bytes(raw) != exp_drv[name]:
                    errors.append(f'[CubeMX-F4] {name} staged vendor driver changed')
            except subprocess.CalledProcessError as exc:
                errors.append(f'[CubeMX-F4] {name} staged {exc}')


def check_cube(files, staged, errors):
    baseline_files = paths('ls-tree', '-rz', '--name-only', 'HEAD')
    baseline = {p for p in baseline_files if p.startswith(CORE)}
    current = {p for p in files if p.startswith(CORE)}
    if not baseline or baseline != current:
        errors.append('[CubeMX] generated file set differs from HEAD')
    for name in sorted(baseline & current):
        try:
            original = generated(git('show', 'HEAD:' + name))
            if generated((ROOT / name).read_text(encoding='utf-8')) != original:
                errors.append(f'[CubeMX] {name} outside user regions')
            if name in staged and generated(git('show', ':' + name)) != original:
                errors.append(f'[CubeMX] {name} staged outside user regions')
        except (ValueError, OSError) as exc:
            errors.append(f'[CubeMX] {name} {exc}')
    for area in HEAD_VENDOR:
        if (any(f.startswith(area) for f in (files - baseline_files) | staged) or
                git('diff', '--name-only', 'HEAD', '--', area)):
            errors.append(f'[vendor] protected tree changed {area}')
    check_f4_cube(files, baseline_files, staged, errors)


def check_layers(name, text, errors):
    stem = name.rsplit('.', 1)[0]
    code = re.sub(r'/\*.*?\*/|//[^\n]*', '', text.replace('\\\n', ''), flags=re.S)
    if name.startswith(PROTO) or stem in PORTABLE:
        allowed = STD | {'motion_can_proto.h', Path(stem).name + '.h'}
        if name.startswith(APP):
            allowed.add('master_cfg.h')
        elif name.startswith(F4_APP):
            allowed |= {'stepper_cfg.h', 'stepper_motion.h', 'bsp_can_f4_core.h', 'bsp_safety_f4_core.h'}
        for directive in re.findall(r'^\s*#\s*include\b([^\n]*)', code, re.M):
            inc = re.fullmatch(r'\s*[<"]([^">]+)[">]\s*', directive)
            if not inc or inc[1] not in allowed:
                errors.append(f'[layer] {name} forbidden include {directive.strip()}')
        if re.search(
            r'\b(?:HAL_|LL_|__HAL_|FDCAN\d|hfdcan|CAN\d|hcan|TIM\d|htim|DWT|NVIC_|__disable_irq|'
            r'stm32g0\w*|stm32f4\w*|FreeRTOS|[vx]Task|osThread|osKernel|taskENTER_|portYIELD)',
            code,
        ):
            errors.append(f'[layer] {name} platform dependency')
    if name.startswith(APP) and re.search(r'\b(?:stm32g0\w*|HAL_\w+|hfdcan\w*|FDCAN\d|fdcan\.h)\b', code, re.I):
        errors.append(f'[layer] {name} direct peripheral access')
    if name.startswith(F4_APP) and re.search(r'\b(?:stm32f4\w*|HAL_\w+|hcan\w*|htim\w*|CAN\d|TIM\d|can\.h|tim\.h)\b', code, re.I):
        errors.append(f'[layer] {name} direct peripheral access')
    if name.startswith(BSP):
        if re.search(r'\b(?:hub_master|master_tasks|master_cfg)\.h\b|\bHAL_FDCAN_GetTxFifoFreeLevel\b', code):
            errors.append(f'[layer] {name} application dependency or FIFO-only capacity check')
        if name.endswith('.h') and re.search(r'\b(?:HAL_StatusTypeDef|\w+_HandleTypeDef|stm32g0\w*)\b', code):
            errors.append(f'[layer] {name} exposed device types')
    if name.startswith(F4_BSP):
        if re.search(r'\b(?:stepper_cfg|stepper_motion|slave_stepper|slave_app)\.h\b', code):
            errors.append(f'[layer] {name} forbidden application dependency')
        if name.endswith('.h') and re.search(r'\b(?:HAL_StatusTypeDef|\w+_HandleTypeDef|stm32f4\w*)\b', code):
            errors.append(f'[layer] {name} exposed device types')


def check_text(name, text, private, errors):
    is_c_source = name.endswith(('.c', '.h'))
    for n, line in enumerate(text.splitlines(), 1):
        if LEAK.search(line) or any(s in line.casefold() for s in private):
            errors.append(f'[hygiene] {name}:{n} private reference')
        if is_c_source and HUMAN_TODO.search(line):
            errors.append(f'[todo-human] {name}:{n} unresolved hand-written marker')
    if name.startswith((APP, BSP, F4_APP, F4_BSP, PROTO)) and is_c_source:
        check_layers(name, text, errors)


def check_headers(files):
    gcc = shutil.which('gcc')
    if not gcc:
        raise RuntimeError('gcc is required for self-contained header checks')
    headers = sorted(
        n for n in files
        if n.endswith('.h') and (n.startswith(PROTO) or n.rsplit('.', 1)[0] in PORTABLE)
    )
    inc_flags = ['-I' + PROTO, '-I' + APP, '-I' + BSP, '-I' + F4_APP, '-I' + F4_BSP]
    for std in ('c99', 'c11'):
        for hdr in headers:
            src = f'#include "{Path(hdr).name}"\nint header_self_contained_ok;\n'
            subprocess.run(
                [gcc, f'-std={std}', '-pedantic', '-Wall', '-Wextra', '-Werror',
                 *inc_flags, '-fsyntax-only', '-x', 'c', '-'],
                input=src, text=True, cwd=ROOT, check=True,
            )
    print(f'[PASS] C99/C11 self-contained headers ({len(headers)} headers)', flush=True)


def cppcheck(files):
    exe = shutil.which('cppcheck')
    if not exe:
        raise RuntimeError('cppcheck is required')
    sources = sorted(
        n for n in files
        if n.startswith((APP, BSP, F4_APP, F4_BSP, PROTO, 'tests/')) and n.endswith('.c')
    )
    required = {
        APP + 'hub_master.c',
        BSP + 'bsp_can_g0_core.c',
        F4_APP + 'stepper_motion.c',
        F4_APP + 'slave_stepper.c',
        F4_BSP + 'bsp_safety_f4_core.c',
        F4_BSP + 'bsp_can_f4_core.c',
        PROTO + 'motion_can_proto.c',
    }
    if not required.issubset(sources):
        raise RuntimeError('missing portable sources in analysis set')
    subprocess.run([exe, '--version'], check=True)
    subprocess.run([exe, '--std=c11', '--error-exitcode=1', '--enable=warning,performance,portability',
                    '-I' + APP, '-I' + BSP, '-I' + PROTO,
                    '-I' + F4_APP, '-I' + F4_BSP, *sources], cwd=ROOT, check=True)
    print(f'[PASS] cppcheck ({len(sources)} translation units)')


def main():
    errors = []
    files = paths('ls-files', '-z', '--cached', '--others', '--exclude-standard')
    staged = paths('diff', '--cached', '--name-only', '-z')
    check_cube(files, staged, errors)
    # The local build entry point may be excluded from the index.
    files.add('tools/build_keil.ps1')
    rules = ROOT / '.local_leak_patterns.txt'
    private = [s.strip().casefold() for s in rules.read_text(encoding='utf-8-sig').splitlines()
               if s.strip() and not s.lstrip().startswith('#')] if rules.exists() else []
    for name in sorted(files):
        p = ROOT / name
        if (name.startswith(('openspec/', 'tests/build/', 'datasheets/')) or
                name.startswith('.') and '/' in name and LEAK.search(name.split('/')[0]) or
                p.name in {'AGENTS.md', '.local_leak_patterns.txt', '.env', 'f405_cubemx_baseline.json'} or LEAK.search(p.name) or
                p.suffix.lower() in {'.o', '.d', '.crf', '.exe', '.axf', '.bin', '.hex', '.map', '.log', '.pyc',
                                     '.lst', '.dep', '.lnp', '.htm', '.iex', '.uvoptx'}):
            errors.append(f'[hygiene] forbidden artifact {name}')
        if name.startswith(VENDOR) or p.suffix.lower() not in {'.c', '.h', '.s', '.py', '.ps1', '.md', '.txt', '.ioc', '.uvprojx'}:
            continue
        if p.is_file():
            check_text(name, p.read_text(encoding='utf-8-sig'), private, errors)
        if name in staged:
            check_text(name, git('show', ':' + name), private, errors)
    if errors:
        print('\n'.join(errors), file=sys.stderr)
        return 1
    print('[PASS] layers, hygiene, CubeMX protected regions and vendor files', flush=True)
    check_headers(files)
    cppcheck(files)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(f'[FAIL] {exc}')
