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
    wt = {p.relative_to(ROOT).as_posix() for area in (F4_CORE, F4_DRV)
          for p in (ROOT / area).rglob('*') if p.is_file()}
    wt_core = {p for p in wt if p.startswith(F4_CORE)}
    wt_drv = {p for p in wt if p.startswith(F4_DRV)}
    head_core = {p for p in baseline_files if p.startswith(F4_CORE)}
    head_drv = {p for p in baseline_files if p.startswith(F4_DRV)}
    idx_files = paths('ls-files', '-z', '--cached')
    st_core = {p for p in idx_files if p.startswith(F4_CORE)}
    st_drv = {p for p in idx_files if p.startswith(F4_DRV)}
    has_staged_f4 = any(p.startswith((F4_CORE, F4_DRV)) for p in staged)

    if not (wt_core or wt_drv or head_core or head_drv or st_core or st_drv or has_staged_f4 or F4_BASELINE.exists()):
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

    if not exp_core or not exp_drv:
        errors.append('[CubeMX-F4] empty baseline')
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

    if st_core or st_drv or head_core or head_drv or has_staged_f4 or F4_BASELINE.exists():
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
        if n.endswith('.h') and n.startswith((PROTO, APP, BSP, F4_APP, F4_BSP))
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


def cppcheck(files, prefixes=None):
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
        F4_APP + 'slave_stepper.c', F4_APP + 'slave_app.c',
        F4_BSP + 'bsp_stepper_hw.c', F4_BSP + 'bsp_can_f4.c', F4_BSP + 'bsp_uart_f4.c',
        F4_BSP + 'bsp_safety_f4_core.c',
        F4_BSP + 'bsp_can_f4_core.c',
        PROTO + 'motion_can_proto.c',
    }
    if prefixes:
        required = {name for name in required if name.startswith(prefixes)}
    if not sources or not required.issubset(sources):
        raise RuntimeError('missing portable sources in analysis set')
    subprocess.run([exe, '--version'], check=True)
    subprocess.run([exe, '--std=c11', '--error-exitcode=1', '--enable=warning,performance,portability',
                    '-I' + APP, '-I' + BSP, '-I' + PROTO,
                    '-I' + F4_APP, '-I' + F4_BSP, *sources], cwd=ROOT, check=True)
    print(f'[PASS] cppcheck ({len(sources)} translation units)')


def require(ok, label):
    if not ok:
        raise ValueError(label)


def one(pattern, text):
    found = list(re.finditer(pattern, text, re.M))
    require(len(found) == 1, 'missing or ambiguous ' + pattern)
    return found[0]


def read_link(board):
    directory = ROOT / board / 'MDK-ARM'
    stem = directory / board / board
    startup = 'startup_stm32f405xx' if board == 'slave-f405' else 'startup_stm32g0b1xx'
    docs = {'map': stem.with_suffix('.map'), 'htm': stem.with_suffix('.htm'),
            'asm': directory / (startup + '.s')}
    if board == 'slave-f405':
        for area in ('Core', 'Bsp', 'App', 'Drivers/STM32F4xx_HAL_Driver/Src'):
            for path in (ROOT / board / area).rglob('*'):
                if path.suffix in ('.c', '.h'):
                    docs[path.name] = path
    return {k: v.read_text(encoding='utf-8', errors='replace') for k, v in docs.items()}


def partitions(board, docs, flash, ram):
    f4 = board == 'slave-f405'
    rom_limit, ram_limit = (1024*1024, 128*1024) if f4 else (128*1024, 144*1024)
    link = docs['map']
    regions = [line.strip() for line in link.splitlines() if re.match(r'\s*(Load|Execution) Region ', line)]
    sizes = {}
    for line in regions:
        match = one(r'^(?:Load|Execution) Region (\w+) \((?:Exec base|Base): (0x\w+), (?:Load base: 0x\w+, )?Size: (0x\w+), Max: (0x\w+),', line)
        name = match[1]
        base, size, cap = (int(match[i], 16) for i in range(2, 5))
        require(name not in sizes and size <= cap, 'duplicate or overflowing ' + name)
        if name in ('LR_IROM1', 'ER_IROM1'):
            require(base == 0x08000000 and cap <= rom_limit and size > 0, 'flash partition')
        elif name == 'RW_IRAM1':
            require(base == 0x20000000 and cap <= ram_limit and size > 0, 'ordinary SRAM')
        else:
            require(f4 and name == 'RW_IRAM2' and size == 0, 'unexpected memory region ' + name)
        sizes[name] = size
    require({'LR_IROM1', 'ER_IROM1', 'RW_IRAM1'} <= sizes.keys(), 'incomplete memory map')
    require(0 < flash <= rom_limit and 0 < ram <= ram_limit, 'program size')
    require(sizes['LR_IROM1'] >= sizes['ER_IROM1'] and sizes['LR_IROM1'] >= flash and
            sizes['RW_IRAM1'] >= ram, 'map smaller than linked image')
    startup = 'startup_stm32f405xx' if f4 else 'startup_stm32g0b1xx'
    reserved = int(one(r'^Stack_Size\s+EQU\s+(0x\w+)', docs['asm'])[1], 16)
    stack = one(r'^\s*STACK\s+(0x\w+)\s+Section\s+(\d+)\s+' + startup + r'\.o\(STACK\)', link)
    top = one(r'^\s*__initial_sp\s+(0x\w+)\s+Data\s+0\s+' + startup + r'\.o\(STACK\)', link)
    bottom, actual = int(stack[1], 16), int(stack[2])
    require(actual == reserved and (f4 or actual == 2048) and actual > 0 and bottom % 8 == 0 and
            0x20000000 <= bottom and bottom + actual == int(top[1], 16) <= 0x20000000 + sizes['RW_IRAM1'],
            'linked stack mismatch')
    return sizes, actual


IRQ = {'CAN1_RX0': 0, 'CAN1_SCE': 1, 'EXTI15_10': 1, 'TIM5': 2}


def audit_irq(docs):
    code = {name: re.sub(r'/\*.*?\*/|//[^\n]*', '', text, flags=re.S)
            for name, text in docs.items() if name.endswith(('.c', '.h'))}
    user = '\n'.join(v for k, v in code.items() if not k.startswith('stm32f4xx_hal_') or k.endswith('_msp.c'))
    one(r'^\s*#define\s+TICK_INT_PRIORITY\s+3U\s*$', code['stm32f4xx_hal_conf.h'])
    require(len(re.findall(r'#\s*(?:define|undef)\s+TICK_INT_PRIORITY\b', '\n'.join(code.values()))) == 1, 'tick override')
    compact = re.sub(r'\s+', '', user)
    for api, expected in [('EnableIRQ', [n + '_IRQn' for n in IRQ]),
                          ('SetPriority', [n + '_IRQn,' + str(p) + ',0' for n, p in IRQ.items()] + ['SysTick_IRQn,TickPriority,0U']),
                          ('SetPriorityGrouping', ['NVIC_PRIORITYGROUP_4'])]:
        calls = re.findall(r'(?:HAL_)?NVIC_' + api + r'\(([^;]*?)\)', compact)
        require(sorted(calls) == sorted(expected), api + ' mismatch ' + str(calls))
    require(not re.search(r'(?:SCB->(?:AIRCR|SHP)|NVIC->(?:IP|ISER)|SysTick->|HAL_SetTickFreq\()',
                          re.sub(r'\s+', '', '\n'.join(v for k, v in code.items() if not k.startswith('stm32f4xx_hal')))),
            'direct priority or timer override')
    def sequence(name, parts):
        src = re.sub(r'\s+', '', code[name])
        pos = -1
        for token in parts:
            pos = src.find(token, pos + 1)
            require(pos >= 0, 'missing or reordered ' + token)
    for irq in IRQ:
        sequence({'CAN1_RX0': 'can.c', 'CAN1_SCE': 'can.c', 'EXTI15_10': 'gpio.c', 'TIM5': 'tim.c'}[irq],
                 ['HAL_NVIC_SetPriority(' + irq + '_IRQn,', 'HAL_NVIC_EnableIRQ(' + irq + '_IRQn);'])
    sequence('main.c', ['HAL_Init();', 'SystemClock_Config();', 'MX_GPIO_Init();', 'MX_CAN1_Init();',
                        'MX_IWDG_Init();', 'MX_TIM1_Init();', 'MX_TIM5_Init();', 'SlaveApp_Init()', 'SlaveApp_Run();'])
    sequence('stm32f4xx_hal.c', ['HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);',
             'HAL_InitTick(TICK_INT_PRIORITY);', 'HAL_InitTick(uint32_tTickPriority)', 'HAL_SYSTICK_Config(',
             'HAL_NVIC_SetPriority(SysTick_IRQn,TickPriority,0U);', 'uwTickPrio=TickPriority;'])
    sequence('stm32f4xx_hal_rcc.c', ['HAL_RCC_ClockConfig(', 'SystemCoreClock=', 'HAL_InitTick(uwTickPrio);'])
    require(not re.search(r'(?<!HAL_)\b(?:__)?NVIC_(?:SetPriority(?:Grouping)?|EnableIRQ)\s*\(|\bSysTick_Config\s*\(', user),
            'priority or vector bypass')
    require(compact.count('HAL_InitTick(') == 3 and compact.count('HAL_SYSTICK_Config(') == 1 and
            compact.count('HAL_RCC_ClockConfig(') == 1 and compact.count('uwTickPrio=') == 2, 'unexpected timebase write')
    link = docs['map']
    handlers = [n + '_IRQHandler' for n in IRQ] + ['SysTick_Handler']
    targets = dict.fromkeys(handlers, 'stm32f4xx_it')
    targets.update(HAL_InitTick='stm32f4xx_hal', HAL_Init='stm32f4xx_hal',
                   HAL_RCC_ClockConfig='stm32f4xx_hal_rcc', HAL_IncTick='stm32f4xx_hal')
    for sym, obj in targets.items():
        one(r'^\s*' + sym + r'\s+0x\w+\s+Thumb Code\s+[1-9]\d*\s+' + obj + r'\.o\(i\.' + sym + r'\)', link)
    enabled = re.findall(r'^\s*(\w+_IRQHandler)\s+0x\w+\s+Thumb Code\s+[1-9]\d*\s+', link, re.M)
    require(sorted(enabled) == sorted(handlers[:-1]), 'unexpected linked interrupt')
    edges = [('main', 'HAL_Init'), ('main', 'SystemClock_Config'), ('SystemClock_Config', 'HAL_RCC_ClockConfig'),
             ('HAL_Init', 'HAL_NVIC_SetPriorityGrouping'), ('HAL_Init', 'HAL_InitTick'),
             ('HAL_RCC_ClockConfig', 'HAL_InitTick'), ('HAL_InitTick', 'HAL_SYSTICK_Config'),
             ('HAL_InitTick', 'HAL_NVIC_SetPriority'), ('SysTick_Handler', 'HAL_IncTick'),
             ('CAN1_RX0_IRQHandler', 'CanF4_RxIrq'), ('CAN1_SCE_IRQHandler', 'CanF4_ErrorIrq'),
             ('EXTI15_10_IRQHandler', 'StepperHw_Exti'), ('TIM5_IRQHandler', 'StepperHw_Irq')]
    for caller, callee in edges:
        one(r'\(i\.' + caller + r'\) refers to \w+\.o\(i\.' + callee + r'\) for ' + callee + r'\s*$', link)
    for handler in handlers:
        one(r'^\s*DCD\s+' + handler + r'\b', docs['asm'])


def stack_budget(html, actual):
    # The linker omits Max Depth for zero-stack leaves and zero-cost tail calls.
    blocks = re.split(r'<P><STRONG><a name="[^"]+"></a>', html)[1:]
    def depth(name):
        matches = [b for b in blocks if b.startswith(name + '</STRONG>')]
        require(len(matches) == 1, 'missing or duplicate stack node ' + name)
        block = matches[0]
        require('unknown' not in block.lower(), 'unknown depth ' + name)
        own = int(one(r'Stack size (\d+) bytes', block)[1])
        if 'Max Depth' in block:
            value = int(one(r'Max Depth = (\d+)<LI>', block)[1])
            require(value >= own, 'invalid depth ' + name)
            return value
        require(not own, 'missing depth ' + name)
        if '[Calls]' in block:
            require(name == 'SysTick_Handler' and 'HAL_IncTick' in block and block.count('[Calls]') == 1,
                    'unresolved tail call ' + name)
            return depth('HAL_IncTick')
        return 0
    # One level of indirect calls through the immutable CAN port. Include the
    # deepest possible callback even if the longest main path does not call it.
    callbacks = re.findall(r'>(\w+)</a> from bsp_can_f4.o\(i\.\w+\) referenced from bsp_can_f4.o\(\.constdata\)', html)
    require(sorted(callbacks) == sorted('sample clear_done submit abort_all pending discard stop deinit reset init filter start notify bus_off flush'.split()), 'unbounded CAN callback set')
    indirect = max(depth(n) for n in callbacks)
    levels = [depth('SysTick_Handler'), depth('TIM5_IRQHandler'),
              max(depth('EXTI15_10_IRQHandler'), depth('CAN1_SCE_IRQHandler')), depth('CAN1_RX0_IRQHandler')]
    # Extended exception frame plus possible alignment word on each entry.
    worst = depth('main') + indirect + sum(levels) + 4 * (104 + 4)
    require(worst <= actual * 3 // 5, 'nested stack exceeds 60 percent')
    return worst, levels, indirect


def audit_link(board, flash, ram):
    require(board in ('master-g0b1', 'slave-f405'), 'unknown board')
    docs = read_link(board)
    sizes, actual = partitions(board, docs, flash, ram)
    print(f'[MAP] {board} {sizes} MSP_actual={actual}')
    if board == 'slave-f405':
        audit_irq(docs)
        worst, levels, indirect = stack_budget(docs['htm'], actual)
        print(f'[IRQ] {IRQ} SysTick=3 group=4 HAL_InitTick and clock reconfiguration verified')
        print(f'[STACK] levels={levels} callback={indirect} S_worst={worst} limit={actual*3//5}')


def main():
    if len(sys.argv) == 5 and sys.argv[1] == '--keil':
        audit_link(sys.argv[2], int(sys.argv[3]), int(sys.argv[4]))
        return 0
    modules = {
        'master': (APP, BSP, PROTO),
        'slave': (F4_APP, F4_BSP, PROTO),
        'can': (PROTO, BSP + 'bsp_can_', F4_BSP + 'bsp_can_'),
    }
    prefixes = None
    if len(sys.argv) > 1:
        if len(sys.argv) != 3 or sys.argv[1] != '--module' or sys.argv[2] not in modules:
            raise ValueError('expected --module master|slave|can or --keil BOARD FLASH RAM')
        prefixes = modules[sys.argv[2]]
    errors = []
    files = paths('ls-files', '-z', '--cached', '--others', '--exclude-standard')
    staged = paths('diff', '--cached', '--name-only', '-z')
    if prefixes:
        files = {name for name in files if name.startswith(prefixes)}
    else:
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
    if prefixes:
        print(f'[PARTIAL] {sys.argv[2]}: module layers and text checks only; no CubeMX audit', flush=True)
    else:
        print('[PASS] layers, hygiene, CubeMX protected regions and vendor files', flush=True)
    check_headers(files)
    cppcheck(files, prefixes)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(f'[FAIL] {exc}')
