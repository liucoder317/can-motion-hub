"""Mutate isolated inputs. Never edit the repository index or linked images."""
from pathlib import Path
import json
import re
import sys
import tempfile
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import check_repo as check


def cube_tests():
    core = check.F4_CORE + 'Src/example.c'
    driver = check.F4_DRV + 'example.h'
    source = 'int sample;\n/* USER CODE BEGIN A */\n/* USER CODE END A */\n'
    original = {core: source.encode(), driver: b'int vendor;\n'}
    expected = {'core': {core: check.sha256_bytes(original[core])},
                'drivers': {driver: check.sha256_bytes(original[driver])}}
    cases = 0
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        baseline = root / 'baseline.json'
        baseline.write_text(json.dumps(expected), encoding='utf8')
        for work, index, ok in [
            (original, original, True), ({}, original, False), (original, {}, False), ({}, {}, False),
            ({core: original[core]}, original, False), (original, {driver: original[driver]}, False),
            ({**original, core: b'int changed;'}, original, False),
            (original, {**original, core: b'int changed;'}, False),
            ({**original, driver: b'int changed;'}, original, False),
            (original, {**original, driver: b'int changed;'}, False),
            ({**original, driver + '.new': b''}, original, False),
            (original, {**original, core + '.new': b''}, False),
            ({**original, core: source.replace('/* USER CODE END', 'int allowed;\n/* USER CODE END').encode()}, original, True),
        ]:
            for name in work:
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(work[name])
            errors = []
            with patch.object(check, 'ROOT', root), patch.object(check, 'F4_BASELINE', baseline), \
                 patch.object(check, 'paths', return_value=set(index)), \
                 patch.object(check, 'git', side_effect=lambda *args: index[args[-1][1:]].decode()), \
                 patch.object(check.subprocess, 'check_output', side_effect=lambda args, **kw: index[args[-1][1:]]):
                check.check_f4_cube(set(original), set(original), set(original) ^ set(index), errors)
            assert bool(errors) != ok, (work, index, errors)
            for name in work:
                (root / name).unlink()
            cases += 1
    print(f'[PASS] generated tree worktree/index cases={cases}')


def link_tests():
    board = 'slave-f405'
    docs = check.read_link(board)
    def audit(inputs):
        sizes, actual = check.partitions(board, inputs, 1, 1)
        check.audit_irq(inputs)
        check.stack_budget(inputs['htm'], actual)
        return sizes
    audit(docs)
    cases = 0
    def reject(key, pattern, replacement):
        nonlocal cases
        mutated, n = re.subn(pattern, replacement, docs[key], count=1, flags=re.M)
        assert n and mutated != docs[key], pattern
        try:
            audit({**docs, key: mutated})
        except ValueError:
            cases += 1
            return
        raise AssertionError('audit accepted ' + pattern)
    for region, bad in [('LR_IROM1', '0x00100001'), ('ER_IROM1', '0x00100001'),
                        ('RW_IRAM1', '0x00020001'), ('RW_IRAM2', '0x00000004')]:
        reject('map', rf'(Region {region} .*?Size: )0x\w+', r'\g<1>' + bad)
    reject('map', r'RW_IRAM1 \(Exec base: 0x20000000', 'RW_IRAM1 (Exec base: 0x10000000')
    reject('map', r'Execution Region RW_IRAM1', 'Execution Region UNRECOGNIZED')
    reject('map', r'^(\s*STACK\s+0x\w+\s+Section\s+)\d+', r'\g<1>4095')
    reject('map', r'^(\s*__initial_sp\s+)0x\w+', r'\g<1>0x20000008')
    reject('asm', r'^Stack_Size\s+EQU\s+0x\w+', 'Stack_Size EQU 0x800')
    for irq, file in [('CAN1_RX0', 'can.c'), ('CAN1_SCE', 'can.c'), ('EXTI15_10', 'gpio.c'), ('TIM5', 'tim.c')]:
        reject(file, rf'SetPriority\({irq}_IRQn, \d', f'SetPriority({irq}_IRQn, 3')
        reject(file, rf'EnableIRQ\({irq}_IRQn', f'DisableIRQ({irq}_IRQn')
        reject('asm', rf'DCD\s+{irq}_IRQHandler', 'DCD Default_Handler')
    reject('main.c', 'SlaveApp_Run\\(\\);', 'HAL_NVIC_EnableIRQ(USART1_IRQn); SlaveApp_Run();')
    reject('main.c', 'HAL_Init\\(\\);', 'HAL_InitTick(0);')
    reject('main.c', 'SlaveApp_Run\\(\\);', 'NVIC->IP[10] = 0; SlaveApp_Run();')
    reject('stm32f4xx_hal_conf.h', r'TICK_INT_PRIORITY\s+3U', 'TICK_INT_PRIORITY 0U')
    reject('stm32f4xx_hal.c', 'HAL_NVIC_SetPriorityGrouping\\(NVIC_PRIORITYGROUP_4', 'HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_2')
    reject('stm32f4xx_hal.c', 'HAL_InitTick\\(TICK_INT_PRIORITY\\);', 'HAL_InitTick(0U);')
    reject('stm32f4xx_hal.c', 'HAL_NVIC_SetPriority\\(SysTick_IRQn, TickPriority', 'HAL_NVIC_SetPriority(SysTick_IRQn, 2U')
    reject('stm32f4xx_hal.c', 'uwTickPrio = TickPriority;', 'uwTickPrio = 0U;')
    reject('stm32f4xx_hal_rcc.c', 'HAL_InitTick\\(uwTickPrio\\);', 'HAL_InitTick(0U);')
    for name in ['HAL_InitTick', 'HAL_RCC_ClockConfig', 'SysTick_Handler', 'HAL_IncTick']:
        reject('map', rf'^(\s*{name}\s+0x\w+\s+Thumb Code\s+\d+\s+)\w+\.o', r'\1other.o')
    reject('map', r'\(i.HAL_RCC_ClockConfig\) refers to stm32f4xx_hal.o\(i.HAL_InitTick\)', '(removed)')
    for name in ['main', 'SysTick_Handler', 'HAL_IncTick', 'submit'] + [i + '_IRQHandler' for i in check.IRQ]:
        reject('htm', rf'(</a>{name}</STRONG> .*?Stack size )\d+', r'\1Unknown')
        reject('htm', rf'</a>{name}</STRONG>', '</a>missing</STRONG>')
    reject('htm', r'(</a>main</STRONG> .*\n.*?Max Depth = )\d+', r'\g<1>4096')
    reject('htm', r'(</a>TIM5_IRQHandler</STRONG> .*\n.*?Max Depth = )\d+', r'\1Unknown')
    reject('htm', r'>submit</a> from bsp_can_f4.o', '>unknown</a> from bsp_can_f4.o')
    print(f'[PASS] rejected {cases} partition, vector, tick and stack mutations')


if __name__ == '__main__':
    if '--keil' in sys.argv:
        link_tests()
    else:
        cube_tests()
