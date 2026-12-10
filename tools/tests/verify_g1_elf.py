#!/usr/bin/env python3
"""Verify the linked G1 infrastructure and optional G2 integration offline."""
import argparse
import json
from pathlib import Path
import re
import shlex
import struct
import subprocess
import tempfile


def run(*args):
    return subprocess.check_output(args, text=True)


def verify(build):
    elf = build / 'dog_wj.elf'
    sym = {}
    for line in run('arm-none-eabi-nm', '-S', '-P', '--defined-only', elf).splitlines():
        name, kind, address, *size = line.split()
        sym[name] = int(address, 16), int(size[0], 16) if size else 0, kind
    assert not run('arm-none-eabi-nm', '-u', elf).strip(), 'undefined symbols'
    addr = {key: values[0] for key, values in sym.items()}

    commands = json.loads((build/'compile_commands.json').read_text())
    for compile in commands:
        flags = shlex.split(compile['command'])
        assert all(flag in flags for flag in ('-DSTM32H723xx', '-DHSE_VALUE=24000000UL',
                                              '-mcpu=cortex-m7', '-mfloat-abi=hard', '-mfpu=fpv5-d16'))
    source_names = {Path(entry['file']).name for entry in commands}
    g2 = 'rs485.c' in source_names
    g3 = 'bmi088.c' in source_names
    g4 = 'usb_ecm.c' in source_names
    assert {'context_gcc.S', 'cpuport.c', 'telemetry_generated.c', 'reset.s'} <= source_names
    link = next(line for line in run('ninja', '-C', build, '-t', 'commands').splitlines()
                if ' -o dog_wj.elf' in line)
    assert link.count(',-T,') == 1 and 'USER/Linker/stm32h723_s01.ld' in link
    assert 'STM32H723XG_FLASH.ld' not in link

    abi = run('arm-none-eabi-readelf', '-hA', elf)
    assert all(tag in abi for tag in ('v7E-M', 'Thumb-2', 'FPv5/FP-D16', 'VFP registers'))
    sections = run('arm-none-eabi-readelf', '-SW', elf)
    assert re.search(r'\.rtt_buffer\s+NOBITS\s+.*\s32\s*$', sections, re.M)
    map_file = (build/'dog_wj.map').read_text()
    memory = {'FLASH': (0x08000000, 0x100000), 'ITCM': (0, 0x10000),
              'DTCM': (0x20000000, 0x20000), 'AXI': (0x24000000, 0x50000),
              'D2': (0x30000000, 0x8000), 'D3': (0x38000000, 0x4000)}
    for name, (start, size) in memory.items():
        assert re.search(rf'^{name}\s+0x{start:08x}\s+0x{size:08x}\b', map_file, re.M), name

    assert addr['_estack'] == 0x20020000 and addr['__stack_limit__'] == 0x2001fc00
    assert addr['_sdata'] == 0x24000000 and addr['__heap_end__'] == 0x24050000
    assert addr['_sdata'] <= addr['_edata'] <= addr['_sbss'] <= addr['_ebss'] <= addr['__heap_start__']
    assert 0x08000000 <= addr['_sidata'] < 0x08100000
    assert addr['__dtcm_bss_start__'] == 0x20000000 and addr['__dtcm_bss_end__'] <= addr['__stack_limit__']
    assert 0x30000000 <= addr['__dma_buffer_start__'] <= addr['__dma_buffer_end__']
    assert addr['__dma_buffer_end__'] <= addr['__rtt_buffer_start__'] < addr['__rtt_buffer_end__'] <= 0x30008000
    for boundary in ('__dma_buffer_start__', '__dma_buffer_end__', '__rtt_buffer_start__', '__rtt_buffer_end__'):
        assert addr[boundary] % 32 == 0
    rtt_objects = ('_SEGGER_RTT', '_acUpBuffer', '_acDownBuffer')
    for name, size in zip(rtt_objects, (72, 8192, 16)):
        assert addr[name] % 32 == 0 and sym[name][1] == size
        assert addr['__rtt_buffer_start__'] <= addr[name] < addr[name] + size <= addr['__rtt_buffer_end__']
    spans = sorted((addr[name], addr[name] + sym[name][1]) for name in rtt_objects)
    assert all(a[1] <= b[0] for a, b in zip(spans, spans[1:]))

    selftest = any('-DG1_SELF_TEST' in c['command'] for c in commands)
    group_count = len(json.loads((build/'telemetry/schema.json').read_text())['groups'])
    counters_end = ((21 * group_count + 3) // 4) * 4
    system_size = (((counters_end + 12 + 7) // 8) + 2) * 8
    resources = [('o01_stack', 2560 if g2 else 1536, 'AXI'), ('rt_thread_stack', 384, 'AXI'),
                 ('telemetry_system', system_size, 'DTCM')]
    if g4:
        resources.append(('ecm_stack', 4096, 'AXI'))
        assert {'dcd_dwc2.c', 'usbd.c', 'ecm_rndis_device.c', 'network_transport.c',
                'mcu_udp.c', 'app_network.c'} <= source_names
        assert not any('pcd' in name.lower() for name in source_names)
        assert all(name in sym for name in ('OTG_HS_IRQHandler', 'ecm_thread', 'app_network_thread',
                                             'usb_ops', 'network_ops', 'transport_ops',
                                             'tud_ecm_xmit_checked', 'dcd_init', 'lwip_init'))
        assert 0x08000000 <= addr['OTG_HS_IRQHandler'] < 0x08100000
    if g2:
        resources.extend([('g2ctrl_stack', 3072, 'DTCM'), ('g2bus_stack', 2048, 'DTCM')])
        assert re.search(r'\.dma_buffer\s+NOBITS\s+.*\s32\s*$', sections, re.M)
        assert addr['buffers'] % 32 == 0 and sym['buffers'][1] == 4 * 32
        assert addr['__dma_buffer_start__'] <= addr['buffers'] < addr['buffers'] + 128 <= addr['__dma_buffer_end__']
        g2_selftest = any('-DG2_SELF_TEST' in c['command'] for c in commands)
        assert ('g2_probe' in sym) == g2_selftest and ('g2_test_poll' in sym) == g2_selftest
        assert all(name in sym for name in ('app_motor_control_thread', 'app_motor_bus_thread',
                                            'im6014_take', 'pd_torque'))
        assert ('im6014_encode_limited' if g3 else 'im6014_encode') in sym
    if g3:
        resources.extend([('g3rc_stack', 1536, 'DTCM'), ('g3imu_stack', 3072, 'DTCM')])
        dma = [('buffers',128), ('bmi088_tx',32), ('bmi088_rx',32), ('sbus_dma',128)]
        ends=[]
        for name,size in dma:
            assert addr[name] % 32 == 0 and sym[name][1] == size
            assert addr['__dma_buffer_start__'] <= addr[name] < addr[name]+size <= addr['__dma_buffer_end__']
            ends.append((addr[name],addr[name]+size))
        ends.sort()
        assert all(lo[1] <= hi[0] for lo,hi in zip(ends,ends[1:]))
        self_g3 = any('-DG3_SELF_TEST' in c['command'] for c in commands)
        assert ('g3_self_test_result' in sym) == self_g3
        assert all(name in sym for name in ('eskf_accel','eskf_predict','bmi088_poll','sbus_uart_read',
                                            'app_attitude_thread','app_remote_thread','im6014_encode_limited'))
    if selftest:
        resources.append(('g1probe_stack', 1024, 'DTCM'))
    assert ('g1probe_thread' in sym) == selftest and ('app_probe_thread' in sym) == selftest
    for name, size, region in resources:
        origin, capacity = memory[region]
        assert addr[name] % 8 == 0 and origin <= addr[name] <= origin + capacity - size
        assert sym[name][1] == size
    assert 'rt_thread_create' not in sym and 'rt_malloc' not in sym and 'rt_thread_control' not in sym
    assert all(name in sym for name in ('app_threads_register', 'app_threads_start', 'app_init_start', 'o01_thread', 'app_observer_thread',
                                         'rt_thread_init', 'rt_system_scheduler_start', 'rt_tick_increase',
                                         'telemetry_snapshot', 'telemetry_encode', 'rt_thread_idle_init'))
    assert ('rtt_transport_read' in sym) == selftest
    if any('-DS01_SELF_TEST' in c['command'] for c in commands):
        assert all(name in sym for name in ('s01_test_run', 's01_result', 'SystemCoreClockUpdate', '_sbrk'))
        for name, expected in (('itcm_word', 0), ('sram2_word', 0x30007fe0), ('sram4_word', 0x38000000)):
            assert addr[name] == expected

    with tempfile.TemporaryDirectory() as temp:
        vector = Path(temp) / 'vector.bin'
        run('arm-none-eabi-objcopy', '-O', 'binary', '-j', '.isr_vector', elf, vector)
        contents = vector.read_bytes()
    assert struct.unpack_from('<I', contents)[0] == addr['_estack']
    vectors = [(1, 'Reset_Handler'), (3, 'HardFault_Handler'), (11, 'SVC_Handler'),
               (14, 'PendSV_Handler'), (15, 'SysTick_Handler')]
    if g2:
        vectors += [(27 + i, f'DMA1_Stream{i}_IRQHandler') for i in range(4)]
        vectors += [(54, 'USART2_IRQHandler'), (55, 'USART3_IRQHandler')]
    if g3:
        vectors += [(31,'DMA1_Stream4_IRQHandler'), (52,'SPI2_IRQHandler'), (56,'EXTI15_10_IRQHandler'),
                    (69,'UART5_IRQHandler'), (75,'DMA2_Stream3_IRQHandler'), (76,'DMA2_Stream4_IRQHandler')]
    for index, name in vectors:
        assert sym[name][2] == 'T' and struct.unpack_from('<I', contents, index * 4)[0] == addr[name] | 1
    assert 'context_gcc.S.obj' in map_file

    disassembly = run('arm-none-eabi-objdump', '-d', elf)

    def asm(name):
        # The Nano assembler declares global functions without .size.
        start = disassembly.index(f'<{name}>:')
        return disassembly[start:disassembly.find('\n\n', start)]

    reset = asm('Reset_Handler')
    order = [reset.index(word) for word in ('#8192', '[r0], #4', '<SystemInit>', '<bsp_system_early_init>',
                                            'strd', '<__libc_init_array>', '<main>')]
    assert order == sorted(order)
    systick = asm('SysTick_Handler')
    assert systick.index('HAL_IncTick') < systick.index('bsp_rtos_tick')
    exceptions = run('arm-none-eabi-objdump', '-d', '--start-address=' + hex(addr['PendSV_Handler']),
                     '--stop-address=' + hex(addr['rt_hw_context_switch_to']), elf).lower()
    assert all(op in exceptions for op in ('primask', 'psp', 'vstmdbeq', 'vldmiane', '{d8-d15}'))
    if g2:
        fault = run('arm-none-eabi-objdump', '-d', '--start-address=' + hex(addr['HardFault_Handler']),
                    '--stop-address=' + hex(addr['_fault_halt'] + 2), elf).lower()
        fault_order = [fault.index(text) for text in ('r0, msp', 'r0, psp', 'r1, msp', 'r1, r1, #7',
                                                      'msp, r1', '<rt_hw_hard_fault_exception>')]
        assert fault_order == sorted(fault_order) and '\tbx\t' not in fault
        print(fault)
        for _, irq in vectors[5:]:
            code = asm(irq)
            owners={'USART':'HAL_UART_IRQHandler','UART':'HAL_UART_IRQHandler','SPI':'HAL_SPI_IRQHandler',
                    'EXTI':'HAL_GPIO_EXTI_IRQHandler','DMA':'HAL_DMA_IRQHandler'}
            owner=next(fn for prefix,fn in owners.items() if irq.startswith(prefix))
            assert code.index('rt_interrupt_enter') < code.index(owner) < code.index('rt_interrupt_leave')
        for index in (2, 3):
            assert 'HAL_RS485Ex_Init' in asm(f'MX_USART{index}_UART_Init')
        if g3:
            assert 'HAL_SPI_Init' in asm('MX_SPI2_Init') and 'HAL_UART_Init' in asm('MX_UART5_Init')
            print('\n'.join(f'{name} 0x{addr[name]:08x} {size} bytes' for name,size in dma))
        print('\n'.join(f'{name} 0x{addr[name]:08x}' for name in
                        ('buffers', 'USART2_IRQHandler', 'USART3_IRQHandler')))
    first = asm('rt_hw_context_switch_to').lower()
    assert all(op in first for op in ('msp', 'cpsie', 'dsb', 'isb'))
    assert 'rt_thread_init' in asm('app_threads_register')
    assert 'rt_thread_startup' in asm('app_threads_start')
    init = asm('app_init_start')
    startup = [init.index('<' + name + '>') for name in (
        'rtt_transport_register', 'telemetry_register', 'rt_system_scheduler_init', 'bmi088_register', 'im6014_register', 'app_motor_register', 'app_attitude_register',
        'app_remote_register', 'app_observer_register', 'rs485_register', 'sbus_uart_register',
        'app_threads_register', 'app_threads_start', 'rt_thread_idle_init', 'bsp_rtos_start')]
    # Release 可把条件跳转的各基本块重排，完整路径由宿主装配夹具复验。
    if any('-O0' in c['command'] for c in commands):
        assert startup == sorted(startup)
    assert all(sym[name][2].islower() for name in ('motor', 'attitude', 'remote', 'observer',
                                                  'bmi088', 'sbus_uart', 'rs485', 'rtt', 'telemetry'))
    ops_symbols = ('bmi088_ops', 'sbus_uart_ops', 'rs485_ops', 'rtt_ops', 'telemetry_ops')
    assert all(sym[name][2] == 'r' for name in ops_symbols)
    entries = ('bmi088_start', 'bmi088_poll', 'bmi088_stats', 'sbus_uart_read', 'sbus_uart_stats',
               'rs485_begin', 'rs485_take', 'rs485_cancel', 'rs485_status', 'rs485_ready',
               'rs485_reject_response', 'rs485_rx_ms', 'rtt_transport_write', 'rtt_transport_stats',
               'telemetry_poll')
    if selftest:
        entries += ('rtt_transport_read',)
    for name in entries:
        assert re.search(r'\bbl?x(?:\.\w+)?\s+(?:r\d+|ip)\b', asm(name)), name
    observer = asm('app_observer_thread')
    assert '<telemetry_poll>' not in observer
    assert re.search(r'\bblx\s+r\d+\b', observer)
    assert all(fn not in asm('poll') for fn in ('<dwt_get_cycles>', '<dwt_elapsed_cycles>'))
    assert re.search(r'\bblx\s+r\d+\b', asm('poll'))
    assert not ({'rs485_bus', 'app_runtime_start', 'motor_profile'} & sym.keys())
    if selftest:
        assert 'rtt_transport_write' not in asm('app_probe_thread')
    headers = run('arm-none-eabi-readelf', '-lW', elf)
    assert re.search(r'GNU_STACK[^\n]* RW ', headers)

    print(f'\n{build}: PASS')
    print('\n'.join(line for line in sections.splitlines()
                    if re.search(r'\s\.(data|bss|stack|heap|dtcm_bss|dma_buffer|rtt_buffer|s01_\w+)\s', line)))
    for name in (*rtt_objects, *(name for name, _, _ in resources), 'o01_thread',
                 '_estack', 'PendSV_Handler', 'HardFault_Handler', 'SVC_Handler', 'SysTick_Handler'):
        print(f'{name:22} 0x{addr[name]:08x} {sym[name][1]:5} bytes')
    print(headers, reset, systick, init, asm('app_threads_register'),
          asm('app_threads_start'), first, exceptions, sep='\n\n')
    if selftest:
        for name in (('wait_until',) if 'wait_until' in sym else ('app_probe_thread', 'app_observer_thread')):
            fp = asm(name)
            assert fp.count('s16') >= 2 and 'rt_thread_delay_until' in fp
            print(fp)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path, nargs='+')
    for path in parser.parse_args().build:
        verify(path)
