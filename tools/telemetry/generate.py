"""Validate the static registry and emit a matched snapshot layout, encoder and schema."""
import argparse
import itertools
import json
import math
from pathlib import Path
import re

from protocol import FORMATS, MAX_PAYLOAD, fingerprint

CTYPE = dict(zip(FORMATS, ['uint8_t', 'int8_t', 'uint16_t', 'int16_t', 'uint32_t', 'int32_t', 'uint64_t', 'float']))
SIZES = dict(zip(FORMATS, [1, 1, 2, 2, 4, 4, 8, 4]))
FLAGS = ('APP_TELEMETRY_ENABLE',)


def unique(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f'duplicate JSON key {key}')
        obj[key] = value
    return obj


IDENT = r'[a-z][a-z0-9_]*'
PATH = r'[A-Za-z][A-Za-z0-9_]*(?:\[\])*(?:\.[A-Za-z][A-Za-z0-9_]*(?:\[\])*)*'
HEALTH = {
    'schema_tag':'u64', 'firmware_crc':'u32', 'version':'u8', 'dwt_status':'u8',
    'clock_hz':'u32','encode_drop':'u32','isr_pending':'u8','up_free':'u16',
    'attempts':'u32','queue_drop':'u32','rtt_drop':'u32','sent':'u32',
    'sample_max_cycles':'u32','queue_peak':'u8'
}
COUNTERS = {'attempts','queue_drop','rtt_drop','sent','sample_max_cycles','queue_peak'}


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def selected(condition, flags):
    require(condition is None or condition in FLAGS, 'invalid enable condition')
    return condition is None or bool(flags[condition])


def validate(obj, flags):
    require(flags['APP_TELEMETRY_ENABLE'] == 1, 'Telemetry disabled in this build; no active schema')
    require(set(obj) == {'version','control_hz','axes','notes','enums','groups','tasks'} and obj['version'] == 1, 'registry header')
    control_hz = obj['control_hz']
    # Two rates accumulate in a uint16_t before phase reduction.
    require(type(control_hz) is int and 1 <= control_hz <= 32768, 'invalid control clock')
    require(obj['tasks'] == [], 'G1 groups belong to the observer')
    axes = obj['axes']
    require('task' not in axes and 'group' not in axes, 'derived axis redefinition')
    groups = obj['groups']
    require(all(type(g['id']) is int and 0 <= g['id'] <= 255 and re.fullmatch(IDENT,g['name'])
                for g in groups) and len({g['id'] for g in groups}) == len(groups)
            and len({g['name'] for g in groups}) == len(groups), 'invalid/duplicate group')
    groups.sort(key=lambda g:g['id'])
    axes['group'] = [g['name'] for g in groups]
    for labels in axes.values():
        require(labels and len(set(labels)) == len(labels) and all(
            re.fullmatch(r'[A-Za-z0-9_]+', label) for label in labels), 'bad axis')
    for name, mapping in obj['enums'].items():
        require(isinstance(mapping, dict) and mapping and all(
            re.fullmatch(r'0|[1-9][0-9]*', k) and int(k) <= 255 and isinstance(v,str) and v
            for k,v in mapping.items()), f'invalid enum {name}')
    for g in groups:
        name, owner = g['name'], g['owner']
        require(set(g) == {'id','name','enabled','hz','fields','owner','headers','when'} and
                isinstance(g['headers'],list) and g['headers'] and all(
                    re.fullmatch(r'(?:app_[A-Za-z0-9_]+|telemetry_system)\.h',h) for h in g['headers']) and
                type(g['enabled']) is bool and owner == 'cycle_end', name)
        condition = selected(g['when'],flags)
        g['enabled'] &= condition
        g['owner_hz'] = control_hz
        require(type(g['hz']) is int and 0 < g['hz'] <= g['owner_hz'], name+' rate')
        size, members, columns = 0, set(), {'timestamp_us','sequence'}
        for f in g['fields']:
            key = f['name']
            require(set(f)-{'enum','source'} == {'name','type','axes','enabled','unit','meaning'}
                    and 'source' in f and re.fullmatch(IDENT+r'(?:\.'+IDENT+r')*',key)
                    and key.replace('.','_') not in members, name+' field '+key)
            members.add(key.replace('.','_'))
            typ = f['type']
            require(typ in FORMATS and type(f['enabled']) is bool and
                    all(isinstance(f[k],str) and f[k] for k in ('unit','meaning')) and
                    ('enum' not in f or (typ == 'u8' and f['enum'] in obj['enums'])), key)
            dims = f['axes']
            require(isinstance(dims,list) and len(dims)<=2 and all(a in axes for a in dims),key)
            require(re.fullmatch(PATH, f['source']) and f['source'].count('[]') == len(dims), key + ' source')
            f['shape'] = [len(axes[a]) for a in dims]
            for labels in itertools.product(*(axes[a] for a in dims)):
                col = '.'.join((key,*labels))
                require(col not in columns, name+' duplicate column '+col)
                columns.add(col)
            if f['enabled']:
                size += SIZES[typ]*math.prod(f['shape'])
        require(size <= MAX_PAYLOAD and (size or not g['enabled']), name+' payload limit')
        g['payload_bytes'] = size
    require(groups and groups[0]['id']==0 and groups[0]['name']=='system' and groups[0]['enabled'] and
            groups[0]['owner']=='cycle_end', 'required System')
    fields = {f['name']:f for f in groups[0]['fields'] if f['enabled']}
    require(list(fields)[:2]==['schema_tag','firmware_crc'], 'System identity prefix')
    for key,typ in HEALTH.items():
        dims = ['group'] if key in COUNTERS else []
        src = 'telemetry_system.'+key+'[]'*len(dims)
        require(key in fields and fields[key]['source']==src and fields[key]['type']==typ and
                fields[key]['axes']==dims, 'required System field '+key)
    obj.update(config=flags, max_payload=MAX_PAYLOAD, producer_order='single_fifo')
    obj['fingerprint'] = fingerprint(obj)
    return obj


def source_expression(field, checks, label):
    parts = field['source'].split('[]')
    expr = parts[0]
    for var, n, suffix in zip(('i','j'),field['shape'],parts[1:]):
        array = expr.replace('[i]','[0]')
        checks.append(f'_Static_assert(!__builtin_types_compatible_p(__typeof__({array}), '
                      f'__typeof__(&({array})[0])), "{label} requires an array");')
        checks.append(f'_Static_assert(sizeof({array}) / sizeof(({array})[0]) == {n}, "{label} shape");')
        expr += f'[{var}]'+suffix
    return expr


def generate(schema, out):
    groups = schema['groups']
    h = ['/* Generated from telemetry_config.json. */','#pragma once','#include "telemetry.h"',
         f'#define TELEMETRY_GROUP_COUNT {len(groups)}u','#define TELEMETRY_SYSTEM 0u',f'#define TELEMETRY_OWNER_HZ {schema["control_hz"]}u', 'typedef union {']
    c = ['#include "telemetry_generated.h"','#include "telemetry_wire.h"']
    # 保留 V1 schema 中的历史绑定名称及其指纹。
    mirrors = {'app_runtime.h', 'app_motor.h', 'app_attitude.h', 'app_remote.h'}
    headers = {h for group in groups for h in group['headers']}
    if headers & mirrors:
        headers.difference_update(mirrors)
        headers.add('app_observer.h')
    c.extend(f'#include "{header}"' for header in sorted(headers))
    checks = []
    capture = ['void telemetry_snapshot(uint8_t slot, telemetry_values_t *v) {','    switch (slot) {']
    encode = ['size_t telemetry_encode(uint8_t slot, const telemetry_values_t *v, uint8_t *out) {',
              '    uint8_t *start = out;', '    switch (slot) {']
    for slot,g in enumerate(groups):
        name, active = g['name'],g['enabled']
        widths = []
        if active:
            h.append('    struct {')
            for code in (capture,encode):
                code.append(f'    case {slot}:')
        for f in g['fields']:
            key,typ,shape = f['name'], f['type'], f['shape']
            label = name+'.'+key
            src = source_expression(f,checks,label)
            check = src.replace('[i]','[0]').replace('[j]','[0]').replace('(i)','(0)')
            typ_c = CTYPE[typ]
            types = 'unsigned char: 1, unsigned int: 1, int: 1' if 'enum' in f else typ_c+': 1'
            checks.append(f'_Static_assert(_Generic(({check}), {types}, default: 0), "{label} type");')
            if not active or not f['enabled']:
                continue
            member = 'f_'+key.replace('.','_')
            decl = ''.join(f'[{n}]' for n in shape)
            h.append(f'        {typ_c} {member}{decl};')
            widths.append(f'sizeof(((telemetry_values_t *)0)->g_{name}.{member})')
            dst = f'v->g_{name}.{member}'
            indent = '        '
            for var,n in zip(('i','j'),shape):
                dst += f'[{var}]'
                for code in (capture,encode):
                    code.append(f'{indent}for (unsigned {var} = 0; {var} < {n}; ++{var})')
                indent += '    '
            capture.append(f'{indent}{dst} = {src};')
            encode.append(f'{indent}wire_{typ}(&out, {dst});')
        if active:
            h.append(f'    }} g_{name};')
            length = g['payload_bytes']
            checks.append('_Static_assert(' + ' + '.join(widths) +
                          f' == {length} && {length} + 20u <= TELEMETRY_FRAME_MAX, "{name} payload");')
            for code in (capture,encode):
                code.append('        break;')
    h.extend(['} telemetry_values_t;', '#include <stddef.h>',
              'extern const uint16_t telemetry_rate[], telemetry_payload_size[];',
              'extern const uint8_t telemetry_wire_id[];',
              'void telemetry_snapshot(uint8_t slot, telemetry_values_t *v);',
              'size_t telemetry_encode(uint8_t slot, const telemetry_values_t *v, uint8_t *out);',
              f'#define TELEMETRY_SCHEMA_TAG UINT64_C(0x{schema["fingerprint"][:16]})',
              f'#define TELEMETRY_FRAME_MAX {20+max(g["payload_bytes"] for g in groups if g["enabled"])}u'])
    for symbol,attr in [('rate','hz'),('payload_size','payload_bytes'),('wire_id','id')]:
        values = ', '.join(str(g[attr] if g['enabled'] or attr=='id' else 0) for g in groups)
        typ = 'uint8_t' if attr=='id' else 'uint16_t'
        c.append(f'const {typ} telemetry_{symbol}[TELEMETRY_GROUP_COUNT] = {{{values}}};')
    c.extend(dict.fromkeys(checks))
    c.extend(capture+['    }','}']+encode+['    }','    return (size_t)(out - start);','}'])
    out.mkdir(parents=True,exist_ok=True)
    (out/'telemetry_generated.h').write_text('\n'.join(h)+'\n')
    (out/'telemetry_generated.c').write_text('\n'.join(c)+'\n')
    (out/'schema.json').write_text(json.dumps(schema,indent=2,ensure_ascii=False)+'\n')
if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, default=Path(__file__).with_name('telemetry_config.json'))
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    try:
        obj = json.loads(args.config.read_text(), object_pairs_hook=unique)
        generate(validate(obj, {'APP_TELEMETRY_ENABLE': 1}), args.out)
    except (ValueError, OSError, KeyError, TypeError, AttributeError) as exc:
        p.error(f'{args.config}: {exc}')
