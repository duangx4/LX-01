"""Read-only comparison of an LX01 delivery with the currently running Pi code."""
from email.parser import BytesParser
import hashlib
import io
import json
from pathlib import Path
import struct
import zipfile
import zlib

from . import __version__


STM = 'LX01-STM32F405.zip'
PI = 'LX01-RaspberryPi.zip'
IMAGES = tuple('lx01_chassis.' + ext for ext in ('bin', 'hex', 'elf'))
WHEEL = f'lx01_pi-{__version__}-py3-none-any.whl'
FLASH_BASE = 0x08000000
FLASH_BYTES = 1024 * 1024
USART2_VECTOR = 16 + 38  # stm32f405xx.h: USART2_IRQn


def _compare(name, payload, expected):
    if hashlib.sha256(payload).hexdigest() != expected:
        raise ValueError(f'SHA-256 mismatch: {name}')


def _members(archive):
    names = archive.namelist()
    if len({name.casefold() for name in names}) != len(names):
        raise ValueError('duplicate archive member')
    return set(names)


def _verify_pi(archive, expected):
    names = _members(archive)
    if {n for n in names if n.endswith('.whl')} != {WHEEL}:
        raise ValueError(f'expected exactly {WHEEL}')
    blob = archive.read(WHEEL)
    _compare(WHEEL, blob, expected)
    modules = {p.name: p for p in Path(__file__).parent.glob('*.py')}
    with zipfile.ZipFile(io.BytesIO(blob)) as wheel:
        files = _members(wheel)
        metadata = BytesParser().parsebytes(wheel.read(f'lx01_pi-{__version__}.dist-info/METADATA'))
        if metadata['Name'] != 'lx01-pi' or metadata['Version'] != __version__:
            raise ValueError('wheel metadata does not match running Pi version')
        if {n for n in names if n.endswith('.py')} != set(modules) or (
                {n for n in files if n.endswith('.py')} != {'raspberry_pi/' + n for n in modules}):
            raise ValueError('Pi module list mismatch')
        for name, path in modules.items():
            packaged = wheel.read('raspberry_pi/' + name)
            if archive.read(name) != packaged or path.read_bytes() != packaged:
                raise ValueError(f'Pi module mismatch: {name}')
    return len(modules)


def _check_readback(path, image):
    # Compare only an existing export. Never open a device or call a probe.
    if not path.is_file():
        raise ValueError('expected a regular F405 readback file')
    with path.open('rb') as source:
        blob = source.read(FLASH_BYTES + 1)
    if not len(image) <= len(blob) <= FLASH_BYTES:
        raise ValueError(f'expected {len(image)}..{FLASH_BYTES} readback bytes from 0x{FLASH_BASE:08X}')
    if blob[:len(image)] != image:
        offset = next(i for i, byte in enumerate(image) if blob[i] != byte)
        raise ValueError(f'F405 readback mismatch at 0x{FLASH_BASE+offset:08X}')
    return {'start': f'0x{FLASH_BASE:08X}', 'matched_bytes': len(image),
            'unchecked_tail_bytes': len(blob)-len(image), 'file_sha256': hashlib.sha256(blob).hexdigest()}


def _verify_stm(archive, manifest, readback_bin):
    names = _members(archive)
    if {n for n in names if n.endswith(('.bin', '.hex', '.elf'))} != set(IMAGES):
        raise ValueError('expected only the three lx01_chassis images')
    for name in IMAGES[1:]:
        _compare(name, archive.read(name), manifest[name])
    if not (USART2_VECTOR+1)*4 <= archive.getinfo(IMAGES[0]).file_size <= FLASH_BYTES:
        raise ValueError('invalid F405 image size')
    image = archive.read(IMAGES[0])
    _compare(IMAGES[0], image, manifest[IMAGES[0]])
    # STM32F405RGTX_FLASH.ld places the stack at the top of 128 KiB RAM.
    vectors = struct.unpack_from(f'<{USART2_VECTOR+1}I', image)
    sp, reset, nmi = vectors[:3]
    systick, usart = vectors[15], vectors[USART2_VECTOR]
    handlers = (reset, systick, usart)
    # In this image NMI still points to the startup file's weak Default_Handler.
    if (sp != 0x20020000 or len({*handlers, nmi}) != 4 or
            any(not v & 1 or not FLASH_BASE+len(vectors)*4 <= v < FLASH_BASE+len(image) for v in handlers)):
        raise ValueError('invalid F405 stack, reset, SysTick or USART2 vector')
    return {'bin_bytes': len(image), 'bin_sha256': manifest[IMAGES[0]],
            'stack': f'0x{sp:08X}', 'reset': f'0x{reset:08X}', 'systick': f'0x{systick:08X}',
            'usart2': f'0x{usart:08X}',
            'readback': _check_readback(readback_bin, image) if readback_bin is not None else None}


def _unique_keys(pairs):
    mapping = dict(pairs)
    if len(mapping) != len(pairs):
        raise ValueError('duplicate manifest key')
    return mapping


def verify_bundle(directory, manifest_sha256=None, *, readback_bin=None):
    """A local checksum is not a signature. A separate record can pin the batch."""
    if readback_bin is not None and manifest_sha256 is None:
        raise ValueError('--readback-bin requires --manifest-sha256 from the acceptance record')
    raw = (directory / 'SHA256.json').read_bytes()
    if manifest_sha256 is not None:
        _compare('SHA256.json', raw, manifest_sha256.lower())
    manifest = json.loads(raw, object_pairs_hook=_unique_keys)
    if not isinstance(manifest, dict) or set(manifest) != {PI, STM, WHEEL, *IMAGES}:
        raise ValueError(f'expected LX01 manifest for Pi {__version__}')
    try:
        for name in (STM, PI):
            payload = (directory / name).read_bytes()
            _compare(name, payload, manifest[name])
            with zipfile.ZipFile(io.BytesIO(payload)) as archive:
                if name == STM:
                    firmware = _verify_stm(archive, manifest, readback_bin)
                else:
                    matched = _verify_pi(archive, manifest[WHEEL])
    except (zipfile.BadZipFile, KeyError, RuntimeError, zlib.error) as exc:
        raise ValueError(f'invalid {name}: {exc}') from exc
    return {'ok': True, 'scope': 'local_files_only', 'pi_version': __version__,
            'modules': matched, 'firmware': firmware, 'manifest_pinned': manifest_sha256 is not None,
            'manifest_sha256': hashlib.sha256(raw).hexdigest()}
